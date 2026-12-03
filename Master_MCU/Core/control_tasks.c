#include "rtos_support.h"
#include "angle_control.h"
#include "attitude_estimator.h"
#include "kalman_filter.h"
#include "mpu6050.h"
#include "stm32f10x_tim.h"

static TaskHandle_t imu_handle, angle_handle;
static StaticTask_t imu_cb, angle_cb;
static StackType_t imu_stack[512], angle_stack[384];
static QueueHandle_t rc_queue, attitude_queue;
static StaticQueue_t attitude_cb;
static uint8_t attitude_storage[sizeof(AttitudeSnapshot)];

/* Watch only. No downstream interface or actuation. */
static volatile AngleOutput latest_angle;
static volatile uint32_t imu_coalesced, angle_coalesced, imu_read_errors;

static void prepare_timer(TIM_TypeDef *tim, uint16_t psc, uint16_t arr,
                          IRQn_Type irq, uint8_t priority)
{
    TIM_TimeBaseInitTypeDef base;
    NVIC_InitTypeDef nvic;
    TIM_TimeBaseStructInit(&base);
    base.TIM_Prescaler = psc;
    base.TIM_Period = arr;
    TIM_TimeBaseInit(tim, &base);
    TIM_ClearITPendingBit(tim, TIM_IT_Update); /* discard initialization UG */
    TIM_ITConfig(tim, TIM_IT_Update, ENABLE);
    nvic.NVIC_IRQChannel = (uint8_t)irq;
    nvic.NVIC_IRQChannelPreemptionPriority = priority;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}

void TIM3_IRQHandler(void)
{
    BaseType_t wake = pdFALSE;
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        vTaskNotifyGiveFromISR(imu_handle, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

void TIM2_IRQHandler(void)
{
    BaseType_t wake = pdFALSE;
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
        vTaskNotifyGiveFromISR(angle_handle, &wake);
        portYIELD_FROM_ISR(wake);
    }
}

static void IMU_Task(void *argument)
{
    AttitudeSnapshot sample = {0};
    RCC_ClocksTypeDef clocks;
    (void)argument;
    mpu6050_init();
    kalman_init_roll();
    kalman_init_pitch();

    /* Scheduler running, both handles ready. APB1 /2 => TIMxCLK = 2*PCLK1. */
    RCC_GetClocksFreq(&clocks);
    configASSERT(clocks.HCLK_Frequency == 72000000u && clocks.PCLK1_Frequency == 36000000u);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM2, ENABLE);
    prepare_timer(TIM3, 71, 1999, TIM3_IRQn, 5);
    prepare_timer(TIM2, 7199, 99, TIM2_IRQn, 6);
    TIM_Cmd(TIM3, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    for (;;) {
        uint32_t count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!count) continue;
        imu_coalesced += count - 1u;
        sample.sample_ms = xTaskGetTickCount();
        if (!mpu6050_is_ready() || !attitude_estimator_update()) {
            ++imu_read_errors;
            continue;
        }
        attitude_estimator_get_angles(&sample.roll_deg, &sample.pitch_deg, &sample.yaw_deg);
        attitude_estimator_get_rates(&sample.roll_rate_dps, &sample.pitch_rate_dps, &sample.yaw_rate_dps);
        ++sample.sequence;
        xQueueOverwrite(attitude_queue, &sample);
    }
}

static void AngleControlTask(void *argument)
{
    AngleState state = {0};
    RC_Command rc;
    AttitudeSnapshot imu;
    (void)argument;
    for (;;) {
        uint32_t count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        BaseType_t have_rc, have_imu;
        if (!count) continue;
        angle_coalesced += count - 1u;
        have_rc = xQueuePeek(rc_queue, &rc, 0);
        have_imu = xQueuePeek(attitude_queue, &imu, 0);
        /* Mailboxes start empty. Freshness policy belongs to a later stage. */
        if (have_rc && have_imu)
            latest_angle = angle_step(&state, &rc, &imu);
    }
}

void control_create_tasks(QueueHandle_t commands)
{
    rc_queue = commands;
    attitude_queue = xQueueCreateStatic(1, sizeof(AttitudeSnapshot), attitude_storage, &attitude_cb);
    configASSERT(attitude_queue != NULL);
    imu_handle = xTaskCreateStatic(IMU_Task, "IMU", 512, NULL, 6, imu_stack, &imu_cb);
    angle_handle = xTaskCreateStatic(AngleControlTask, "Angle", 384, NULL, 5, angle_stack, &angle_cb);
    configASSERT(imu_handle != NULL && angle_handle != NULL);
}
