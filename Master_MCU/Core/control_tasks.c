#include "rtos_support.h"
#include "health.h"
#include "motor_pwm.h"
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

static TaskHandle_t rate_handle;
static StaticTask_t rate_cb;
static StackType_t rate_stack[384];
static QueueHandle_t target_queue;
static StaticQueue_t target_cb;
static uint8_t target_storage[sizeof(AngleOutput)];

/* Debug copies only. The driver receives the local command. */
static volatile RateOutput latest_rate;
static volatile MotorCommand latest_motors;
static volatile uint32_t rate_missed_samples;
static volatile uint32_t imu_coalesced, angle_coalesced, imu_read_errors;
static TaskHealth imu_health;
static TickType_t angle_tick, rate_tick;
static uint8_t imu_started, imu_valid, angle_started;
static uint32_t rate_released, rate_handled;

void control_read_health(HealthInputs *sample)
{
    sample->imu = imu_health;
    sample->imu_started = imu_started;
    sample->imu_valid = imu_valid;
    sample->angle_tick = angle_tick;
    sample->angle_started = angle_started;
    sample->rate_tick = rate_tick;
    sample->rate_pending = rate_released != rate_handled;
}

void control_read_errors(ErrorReport *report)
{
    report->total[ERR_IMU_READ] = imu_read_errors;
    report->total[ERR_IMU_COALESCED] = imu_coalesced;
    report->total[ERR_ANGLE_COALESCED] = angle_coalesced;
    report->total[ERR_RATE_MISSED] = rate_missed_samples;
}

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
        /* Count TIM3 releases so skipped reads also break D continuity. */
        sample.sequence += count;
        sample.sample_ms = xTaskGetTickCount();
        if (!mpu6050_is_ready() || !attitude_estimator_update()) {
            ++imu_read_errors;
        } else {
            attitude_estimator_get_angles(&sample.roll_deg, &sample.pitch_deg, &sample.yaw_deg);
            attitude_estimator_get_rates(&sample.roll_rate_dps, &sample.pitch_rate_dps, &sample.yaw_rate_dps);
            xQueueOverwrite(attitude_queue, &sample);
            imu_health.last_valid_data_tick = sample.sample_ms;
            imu_valid = 1;
            ++rate_released;
            xTaskNotifyGive(rate_handle);
        }
        imu_health.last_progress_tick = xTaskGetTickCount();
        imu_started = 1;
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
        if (have_rc && have_imu) {
            GainCommand cmd;
            AngleOutput target;
            int changed = bluetooth_take_gain(1, &cmd);
            if (changed) angle_set_gain(cmd.axis, cmd.value);
            target = angle_step(&state, &rc, &imu);
            xQueueOverwrite(target_queue, &target);
            if (changed) bluetooth_gain_applied();
        }
        /* Checking the empty startup mailboxes also completes this cycle. */
        angle_tick = xTaskGetTickCount();
        angle_started = 1;
    }
}

static void RateControlTask(void *argument)
{
    RateState state = {0};
    AttitudeSnapshot imu;
    AngleOutput target;
    RateOutput output;
    GainCommand cmd;
    int changed;
    (void)argument;
    motor_pwm_init();
    for (;;) {
        /* Coalesce notifications. Peek the newest sample, never replay it. */
        uint32_t count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (!count) continue;
        if (xQueuePeek(target_queue, &target, 0) == pdPASS &&
            xQueuePeek(attitude_queue, &imu, 0) == pdPASS &&
            (!state.started || imu.sequence != state.last_sequence)) {
            changed = bluetooth_take_gain(0, &cmd);
            if (changed) rate_set_gain(&state, &cmd, &imu);
            if (rate_step(&state, &target, &imu, &output)) {
                MotorCommand motors = mix_step(&output);
                motor_pwm_write(&motors);
                latest_rate = output;
                latest_motors = motors;
                rate_missed_samples = state.missed_samples;
                if (changed) bluetooth_gain_applied();
            }
        }
        rate_tick = xTaskGetTickCount();
        rate_handled += count;
    }
}

void control_create_tasks(QueueHandle_t commands)
{
    bluetooth_create_task();
    rc_queue = commands;
    attitude_queue = xQueueCreateStatic(1, sizeof(AttitudeSnapshot), attitude_storage, &attitude_cb);
    configASSERT(attitude_queue != NULL);
    target_queue = xQueueCreateStatic(1, sizeof(AngleOutput), target_storage, &target_cb);
    configASSERT(target_queue != NULL);
    rate_handle = xTaskCreateStatic(RateControlTask, "Rate", 384, NULL, 6, rate_stack, &rate_cb);
    configASSERT(rate_handle != NULL);
    imu_handle = xTaskCreateStatic(IMU_Task, "IMU", 512, NULL, 7, imu_stack, &imu_cb);
    angle_handle = xTaskCreateStatic(AngleControlTask, "Angle", 384, NULL, 5, angle_stack, &angle_cb);
    configASSERT(imu_handle != NULL && angle_handle != NULL);
}
