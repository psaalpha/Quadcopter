#include "magnetometer.h"
#include "mag_storage.h"
#include "qmc5883p.h"
#include <math.h>

#define CALIBRATION_MS 20000u

static MagCalibration active = {{0, 0, 0}, {1, 1, 1}};
static volatile uint8_t calibration_pending, calibrating;
static TickType_t start_tick;
static int16_t minimum[3], maximum[3];
static unsigned samples;
static volatile uint32_t calibration_successes, calibration_errors, flash_errors;

static void calibration_edge(int high)
{
    static uint8_t saw_low;
    if (!high) saw_low = !calibrating;
    else {
        if (saw_low && !calibrating) calibration_pending = 1;
        saw_low = 0;
    }
}

static void begin_calibration(TickType_t now)
{
    samples = 0;
    start_tick = now;
    calibrating = 1;
}

static void collect(const int16_t raw[3])
{
    unsigned i;
    for (i = 0; i < 3; ++i) {
        if (!samples || raw[i] < minimum[i]) minimum[i] = raw[i];
        if (!samples || raw[i] > maximum[i]) maximum[i] = raw[i];
    }
    ++samples;
}

static int calculate(MagCalibration *candidate)
{
    float radius[3], sum = 0;
    unsigned i;
    if (samples < 40) return 0;
    for (i = 0; i < 3; ++i) {
        radius[i] = (maximum[i] - minimum[i]) * 0.5f;
        if (radius[i] < 50) return 0;
        candidate->offset[i] = (maximum[i] + minimum[i]) * 0.5f;
        sum += radius[i];
    }
    for (i = 0; i < 3; ++i) candidate->scale[i] = (sum / 3) / radius[i];
    return mag_calibration_valid(candidate);
}

static int16_t correct(int16_t raw, unsigned i)
{
    float value = (raw - active.offset[i]) * active.scale[i];
    if (value > INT16_MAX) return INT16_MAX;
    if (value < INT16_MIN) return INT16_MIN;
    return (int16_t)value;
}

/* Return true only for a new sample ready for the data mailbox. */
static int update_magnetometer(MagResult result, const int16_t raw[3],
                               TickType_t now, MagnetometerData *data)
{
    if (calibrating) {
        if (now - start_tick < pdMS_TO_TICKS(CALIBRATION_MS)) {
            if (result == MAG_NEW) collect(raw);
        } else {
            MagCalibration candidate;
            if (!calculate(&candidate)) ++calibration_errors;
            else if (!mag_save(&candidate)) ++flash_errors;
            else {
                active = candidate;
                ++calibration_successes;
            }
            calibrating = 0;
        }
        return 0;
    }
    if (result != MAG_NEW) return 0;
    data->mag_x = correct(raw[0], 0);
    data->mag_y = correct(raw[1], 1);
    data->mag_z = correct(raw[2], 2);
    data->heading_deg = atan2f(data->mag_y, data->mag_x) * 57.2957795f;
    if (data->heading_deg < 0) data->heading_deg += 360;
    return 1;
}

#ifdef QUADCOPTER_FREERTOS
#include "rtos_support.h"
#include "queue.h"
#include "stm32f10x_it.h"

#define PERIOD_MS 10u
#define STACK_WORDS 256u

static StaticTask_t mag_cb;
static StackType_t mag_stack[STACK_WORDS];
static StaticQueue_t queue_cb;
static uint8_t queue_storage[sizeof(MagnetometerData)];
static QueueHandle_t mag_queue;
static volatile uint32_t mag_init_errors, mag_io_errors, mag_overflows;
static volatile TickType_t last_progress_tick, last_valid_data_tick;

static void calibration_input_init(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef irq;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin = GPIO_Pin_8;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &gpio);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource8);
    exti.EXTI_Line = EXTI_Line8;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_ClearITPendingBit(EXTI_Line8);
    EXTI_Init(&exti);
    irq.NVIC_IRQChannel = EXTI9_5_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 8;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
}

void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line8)) {
        EXTI_ClearITPendingBit(EXTI_Line8);
        calibration_edge(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8));
    }
}

static void MagnetometerTask(void *argument)
{
    TickType_t last_wake;
    MagnetometerData data;
    int16_t raw[3];
    (void)argument;
    (void)mag_load(&active);
    while (!qmc_init()) {
        ++mag_init_errors;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    calibration_input_init();
    last_wake = xTaskGetTickCount();
    for (;;) {
        MagResult result;
        TickType_t now = xTaskGetTickCount();
        taskENTER_CRITICAL();
        if (calibration_pending) {
            calibration_pending = 0;
            begin_calibration(now);
        }
        taskEXIT_CRITICAL();

        result = qmc_read(raw);
        now = xTaskGetTickCount();
        if (result == MAG_IO_ERROR) ++mag_io_errors;
        if (result == MAG_OVERFLOW) ++mag_overflows;
        if (update_magnetometer(result, raw, now, &data))
            xQueueOverwrite(mag_queue, &data);

        /* Health tracks acquisition even when calibration pauses publication. */
        taskENTER_CRITICAL();
        last_progress_tick = xTaskGetTickCount();
        if (result == MAG_NEW) last_valid_data_tick = now;
        taskEXIT_CRITICAL();
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

BaseType_t magnetometer_peek(MagnetometerData *data)
{
    return xQueuePeek(mag_queue, data, 0);
}

void magnetometer_create_task(void)
{
    TaskHandle_t handle;
    mag_queue = xQueueCreateStatic(1, sizeof(MagnetometerData), queue_storage, &queue_cb);
    configASSERT(mag_queue != NULL);
    handle = xTaskCreateStatic(MagnetometerTask, "Magnet", STACK_WORDS, NULL,
                               4, mag_stack, &mag_cb);
    configASSERT(handle != NULL);
}
#endif
