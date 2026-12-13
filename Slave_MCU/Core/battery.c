#include "battery.h"

#define SAMPLE_COUNT     16u
#define ADC_VREF         3.30f
#define DIVIDER_RATIO    4.0f
#define LOW_BATTERY_V    10.50f
#define DMA_DONE         (1u << 0)
#define DMA_ERROR        (1u << 1)

static float battery_voltage(const volatile uint16_t *samples)
{
    uint32_t sum = 0;
    uint16_t min = 4095u, max = 0;
    unsigned i;
    for (i = 0; i < SAMPLE_COUNT; ++i) {
        uint16_t value = samples[i];
        if (value < min) min = value;
        if (value > max) max = value;
        sum += value;
    }
    /* Drop exactly one minimum and one maximum, including ties. */
    return ((float)(sum - min - max) / (SAMPLE_COUNT - 2u))
           / 4095.0f * ADC_VREF * DIVIDER_RATIO;
}

static void update_battery(BatteryData *data, uint32_t events,
                           const volatile uint16_t *samples, TickType_t now)
{
    /* A timeout or TE (even with TC) must never publish a partial batch. */
    if (events == DMA_DONE) data->voltage = battery_voltage(samples);
    data->valid = events == DMA_DONE && data->voltage > 0.5f;
    data->low_battery = data->valid && data->voltage < LOW_BATTERY_V;
    if (data->valid) data->timestamp = now;
}

#ifdef QUADCOPTER_FREERTOS
#include "rtos_support.h"
#include "queue.h"
#include "stm32f10x_it.h"

#define PERIOD_MS        50u
#define DMA_TIMEOUT_MS    5u
#define STACK_WORDS     128u

static StaticTask_t battery_cb;
static StackType_t battery_stack[STACK_WORDS];
static TaskHandle_t battery_handle;
static StaticQueue_t queue_cb;
static uint8_t queue_storage[sizeof(BatteryData)];
static QueueHandle_t battery_queue;
static volatile uint16_t adc_buffer[SAMPLE_COUNT];
static volatile uint32_t dma_errors, dma_timeouts, calibration_errors;

static void battery_io_init(void)
{
    GPIO_InitTypeDef gpio;
    DMA_InitTypeDef dma;
    NVIC_InitTypeDef irq;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* Preload PA3 high before enabling the active-low buzzer output. */
    GPIO_SetBits(GPIOA, GPIO_Pin_3);
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOB, &gpio);

    DMA_DeInit(DMA1_Channel1);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)adc_buffer;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = SAMPLE_COUNT;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_Low;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC | DMA_IT_TE, ENABLE);
    irq.NVIC_IRQChannel = DMA1_Channel1_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 8;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
}

static int battery_adc_init(void)
{
    ADC_InitTypeDef adc;
    uint8_t rank;
    TickType_t start;

    ADC_DeInit(ADC1);
    ADC_StructInit(&adc);
    adc.ADC_ScanConvMode = ENABLE;
    adc.ADC_ContinuousConvMode = DISABLE;
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    adc.ADC_NbrOfChannel = SAMPLE_COUNT;
    ADC_Init(ADC1, &adc);
    /* One SWSTART runs exactly one sequence, all ranks read PB1. */
    for (rank = 1; rank <= SAMPLE_COUNT; ++rank)
        ADC_RegularChannelConfig(ADC1, ADC_Channel_9, rank, ADC_SampleTime_55Cycles5);

    ADC_Cmd(ADC1, ENABLE);
    vTaskDelay(2); /* Allow at least one full Tick for power-up. */
    start = xTaskGetTickCount();
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1)) {
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(5)) return 0;
    }
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1)) {
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(5)) return 0;
    }
    (void)ADC_GetConversionValue(ADC1);
    ADC_DMACmd(ADC1, ENABLE);
    return 1;
}

void DMA1_Channel1_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    uint32_t events = 0;
    if (DMA_GetITStatus(DMA1_IT_TC1)) events |= DMA_DONE;
    if (DMA_GetITStatus(DMA1_IT_TE1)) events |= DMA_ERROR;
    DMA_ClearITPendingBit(DMA1_IT_GL1);
    if (events) {
        xTaskNotifyFromISR(battery_handle, events, eSetBits, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

static uint32_t capture_batch(void)
{
    uint32_t events;
    DMA_SetCurrDataCounter(DMA1_Channel1, SAMPLE_COUNT);
    DMA_Cmd(DMA1_Channel1, ENABLE);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    if (xTaskNotifyWait(0, UINT32_MAX, &events, pdMS_TO_TICKS(DMA_TIMEOUT_MS)) != pdTRUE) {
        events = 0;
        ++dma_timeouts;
    } else if (events & DMA_ERROR) {
        ++dma_errors;
    }
    DMA_Cmd(DMA1_Channel1, DISABLE);
    if (events != DMA_DONE) {
        uint32_t discarded;
        /* Stop the old sequence before draining a late completion. */
        taskENTER_CRITICAL();
        ADC_Cmd(ADC1, DISABLE);
        DMA_ClearITPendingBit(DMA1_IT_GL1);
        NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
        taskEXIT_CRITICAL();
        (void)xTaskNotifyWait(0, UINT32_MAX, &discarded, 0);
    }
    return events;
}

static void BatteryTask(void *argument)
{
    BatteryData data = {0};
    TickType_t last_wake;
    int ready = 0;
    (void)argument;
    battery_io_init();
    last_wake = xTaskGetTickCount();
    for (;;) {
        uint32_t events = 0;
        if (!ready) {
            ready = battery_adc_init();
            if (!ready) ++calibration_errors;
        }
        if (ready) {
            events = capture_batch();
            ready = events == DMA_DONE;
        }

        update_battery(&data, events, adc_buffer, xTaskGetTickCount());
        GPIO_WriteBit(GPIOA, GPIO_Pin_3, data.low_battery ? Bit_RESET : Bit_SET);
        xQueueOverwrite(battery_queue, &data);
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

BaseType_t battery_peek(BatteryData *data)
{
    return xQueuePeek(battery_queue, data, 0);
}

void battery_create_task(void)
{
    battery_queue = xQueueCreateStatic(1, sizeof(BatteryData), queue_storage, &queue_cb);
    configASSERT(battery_queue != NULL);
    battery_handle = xTaskCreateStatic(BatteryTask, "BatteryTask", STACK_WORDS, NULL,
                                       2, battery_stack, &battery_cb);
    configASSERT(battery_handle != NULL);
}
#endif
