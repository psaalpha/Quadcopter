/**
  ******************************************************************************
  * @file    crsf.c
  * @brief   CRSF/ExpressLRS 遥控协议解析，基于 USART2 + DMA 环形缓冲。
  *
  *          USART2: PA2(TX) / PA3(RX)
  *          波特率: 420000, 8N1
  *          DMA1_Channel6: USART2_RX 环形接收
  ******************************************************************************
  */

#include "crsf.h"
#include "board_config.h"
#include <string.h>
#ifdef QUADCOPTER_FREERTOS
#include "rtos_support.h"
#include "health.h"
#if configTICK_RATE_HZ != 1000u
#error CRSF timestamps require a 1 ms FreeRTOS tick
#endif
#endif

#define CRSF_BAUDRATE 420000u
#define UART_ERRORS (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)

/* Debug copy only. Readers use the mailbox. */
static volatile RC_Command latest_target;
static float mid_trim = BOARD_RC_MID_TRIM_US;
static int16_t rc_channels[16];
static volatile uint32_t crsf_crc_error_count;
#ifdef QUADCOPTER_FREERTOS
static TaskHandle_t crsf_handle;
static StaticTask_t crsf_cb;
static StackType_t crsf_stack[512];
static volatile uint32_t crsf_released;
static uint32_t crsf_handled;
static TickType_t crsf_progress;
#endif

static volatile uint8_t crsf_dma_buf[CRSF_DMA_BUF_SIZE];
/* At most 128 nonempty IDLE spans fit in 128 unread bytes. Index by the
 * first byte of each span to retain its timestamp even if notifications pile up. */
typedef struct {
    uint32_t ms, cycles;
    uint8_t length;
} idle_span_t;
static volatile idle_span_t spans[CRSF_DMA_BUF_SIZE];
static volatile uint32_t write_total, last_write_pos, rx_epoch; /* ISR */
static uint32_t read_total, read_epoch;                       /* task */
static volatile uint32_t rx_overruns, hardware_errors, ambiguous_samples;
static volatile uint32_t max_idle_delta, max_backlog, uncertain_reads;
static volatile uint32_t max_service_delay_cycles, max_copy_delay_cycles;
static uint32_t span_ms;

static uint32_t cycle_count(void)
{
#ifdef QUADCOPTER_FREERTOS
    return *(volatile uint32_t *)0xE0001004u; /* DWT enabled before scheduler startup */
#else
    return 0u;
#endif
}

/* CRSF 帧解析状态 */
static uint8_t  crsf_frame_buf[CRSF_MAX_FRAME_LEN + 4]; /* sync + len + type + payload + crc */
static uint8_t  crsf_frame_ofs = 0;
static uint8_t  crsf_expected_len = 0;
static uint8_t  crsf_in_frame = 0;

/* 静态函数声明 */
static void crsf_gpio_config(void);
static void crsf_usart_config(void);
static void crsf_dma_config(void);
static void crsf_parse_frame(const uint8_t *frame, uint8_t len);
static void crsf_unpack_rc(const uint8_t *payload);
static void crsf_feed_byte(uint8_t byte);
static uint8_t crsf_crc8_dvb_s2(const uint8_t *data, uint8_t len);

/* 初始化 CRSF 接收链路。 */
static void start_receiver(void)
{
    memset(rc_channels, 0, sizeof(rc_channels));
    crsf_crc_error_count = 0;

    /* 安全默认值：横滚/俯仰/偏航居中，油门最低。 */
    rc_channels[0] = 1500;
    rc_channels[1] = 1500;
    rc_channels[2] = 1000;
    rc_channels[3] = 1500;

    crsf_gpio_config();
    crsf_usart_config();
    crsf_dma_config();
    USART_Cmd(USART2, ENABLE);
}

/* GPIO 配置：PA2=USART2_TX，PA3=USART2_RX。 */
static void crsf_gpio_config(void)
{
    GPIO_InitTypeDef gpio_config;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA2：复用推挽输出。 */
    gpio_config.GPIO_Pin   = GPIO_Pin_2;
    gpio_config.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_config.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio_config);

    /* PA3：浮空输入。 */
    gpio_config.GPIO_Pin  = GPIO_Pin_3;
    gpio_config.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio_config);
}

/* USART2 配置：420000 baud，8N1。 */
static void crsf_usart_config(void)
{
    USART_InitTypeDef usart_config;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    USART_StructInit(&usart_config);
    usart_config.USART_BaudRate            = CRSF_BAUDRATE;
    usart_config.USART_WordLength          = USART_WordLength_8b;
    usart_config.USART_StopBits            = USART_StopBits_1;
    usart_config.USART_Parity              = USART_Parity_No;
    usart_config.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_config.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &usart_config);

    /* USART2_RX 使用 DMA1_Channel6 接收。 */
    USART_DMACmd(USART2, USART_DMAReq_Rx, ENABLE);

}

/* DMA1_Channel6 配置为环形接收。 */
static void crsf_dma_config(void)
{
    DMA_InitTypeDef dma_config;
    NVIC_InitTypeDef irq;

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    DMA_DeInit(DMA1_Channel6);

    dma_config.DMA_PeripheralBaseAddr = (uint32_t)&(USART2->DR);
    dma_config.DMA_MemoryBaseAddr     = (uint32_t)crsf_dma_buf;
    dma_config.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma_config.DMA_BufferSize         = CRSF_DMA_BUF_SIZE;
    dma_config.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma_config.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma_config.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma_config.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma_config.DMA_Mode               = DMA_Mode_Circular;
    dma_config.DMA_Priority           = DMA_Priority_High;
    dma_config.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel6, &dma_config);

    DMA_ClearFlag(DMA1_FLAG_GL6);
    DMA_ITConfig(DMA1_Channel6, DMA_IT_TE, ENABLE);
    irq.NVIC_IRQChannel = DMA1_Channel6_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 7u;
    irq.NVIC_IRQChannelSubPriority = 0u;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    irq.NVIC_IRQChannel = USART2_IRQn;
    NVIC_Init(&irq);
    USART_ITConfig(USART2, USART_IT_IDLE, ENABLE);
    USART_ITConfig(USART2, USART_IT_ERR, ENABLE);
    DMA_Cmd(DMA1_Channel6, ENABLE);
}

static void reset_parser(void)
{
    crsf_in_frame = 0u;
    crsf_frame_ofs = 0u;
    crsf_expected_len = 0u;
}

/* DMA keeps running under PRIMASK. No HT/TC IRQs: inspect the sticky
 * flags without clearing them in the task. Both flags can conceal whole
 * additional laps. Reject that ambiguity, even for a possible short burst. */
static uint8_t sample_progress(uint32_t *delta, uint32_t *flags)
{
    uint32_t pos = (CRSF_DMA_BUF_SIZE - DMA_GetCurrDataCounter(DMA1_Channel6))
                   % CRSF_DMA_BUF_SIZE;
    uint32_t half = CRSF_DMA_BUF_SIZE / 2u;
    uint32_t expected = 0u;
    *delta = (pos + CRSF_DMA_BUF_SIZE - last_write_pos) % CRSF_DMA_BUF_SIZE;
    *flags = 0u;
    if (DMA_GetFlagStatus(DMA1_FLAG_HT6) != RESET) *flags |= DMA1_FLAG_HT6;
    if (DMA_GetFlagStatus(DMA1_FLAG_TC6) != RESET) *flags |= DMA1_FLAG_TC6;
    if (last_write_pos % half + *delta >= CRSF_DMA_BUF_SIZE) return 0u;
    if (last_write_pos % half + *delta >= half)
        expected = last_write_pos < half ? DMA1_FLAG_HT6 : DMA1_FLAG_TC6;
    return *flags == expected;
}

/* Only the ISR starts a new producer epoch. The consumer resets its own
 * cursor and any partial frame when it next observes the epoch change. */
static void restart_rx_from_isr(void)
{
    DMA_Cmd(DMA1_Channel6, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL6);
    DMA_SetCurrDataCounter(DMA1_Channel6, CRSF_DMA_BUF_SIZE);
    last_write_pos = 0u;
    write_total = 0u;
    rx_epoch++;
    DMA_Cmd(DMA1_Channel6, ENABLE);
}

static void notify_crsf_from_isr(void)
{
#ifdef QUADCOPTER_FREERTOS
    BaseType_t woken = pdFALSE;
    ++crsf_released;
    vTaskNotifyGiveFromISR(crsf_handle, &woken);
    portYIELD_FROM_ISR(woken);
#endif
}

void DMA1_Channel6_IRQHandler(void)
{
    if (DMA_GetFlagStatus(DMA1_FLAG_TE6) == RESET) return;
    hardware_errors++;
    restart_rx_from_isr();
    notify_crsf_from_isr();
}

void USART2_IRQHandler(void)
{
    uint32_t entered = cycle_count();
    uint32_t idle_ms = (uint32_t)xTaskGetTickCountFromISR(); /* 1 ms per tick */
    uint32_t status = USART2->SR;
    uint32_t delta, flags;
    if (!(status & (USART_FLAG_IDLE | UART_ERRORS))) return;
    (void)USART2->DR; /* F1: SR then DR clears IDLE and UART errors. */
    if ((status & UART_ERRORS) || DMA_GetFlagStatus(DMA1_FLAG_TE6) != RESET) {
        hardware_errors++;
        restart_rx_from_isr();
    } else if (!sample_progress(&delta, &flags)) {
        ambiguous_samples++;
        restart_rx_from_isr();
    } else {
        if (flags) DMA_ClearFlag(flags);
        if (!delta) return;
        spans[last_write_pos].cycles = entered;
        spans[last_write_pos].ms = idle_ms;
        spans[last_write_pos].length = (uint8_t)delta;
        if (delta > max_idle_delta) max_idle_delta = delta;
        write_total += delta;
        last_write_pos = write_total % CRSF_DMA_BUF_SIZE;
    }
    notify_crsf_from_isr();
}

/* Called with IRQs masked so ISR metadata and the live DMA position refer
 * to the same epoch. Exactly 128 unread bytes still fit. */
static uint8_t unread_intact(void)
{
    uint32_t delta, flags, backlog = write_total - read_total;
    if (backlog > max_backlog) max_backlog = backlog;
    if (backlog > CRSF_DMA_BUF_SIZE) {
        rx_overruns++;
        return 0u;
    }
    if (!sample_progress(&delta, &flags)) {
        uncertain_reads++;
        return 0u;
    }
    if (delta > CRSF_DMA_BUF_SIZE - backlog) {
        rx_overruns++;
        return 0u;
    }
    return DMA_GetFlagStatus(DMA1_FLAG_TE6) == RESET && !(USART2->SR & UART_ERRORS);
}

static void consume_span(void)
{
    uint8_t bytes[CRSF_DMA_BUF_SIZE];
    idle_span_t span;
    uint32_t i, delay, mask = __get_PRIMASK();
    __disable_irq();
    if (rx_epoch != read_epoch) {
        read_epoch = rx_epoch;
        read_total = 0u;
        reset_parser();
    }
    if (write_total == read_total) {
        __set_PRIMASK(mask);
        return;
    }
    if (!unread_intact()) {
        read_total = write_total;
        reset_parser();
        __set_PRIMASK(mask);
        return;
    }
    span = spans[read_total % CRSF_DMA_BUF_SIZE];
    delay = cycle_count() - span.cycles;
    if (delay > max_service_delay_cycles) max_service_delay_cycles = delay;
    __set_PRIMASK(mask);

    for (i = 0u; i < span.length; ++i)
        bytes[i] = crsf_dma_buf[(read_total + i) % CRSF_DMA_BUF_SIZE];

    __disable_irq();
    if (read_epoch != rx_epoch || !unread_intact()) {
        if (read_epoch == rx_epoch) read_total = write_total;
        reset_parser();
        __set_PRIMASK(mask);
        return;
    }
    read_total += span.length;
    delay = cycle_count() - span.cycles;
    __set_PRIMASK(mask);
    if (delay > max_copy_delay_cycles) max_copy_delay_cycles = delay;
    span_ms = span.ms;
    for (i = 0u; i < span.length; ++i) crsf_feed_byte(bytes[i]);
}

#ifdef QUADCOPTER_FREERTOS
static void rc_aux_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* Set the output latch high before enabling the active-low signals. */
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_5;
    GPIO_SetBits(GPIOA, gpio.GPIO_Pin);
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &gpio);
}

static void rc_aux_apply(const RC_Command *rc)
{
    /* PA0 -> Slave PA1. The slave tracks the current servo level. */
    if (rc->servo)
        GPIO_ResetBits(GPIOA, GPIO_Pin_0);
    else
        GPIO_SetBits(GPIOA, GPIO_Pin_0);

    /* PA5 -> Slave PA8. The slave triggers on the completed low pulse. */
    if (rc->mag_calibrate)
        GPIO_ResetBits(GPIOA, GPIO_Pin_5);
    else
        GPIO_SetBits(GPIOA, GPIO_Pin_5);
}

static void CRSF_Task(void *argument)
{
    (void)argument;
    rc_aux_init();
    start_receiver(); /* The handle and scheduler are ready before IRQ enable. */
    for (;;) {
        /* One count per span or reset. Stale counts after a drop are harmless. */
        if (ulTaskNotifyTake(pdFALSE, portMAX_DELAY) != 0u) {
            consume_span();
            crsf_progress = xTaskGetTickCount();
            ++crsf_handled;
        }
    }
}

void crsf_read_health(HealthInputs *sample)
{
    sample->rc.last_progress_tick = crsf_progress;
    sample->rc.last_valid_data_tick = latest_target.valid_frame_ms;
    sample->rc_valid = latest_target.valid;
    sample->rc_pending = crsf_released != crsf_handled;
}

void crsf_read_errors(ErrorReport *report)
{
    report->total[ERR_RC_CRC] = crsf_crc_error_count;
    report->total[ERR_RC_HW] = hardware_errors;
    report->total[ERR_RC_AMBIGUOUS] = ambiguous_samples;
    report->total[ERR_RC_OVERRUN] = rx_overruns;
    report->total[ERR_RC_UNCERTAIN] = uncertain_reads;
}

static QueueHandle_t rc_queue;
static StaticQueue_t rc_cb;
static uint8_t rc_storage[sizeof(RC_Command)];

QueueHandle_t crsf_create_task(void)
{
    rc_queue = xQueueCreateStatic(1, sizeof(RC_Command), rc_storage, &rc_cb);
    configASSERT(rc_queue != NULL);
    crsf_handle = xTaskCreateStatic(CRSF_Task, "CRSF", 512u, NULL, 4u, crsf_stack, &crsf_cb);
    configASSERT(crsf_handle != NULL);
    return rc_queue;
}
#endif

static float limit(float value, float low, float high)
{
    return value < low ? low : value > high ? high : value;
}

static int16_t stick_percent(int16_t pulse)
{
    return (int16_t)limit((pulse - 1500.0f - mid_trim) / 5.0f, -100, 100);
}

static void update_target(void)
{
    RC_Command target = {0};
    uint32_t mask;
    target.roll_percent = stick_percent(rc_channels[BOARD_RC_CHANNEL_ROLL]);
    target.pitch_percent = stick_percent(rc_channels[BOARD_RC_CHANNEL_PITCH]);
    target.yaw_dps_x10 = (int16_t)limit((rc_channels[BOARD_RC_CHANNEL_YAW] - 1500) * 1.8f, -900, 900);
    target.throttle_percent = (uint8_t)((rc_channels[BOARD_RC_CHANNEL_THROTTLE] - 1000) / 10);
    target.servo = rc_channels[BOARD_RC_CHANNEL_SERVO] > 1500;
    target.mag_calibrate = rc_channels[BOARD_RC_CHANNEL_MAG] > 1500;
    target.valid_frame_ms = span_ms; /* IDLE that included the CRC byte */
    target.sequence = latest_target.sequence + 1u;
    target.valid = 1u;
    mask = __get_PRIMASK();
    __disable_irq();
    if (read_epoch == rx_epoch && DMA_GetFlagStatus(DMA1_FLAG_TE6) == RESET &&
        !(USART2->SR & UART_ERRORS)) {
        latest_target = target;
        __set_PRIMASK(mask);
#ifdef QUADCOPTER_FREERTOS
        xQueueOverwrite(rc_queue, &target);
        rc_aux_apply(&target);
#endif
        return;
    }
    __set_PRIMASK(mask);
}

/* 单字节喂入 CRSF 帧状态机：SYNC -> LEN -> TYPE/PAYLOAD/CRC。 */
static void crsf_feed_byte(uint8_t byte)
{
    if (!crsf_in_frame)
    {
        /* 查找同步字节。 */
        if (byte == CRSF_SYNC_BYTE_RC || byte == CRSF_SYNC_BYTE_TLM)
        {
            crsf_frame_buf[0] = byte;
            crsf_frame_ofs    = 1;
            crsf_in_frame     = 1;
            crsf_expected_len = 0;
        }
        return;
    }

    /* 保存当前帧字节。 */
    if (crsf_frame_ofs < sizeof(crsf_frame_buf))
    {
        crsf_frame_buf[crsf_frame_ofs] = byte;
    }
    crsf_frame_ofs++;

    if (crsf_frame_ofs == 2)
    {
        /* 长度字节包含 type + payload + crc。 */
        crsf_expected_len = byte;
        if (crsf_expected_len < 2u || crsf_expected_len > CRSF_MAX_FRAME_LEN)
        {
            /* 长度非法，放弃当前帧。 */
            crsf_in_frame = 0;
            crsf_frame_ofs = 0;
        }
    }

    if (crsf_in_frame && crsf_frame_ofs >= (uint8_t)(crsf_expected_len + 2))
    {
        /* 帧完整：sync(1) + len(1) + payload(len)。 */
        crsf_parse_frame(crsf_frame_buf, crsf_frame_ofs);
        crsf_in_frame = 0;
        crsf_frame_ofs = 0;
    }
}

/* 解析完整 CRSF 帧，格式：[sync][len][type][payload...][crc]。 */
static void crsf_parse_frame(const uint8_t *frame, uint8_t len)
{
    uint8_t calculated_crc;
    uint8_t received_crc;
    uint8_t type;

    if (len < 4u) return; /* 最小帧：sync + len + type + crc */
    if (len != (uint8_t)(frame[1] + 2u)) return;

    /* CRSF CRC覆盖type和payload，不包含sync、length和末尾CRC。 */
    received_crc = frame[len - 1u];
    calculated_crc = crsf_crc8_dvb_s2(&frame[2], (uint8_t)(len - 3u));
    if (calculated_crc != received_crc)
    {
        crsf_crc_error_count++;
        return;
    }

    type = frame[2];

    switch (type)
    {
    case CRSF_TYPE_RC_CHANNELS:
        /* RC 通道 payload 为 22 字节：16 通道 * 11 bit。 */
        if (frame[1] == (CRSF_RC_CHANNELS_PAYLOAD + 2u) &&
            len == (CRSF_RC_CHANNELS_PAYLOAD + 4u))
        {
            crsf_unpack_rc(&frame[3]);
            update_target();
        }
        break;

    case CRSF_TYPE_LINK_STATS:
    case CRSF_TYPE_ATTITUDE:
    case CRSF_TYPE_BATTERY:
    case CRSF_TYPE_GPS:
    case CRSF_TYPE_HEARTBEAT:
    default:
        /* 其他帧类型当前不处理。 */
        break;
    }
}

/* CRSF标准CRC8 DVB-S2，Polynomial = 0xD5。 */
static uint8_t crsf_crc8_dvb_s2(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    uint8_t bit;

    while (len--)
    {
        crc ^= *data++;
        for (bit = 0; bit < 8u; bit++)
        {
            if (crc & 0x80u)
            {
                crc = (uint8_t)((crc << 1) ^ 0xD5u);
            }
            else
            {
                crc <<= 1;
            }
        }
    }

    return crc;
}

/* 解包 16 个 RC 通道。
 * CRSF 使用 22 字节承载 16 个 11bit 通道，LSB-first 打包。
 * 原始范围约 172~1811，对应输出 1000~2000us。
 */
static void crsf_unpack_rc(const uint8_t *payload)
{
    uint16_t raw[16];
    uint8_t  bits_merged  = 0;
    uint32_t read_value   = 0;
    uint8_t  byte_idx     = 0;

    for (int i = 0; i < 16; i++)
    {
        /* 累积至少 11bit 后取出一个通道值。 */
        while (bits_merged < 11)
        {
            read_value |= ((uint32_t)payload[byte_idx]) << bits_merged;
            byte_idx++;
            bits_merged += 8;
        }

        /* 取低 11bit。 */
        raw[i] = (uint16_t)(read_value & 0x07FFu);

        /* 消耗 11bit，继续解析下一通道。 */
        read_value >>= 11;
        bits_merged  -= 11;
    }

    /* 映射到常用 PWM 通道范围 1000~2000us。 */
    for (int i = 0; i < 16; i++)
    {
        if (raw[i] <= CRSF_RC_CH_MIN)
        {
            rc_channels[i] = (int16_t)CRSF_RC_OUT_MIN;
        }
        else if (raw[i] >= CRSF_RC_CH_MAX)
        {
            rc_channels[i] = (int16_t)CRSF_RC_OUT_MAX;
        }
        else
        {
            /* 线性插值。 */
            rc_channels[i] = (int16_t)(
                CRSF_RC_OUT_MIN +
                ((int32_t)(raw[i] - CRSF_RC_CH_MIN) *
                 (int32_t)(CRSF_RC_OUT_MAX - CRSF_RC_OUT_MIN)) /
                (int32_t)(CRSF_RC_CH_MAX - CRSF_RC_CH_MIN)
            );
        }
    }
}
