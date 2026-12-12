#include "stm32f10x.h"
#include "rtos_support.h"
#include "queue.h"
#include "tuning.h"
#include "health.h"
#include <string.h>

#define SIZE_RX 256u
#define RX_READY 1u
#define REPLY_READY 2u
#define LOG_READY   4u
#define TX_DONE     8u
#define UART_ERRORS (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)

static TaskHandle_t handle;
static StaticTask_t cb;
static StackType_t stack[384];
static StaticQueue_t mailbox_cb[3];
static uint8_t storage[2][sizeof(GainCommand)], reply_storage;
static QueueHandle_t commands[2], replies; /* index 0 inner, 1 outer */
static volatile uint8_t rx[SIZE_RX];
typedef enum { TX_IDLE, TX_LOG, TX_REPLY } TxState;
typedef enum { REPLY_NONE, REPLY_SUCCESS, REPLY_ERROR } ReplyState;
static volatile TxState tx_state;
static ReplyState pending_reply;
static QueueHandle_t logs;
static StaticQueue_t log_cb;
static uint8_t log_storage[sizeof(ErrorReport)];
/* Per line: name, two 10-digit uint32 values and six punctuation/CRLF bytes. */
#define LOG_NAME_SIZE 16u
static char log_text[ERROR_COUNT * (LOG_NAME_SIZE - 1u + 20u + 6u) + 1u];
static volatile uint32_t write_total, last_write_pos, epoch;
static uint32_t read_total, read_epoch;
static volatile uint32_t rx_errors, rx_drops, tx_errors, unexpected_commands;
static GainParser parser;
static uint8_t awaiting;

static void init_serial(void)
{
    GPIO_InitTypeDef pin;
    USART_InitTypeDef uart;
    DMA_InitTypeDef dma;
    NVIC_InitTypeDef irq;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    pin.GPIO_Pin = GPIO_Pin_9;
    pin.GPIO_Speed = GPIO_Speed_50MHz;
    pin.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &pin);
    pin.GPIO_Pin = GPIO_Pin_10;
    pin.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &pin);
    USART_StructInit(&uart); /* 8N1, TX + RX, no flow control */
    uart.USART_BaudRate = 38400;
    USART_Init(USART1, &uart);

    DMA_DeInit(DMA1_Channel5);
    DMA_DeInit(DMA1_Channel4);
    DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)rx;
    dma.DMA_BufferSize = SIZE_RX;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_Mode = DMA_Mode_Circular;
    dma.DMA_Priority = DMA_Priority_High;
    DMA_Init(DMA1_Channel5, &dma);
    DMA_ITConfig(DMA1_Channel5, DMA_IT_HT | DMA_IT_TC | DMA_IT_TE, ENABLE);
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_DIR = DMA_DIR_PeripheralDST;
    dma.DMA_Priority = DMA_Priority_Medium;
    DMA_Init(DMA1_Channel4, &dma); /* CMAR and count set before each TX */
    DMA_ITConfig(DMA1_Channel4, DMA_IT_TC | DMA_IT_TE, ENABLE);

    irq.NVIC_IRQChannelCmd = ENABLE;
    irq.NVIC_IRQChannelPreemptionPriority = 8;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannel = USART1_IRQn;
    NVIC_Init(&irq);
    irq.NVIC_IRQChannel = DMA1_Channel5_IRQn;
    NVIC_Init(&irq);
    irq.NVIC_IRQChannel = DMA1_Channel4_IRQn;
    NVIC_Init(&irq);
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
    USART_ITConfig(USART1, USART_IT_ERR, ENABLE);
    DMA_Cmd(DMA1_Channel5, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Tx | USART_DMAReq_Rx, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

static uint32_t position(void)
{
    return (SIZE_RX - DMA_GetCurrDataCounter(DMA1_Channel5)) % SIZE_RX;
}

/* Both RX IRQs have the same priority. Two pending half boundaries
 * are treated as ambiguous, since flags cannot count multiple laps. */
#define BOUNDARIES (DMA1_FLAG_HT5 | DMA1_FLAG_TC5)
static void rx_progress(uint32_t error)
{
    BaseType_t wake = pdFALSE;
    uint32_t flags = DMA1->ISR;
    if (error || (flags & DMA1_FLAG_TE5) || (flags & BOUNDARIES) == BOUNDARIES) {
        DMA_Cmd(DMA1_Channel5, DISABLE);
        DMA_ClearFlag(DMA1_FLAG_GL5);
        DMA_SetCurrDataCounter(DMA1_Channel5, SIZE_RX);
        write_total = last_write_pos = 0;
        ++epoch;
        ++rx_errors;
        DMA_Cmd(DMA1_Channel5, ENABLE);
    } else {
        uint32_t pos, delta;
        if (flags & BOUNDARIES) DMA_ClearFlag(flags & BOUNDARIES);
        pos = position();
        delta = (pos + SIZE_RX - last_write_pos) % SIZE_RX;
        if (!delta) return;
        write_total += delta;
        last_write_pos = pos;
    }
    xTaskNotifyFromISR(handle, RX_READY, eSetBits, &wake);
    portYIELD_FROM_ISR(wake);
}

void USART1_IRQHandler(void)
{
    uint32_t status = USART1->SR;
    if (!(status & (USART_FLAG_IDLE | UART_ERRORS))) return;
    (void)USART1->DR;
    rx_progress(status & UART_ERRORS);
}

void DMA1_Channel5_IRQHandler(void)
{
    if (DMA1->ISR & (BOUNDARIES | DMA1_FLAG_TE5)) rx_progress(0);
}

void DMA1_Channel4_IRQHandler(void)
{
    BaseType_t wake = pdFALSE;
    uint32_t flags = DMA1->ISR;
    if (!(flags & (DMA1_FLAG_TE4 | DMA1_FLAG_TC4))) return;
    DMA_Cmd(DMA1_Channel4, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL4);
    if (flags & DMA1_FLAG_TE4) ++tx_errors;
    tx_state = TX_IDLE;
    xTaskNotifyFromISR(handle, TX_DONE, eSetBits, &wake);
    portYIELD_FROM_ISR(wake);
}

static void start_tx(const char *text, uint16_t length, TxState state)
{
    tx_state = state;
    DMA1_Channel4->CMAR = (uint32_t)text;
    DMA_SetCurrDataCounter(DMA1_Channel4, length);
    DMA_Cmd(DMA1_Channel4, ENABLE);
}

void bluetooth_read_errors(ErrorReport *report)
{
    report->total[ERR_BT_RX] = rx_errors;
    report->total[ERR_BT_DROP] = rx_drops;
    report->total[ERR_BT_TX] = tx_errors;
    report->total[ERR_BT_UNEXPECTED] = unexpected_commands;
}

void bluetooth_submit_log(const ErrorReport *report)
{
    xQueueOverwrite(logs, report);
    xTaskNotify(handle, LOG_READY, eSetBits);
}

/* Decimal integers only. Keep printf and its allocator out of the firmware. */
static char *append_count(char *dst, uint32_t value)
{
    char digits[10];
    unsigned n = 0;
    do {
        digits[n++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    while (n) *dst++ = digits[--n];
    return dst;
}

static uint16_t format_log(const ErrorReport *report)
{
    static const char names[ERROR_COUNT][LOG_NAME_SIZE] = {
        "IMU_READ", "IMU_COALESCED", "ANGLE_COALESCED", "RATE_MISSED",
        "RC_CRC", "RC_HW", "RC_AMBIGUOUS", "RC_OVERRUN", "RC_UNCERTAIN",
        "BT_RX", "BT_DROP", "BT_TX", "BT_UNEXPECTED"
    };
    unsigned i;
    char *dst = log_text;
    for (i = 0; i < ERROR_COUNT; ++i) {
        size_t length = strlen(names[i]);
        memcpy(dst, names[i], length);
        dst += length;
        *dst++ = '=';
        dst = append_count(dst, report->total[i]);
        *dst++ = '(';
        *dst++ = '+';
        dst = append_count(dst, report->delta[i]);
        *dst++ = ')';
        *dst++ = '\r';
        *dst++ = '\n';
    }
    *dst = '\0';
    return (uint16_t)(dst - log_text);
}

static void service_tx(uint32_t events)
{
    static const char ok[] = "SUCCESS\r\n", err[] = "ERROR\r\n";
    ErrorReport report;
    /* Consume even a discarded log. A TX_DONE wake retries only the reply. */
    int got_log = (events & LOG_READY) && xQueueReceive(logs, &report, 0) == pdPASS;
    if (tx_state != TX_IDLE) return;
    if (pending_reply != REPLY_NONE) {
        if (pending_reply == REPLY_SUCCESS)
            start_tx(ok, sizeof(ok) - 1u, TX_REPLY);
        else
            start_tx(err, sizeof(err) - 1u, TX_REPLY);
        pending_reply = REPLY_NONE;
    } else if (got_log && !awaiting) {
        start_tx(log_text, format_log(&report), TX_LOG);
    }
}

/* IRQ metadata is stable in the critical section. DMA still advances. */
static int intact(void)
{
    uint32_t backlog = write_total - read_total;
    uint32_t live = (position() + SIZE_RX - last_write_pos) % SIZE_RX;
    uint32_t flags = DMA1->ISR;
    return epoch == read_epoch && backlog <= SIZE_RX && live <= SIZE_RX - backlog
        && (flags & BOUNDARIES) != BOUNDARIES && !(flags & DMA1_FLAG_TE5)
        && !(USART1->SR & UART_ERRORS);
}

static unsigned copy_chunk(uint8_t *bytes, unsigned capacity)
{
    unsigned n, i;
    taskENTER_CRITICAL();
    if (read_epoch != epoch) {
        parser.collecting = 0;
        read_epoch = epoch;
        read_total = 0;
    }
    n = write_total - read_total;
    if (n > capacity) n = capacity;
    if (n && intact()) {
        taskEXIT_CRITICAL();
        for (i = 0; i < n; ++i) bytes[i] = rx[(read_total+i) % SIZE_RX];
        taskENTER_CRITICAL();
        if (intact()) {
            read_total += n;
            taskEXIT_CRITICAL();
            return n;
        }
    }
    if (n) {
        ++rx_drops;
        parser.collecting = 0;
        if (read_epoch == epoch) read_total = write_total;
    }
    taskEXIT_CRITICAL();
    return 0;
}

static void consume_byte(uint8_t byte)
{
    GainCommand cmd;
    int result = gain_feed(&parser, byte, &cmd);
    if (!result) return;
    if (awaiting || pending_reply != REPLY_NONE || tx_state == TX_REPLY) {
        ++unexpected_commands; /* one outstanding request, no TX backlog */
        return;
    }
    if (result < 0 || xQueueSend(commands[cmd.kind == ANGLE_P], &cmd, 0) != pdPASS)
        pending_reply = REPLY_ERROR;
    else
        awaiting = 1;
}

static void BluetoothTask(void *argument)
{
    uint8_t bytes[64], success;
    uint32_t events;
    unsigned n, i;
    (void)argument;
    init_serial();
    for (;;) {
        xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY);
        if ((events & REPLY_READY) && xQueueReceive(replies, &success, 0) == pdPASS) {
            awaiting = 0;
            pending_reply = success ? REPLY_SUCCESS : REPLY_ERROR;
        }
        if (events & RX_READY) {
            n = copy_chunk(bytes, sizeof(bytes));
            for (i = 0; i < n; ++i) consume_byte(bytes[i]);
            if (n == sizeof(bytes)) xTaskNotify(handle, RX_READY, eSetBits);
        }
        service_tx(events);
    }
}

int bluetooth_take_gain(int outer, GainCommand *cmd)
{
    return xQueueReceive(commands[outer], cmd, 0) == pdPASS;
}

void bluetooth_gain_applied(void)
{
    const uint8_t success = 1;
    BaseType_t sent = xQueueSend(replies, &success, 0);
    configASSERT(sent == pdPASS);
    xTaskNotify(handle, REPLY_READY, eSetBits);
}

void bluetooth_create_task(void)
{
    unsigned i;
    for (i = 0; i < 2; ++i) {
        commands[i] = xQueueCreateStatic(1, sizeof(GainCommand), storage[i], &mailbox_cb[i]);
        configASSERT(commands[i] != NULL);
    }
    replies = xQueueCreateStatic(1, sizeof(uint8_t), &reply_storage, &mailbox_cb[2]);
    configASSERT(replies != NULL);
    logs = xQueueCreateStatic(1, sizeof(ErrorReport), log_storage, &log_cb);
    configASSERT(logs != NULL);
    handle = xTaskCreateStatic(BluetoothTask, "Bluetooth", 384, NULL, 2, stack, &cb);
    configASSERT(handle != NULL);
}
