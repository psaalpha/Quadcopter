#include "crsf.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
extern uint32_t fake_dma_flags;
static uint32_t system_time_ms;
static uint32_t xTaskGetTickCountFromISR(void) { return system_time_ms; }
static uint16_t counter_with_dma_progress(DMA_Channel_TypeDef *channel);
/* White-box access keeps the target private in firmware. Interpose the
 * counter read so the second snapshot can see an unannounced overwrite. */
#define DMA_GetCurrDataCounter counter_with_dma_progress
#include "crsf.c"
#undef DMA_GetCurrDataCounter

static uint8_t crc8(const uint8_t *bytes, unsigned count)
{
    uint8_t crc = 0u;
    unsigned i;
    while (count-- != 0u) {
        crc ^= *bytes++;
        for (i = 0u; i < 8u; ++i) crc = (uint8_t)((crc & 0x80u) ? ((uint32_t)crc << 1) ^ 0xd5u : (uint32_t)crc << 1);
    }
    return crc;
}
static void make_frame(uint8_t frame[26])
{
    unsigned channel, bit;
    memset(frame, 0, 26u);
    frame[0] = 0xc8u; frame[1] = 24u; frame[2] = 0x16u;
    for (channel = 0u; channel < 16u; ++channel) {
        static const uint16_t values[8] = {1811,172,172,1811,1811,172,1811,992};
        uint16_t value = channel < 8u ? values[channel] : 992u;
        for (bit = 0u; bit < 11u; ++bit)
            if (value & (1u << bit)) frame[3u + (channel * 11u + bit) / 8u] |= (uint8_t)(1u << ((channel * 11u + bit) % 8u));
    }
    frame[25] = crc8(frame + 2u, 23u);
}
static void feed(const uint8_t *bytes, unsigned count, uint8_t idle)
{
    unsigned i;
    for (i = 0u; i < count; ++i) {
        DMA_Channel_TypeDef *dma = DMA1_Channel6;
        assert(dma->enabled);
        dma->memory[dma->size - dma->remaining] = bytes[i];
        --dma->remaining;
        if (dma->remaining == dma->size / 2u) {
            fake_dma_flags |= DMA1_FLAG_HT6;
        }
        if (dma->remaining == 0u) {
            dma->remaining = dma->size;
            fake_dma_flags |= DMA1_FLAG_TC6;
        }
    }
    if (idle) { USART2->SR = USART_FLAG_IDLE; USART2_IRQHandler(); USART2->SR = 0u; }
}

static int inject_after_copy;
static uint16_t counter_with_dma_progress(DMA_Channel_TypeDef *channel)
{
    if (inject_after_copy && --inject_after_copy == 0) {
        const uint8_t extra = 0u;
        feed(&extra, 1u, 0u);
    }
    return DMA_GetCurrDataCounter(channel);
}

static void uart_error(void)
{
    USART2->SR = USART_FLAG_IDLE | USART_FLAG_ORE;
    USART2_IRQHandler();
    USART2->SR = 0u;
    consume_span();
}

int main(void)
{
    uint8_t frame[26], noise[256] = {0};
    unsigned i;
    start_receiver();
    make_frame(frame);
    assert(!latest_target.valid);
    feed(frame, 11u, 1u);
    consume_span();
    assert(!latest_target.valid);
    system_time_ms = 4u;
    feed(frame + 11u, 15u, 1u);
    assert(!latest_target.valid); /* ISR never parses */
    system_time_ms = 8u;
    feed(frame, 26u, 1u);
    system_time_ms = 12u;
    consume_span();
    assert(latest_target.sequence == 1u && latest_target.valid_frame_ms == 4u);
    consume_span();
    assert(latest_target.sequence == 2u && latest_target.valid_frame_ms == 8u);
    assert(latest_target.roll_deg == 10 && latest_target.pitch_deg == -10);
    assert(latest_target.yaw_dps_x10 == 900 && latest_target.throttle_percent == 0);
    assert(latest_target.servo && !latest_target.mag_calibrate && latest_target.navigation);
    assert(latest_target.arm == 2u && rc_channels[15] == 1500);

    frame[25] ^= 1u;
    feed(frame, 26u, 1u);
    consume_span();
    assert(crsf_crc_error_count == 1u && latest_target.sequence == 2u);
    frame[2] = CRSF_TYPE_LINK_STATS;
    frame[25] = crc8(frame + 2u, 23u);
    feed(frame, 26u, 1u);
    consume_span();
    assert(latest_target.valid_frame_ms == 8u && latest_target.sequence == 2u);
    make_frame(frame);
    feed(frame, 26u, 1u); /* starts at 104, crosses TC */
    consume_span();
    assert(latest_target.sequence == 3u && rx_overruns == 0u);

    /* Multiple RC frames in a single IDLE span. */
    feed(frame, 26u, 0u);
    consume_span();
    assert(latest_target.sequence == 3u);
    feed(frame, 26u, 1u);
    consume_span();
    assert(latest_target.sequence == 5u);

    /* Entire unobserved laps have zero modulo delta; sticky flags disagree. */
    feed(noise, 256u, 1u);
    consume_span();
    assert(ambiguous_samples == 1u && latest_target.sequence == 5u);
    feed(frame, 26u, 1u);
    feed(noise, 51u, 1u);
    feed(noise, 51u, 1u);
    consume_span(); /* 128 unread bytes fit */
    assert(latest_target.sequence == 6u && rx_overruns == 0u);
    consume_span();
    consume_span();

    feed(frame, 26u, 1u);
    feed(noise, 51u, 1u);
    feed(noise, 51u, 1u);
    inject_after_copy = 2; /* DMA writes byte 129 without any IDLE */
    consume_span();
    assert(rx_overruns == 1u && latest_target.sequence == 6u);
    uart_error();

    for (i = 0u; i < 5u; ++i) feed(frame, 26u, 1u);
    consume_span();
    assert(rx_overruns == 2u && latest_target.sequence == 6u);
    feed(frame, 10u, 1u);
    consume_span();
    fake_dma_flags |= DMA1_FLAG_TE6;
    DMA1_Channel6_IRQHandler();
    consume_span();
    feed(frame + 10u, 16u, 1u);
    consume_span();
    assert(hardware_errors == 2u && latest_target.sequence == 6u);
    uart_error();

    /* Cursor and timestamp rollover: 128 divides the uint32_t modulus. */
    write_total = read_total = UINT32_MAX - 127u;
    for (i = 0u; i < 100u; ++i) {
        system_time_ms = UINT32_MAX - 3u + 4u * i;
        feed(frame, 26u, 1u);
        consume_span();
        assert(latest_target.valid_frame_ms == system_time_ms);
    }
    assert(latest_target.sequence == 106u && read_total == write_total);
    /* Reject an ambiguous burst even when it could be less than a lap.
     * From offset 50, 90 bytes cross both HT and TC. */
    uart_error();
    feed(noise, 50u, 1u);
    consume_span();
    feed(noise, 90u, 1u);
    consume_span();
    assert(ambiguous_samples == 2u && latest_target.sequence == 106u);

    /* Corrupt framing, then a valid frame with opposite stick endpoints. */
    noise[0] = 0xc8u;
    noise[1] = 1u;
    feed(noise, 2u, 1u);
    consume_span();
    memset(frame + 3, 0xff, 22u);
    frame[25] = crc8(frame + 2u, 23u);
    mid_trim = 5.0f;
    roll_trim = 25.0f;
    feed(frame, 26u, 1u);
    consume_span();
    assert(latest_target.sequence == 107u && latest_target.arm == 1u);
    assert(latest_target.roll_deg == 30.0f && latest_target.throttle_percent == 100u);
    memset(frame + 3, 0, 22u);
    frame[25] = crc8(frame + 2u, 23u);
    feed(frame, 26u, 1u);
    consume_span();
    assert(latest_target.sequence == 108u && latest_target.arm == 0u);
    assert(latest_target.yaw_dps_x10 == -900 && latest_target.throttle_percent == 0u);
    puts("CRSF IDLE span, mapping and recovery tests passed");
    return 0;
}
