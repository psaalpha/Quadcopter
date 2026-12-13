#include <assert.h>
#include <math.h>
#include "battery.c"

static uint16_t samples[SAMPLE_COUNT];

static void fill(uint16_t value)
{
    unsigned i;
    for (i = 0; i < SAMPLE_COUNT; ++i) samples[i] = value;
}

int main(void)
{
    BatteryData data = {0};
    float previous;

    update_battery(&data, 0, NULL, 10);
    assert(!data.valid && !data.low_battery && data.timestamp == 0);

    /* Remove one high spike and one dropout. Preserve fractional ADC counts. */
    fill(3600);
    samples[0] = 4095;
    samples[1] = 0;
    samples[2] = 3607;
    update_battery(&data, DMA_DONE, samples, 20);
    assert(fabsf(data.voltage - 3600.5f * 13.2f / 4095.0f) < 0.00001f);
    assert(data.valid && !data.low_battery && data.timestamp == 20);

    /* Adjacent ADC codes on either side of the low voltage threshold. */
    fill(3258);
    update_battery(&data, DMA_DONE, samples, 30);
    assert(data.valid && !data.low_battery);
    fill(3257);
    update_battery(&data, DMA_DONE, samples, 40);
    assert(data.valid && data.low_battery && data.timestamp == 40);
    previous = data.voltage;

    /* No failed transfer may touch the DMA array or refresh the timestamp. */
    update_battery(&data, DMA_DONE | DMA_ERROR, NULL, 50);
    assert(!data.valid && !data.low_battery && data.voltage == previous && data.timestamp == 40);
    update_battery(&data, DMA_ERROR, NULL, 60);
    assert(!data.valid && !data.low_battery && data.voltage == previous && data.timestamp == 40);
    update_battery(&data, 0, NULL, 70);
    assert(!data.valid && !data.low_battery && data.voltage == previous && data.timestamp == 40);

    fill(156);
    update_battery(&data, DMA_DONE, samples, UINT32_MAX);
    assert(data.valid && data.low_battery && data.timestamp == UINT32_MAX);
    fill(155);
    update_battery(&data, DMA_DONE, samples, 0);
    assert(!data.valid && !data.low_battery && data.voltage < 0.5f && data.timestamp == UINT32_MAX);
    fill(4095);
    update_battery(&data, DMA_DONE, samples, 1);
    assert(data.valid && !data.low_battery && data.timestamp == 1);
    assert(fabsf(data.voltage - 13.2f) < 0.00001f);
    return 0;
}
