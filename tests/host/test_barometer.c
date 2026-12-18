#include <assert.h>
#include <string.h>
#include "barometer.c"

/* Exercise the Bosch driver, replacing only its SPI and delay callbacks. */
static uint8_t registers[128];
static int fail_read = -1, fail_write = -1;
static unsigned bursts;

static int8_t read_registers(uint8_t address, uint8_t *bytes, uint32_t len, void *context)
{
    uint8_t reg = address & 0x7f;
    (void)context;
    assert((address & 0x80) && len >= 2 && reg + len - 1 <= sizeof registers);
    if (fail_read == reg) return -1;
    if (reg == BMP3_REG_DATA) {
        assert(len == 7);
        ++bursts;
    }
    bytes[0] = 0xa5; /* Dummy must not leak into the payload. */
    memcpy(bytes + 1, registers + reg, len - 1);
    return 0;
}

static int8_t write_registers(uint8_t reg, const uint8_t *bytes, uint32_t len, void *context)
{
    uint32_t i;
    (void)context;
    if (fail_write == reg) return -1;
    /* The first address is separate, followed by data and address/data pairs. */
    assert(len & 1u);
    if (reg == BMP3_REG_OSR) assert(len == 5);
    for (i = 0; i < len; i += 2) {
        if (i) reg = bytes[i - 1];
        assert(reg < sizeof registers);
        registers[reg] = bytes[i];
    }
    return 0;
}

static void delay(uint32_t us, void *context)
{
    (void)context;
    assert(us == 2000 || us == 5000);
}

int main(void)
{
    struct bmp3_dev dev = {0};
    BarometerData data = {0};
    float altitude;
    dev.intf = BMP3_SPI_INTF;
    dev.intf_ptr = &dev;
    dev.read = read_registers;
    dev.write = write_registers;
    dev.delay_us = delay;

    assert(!configure_sensor(&dev)); /* No sensor */
    registers[BMP3_REG_CHIP_ID] = BMP390_CHIP_ID;
    registers[BMP3_REG_SENS_STATUS] = BMP3_CMD_RDY;
    /* Synthetic trim: at zero raw inputs, P = par_p5 * 8 = 100000 Pa. */
    registers[BMP3_REG_CALIB_DATA + 11] = 0xd4;
    registers[BMP3_REG_CALIB_DATA + 12] = 0x30;
    fail_write = BMP3_REG_PWR_CTRL;
    assert(!configure_sensor(&dev));
    fail_write = -1;
    assert(configure_sensor(&dev));
    assert(registers[BMP3_REG_PWR_CTRL] == 0x33);
    assert(registers[BMP3_REG_OSR] == 0x0b);
    assert(registers[BMP3_REG_ODR] == 0x03);
    assert(registers[BMP3_REG_CONFIG] == 0x04);

    assert(poll_sensor(&dev, &data, 20) == NO_SAMPLE);
    registers[BMP3_REG_SENS_STATUS] = BMP3_DRDY_PRESS;
    assert(poll_sensor(&dev, &data, 40) == NO_SAMPLE);
    assert(!bursts && !data.valid && !data.timestamp);
    registers[BMP3_REG_SENS_STATUS] |= BMP3_DRDY_TEMP;
    assert(poll_sensor(&dev, &data, 60) == NEW_SAMPLE);
    assert(bursts == 1 && data.valid && data.timestamp == 60);
    assert(data.pressure == 100000.0f && data.temperature == 0.0f);
    altitude = data.altitude;
    assert(altitude > 110.8f && altitude < 111.0f); /* No startup zeroing. */

    registers[BMP3_REG_SENS_STATUS] = BMP3_DRDY_TEMP;
    assert(poll_sensor(&dev, &data, 80) == NO_SAMPLE);
    assert(bursts == 1 && data.valid && data.timestamp == 60);
    fail_read = BMP3_REG_SENS_STATUS;
    assert(poll_sensor(&dev, &data, 100) == READ_ERROR);
    assert(!data.valid && data.altitude == altitude && data.timestamp == 60);
    registers[BMP3_REG_SENS_STATUS] |= BMP3_DRDY_PRESS;
    fail_read = BMP3_REG_DATA;
    assert(poll_sensor(&dev, &data, 120) == READ_ERROR);
    assert(!data.valid && data.pressure == 100000.0f && data.timestamp == 60);
    fail_read = -1;
    assert(poll_sensor(&dev, &data, 140) == NEW_SAMPLE);
    assert(data.valid && data.timestamp == 140 && bursts == 2);
    return 0;
}
