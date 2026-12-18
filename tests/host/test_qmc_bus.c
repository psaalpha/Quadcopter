#include <stdint.h>
#include <assert.h>

/* Model open-drain GPIO at bit level. Each step has the expected master
 * drive level and the level the sensor leaves on SDA. No timing model. */
#define QUADCOPTER_RTOS_SUPPORT_H
enum { GPIOB, GPIO_Mode_Out_OD, GPIO_Speed_2MHz, RCC_APB2Periph_GPIOB, ENABLE,
       GPIO_Pin_10 = 1024, GPIO_Pin_11 = 2048, Bit_RESET = 0, Bit_SET = 1 };
typedef struct { unsigned GPIO_Pin, GPIO_Mode, GPIO_Speed; } GPIO_InitTypeDef;
#define pdMS_TO_TICKS(ms) (ms)
static void vTaskDelay(unsigned ticks) { assert(ticks >= 10); }
void Delay_us(uint32_t us) { assert(us >= 5); }
static void RCC_APB2PeriphClockCmd(int periph, int enable)
{
    assert(periph == RCC_APB2Periph_GPIOB && enable == ENABLE);
}

static unsigned lines, count, index_bit, starts, stops;
static int clock_stuck;
static struct { int release, level; } script[256];

static void GPIO_Init(int port, GPIO_InitTypeDef *gpio)
{
    assert(port == GPIOB && gpio->GPIO_Pin == (GPIO_Pin_10 | GPIO_Pin_11));
    assert(gpio->GPIO_Mode == GPIO_Mode_Out_OD && lines == gpio->GPIO_Pin);
}

static void GPIO_SetBits(int port, unsigned pins)
{
    assert(port == GPIOB);
    if (pins == GPIO_Pin_11 && lines == GPIO_Pin_10) ++stops;
    lines |= pins;
}

static void GPIO_ResetBits(int port, unsigned pins)
{
    assert(port == GPIOB);
    if (pins == GPIO_Pin_11 && lines == (GPIO_Pin_10 | GPIO_Pin_11)) ++starts;
    lines &= ~pins;
}

static void GPIO_WriteBit(int port, unsigned pin, int release)
{
    assert(port == GPIOB && pin == GPIO_Pin_11 && !(lines & GPIO_Pin_10));
    assert(index_bit < count && script[index_bit].release == release);
    if (release) lines |= pin;
    else lines &= ~pin;
}

static int GPIO_ReadInputDataBit(int port, unsigned pin)
{
    assert(port == GPIOB && (lines & GPIO_Pin_10));
    if (pin == GPIO_Pin_10) return !clock_stuck;
    assert(pin == GPIO_Pin_11);
    /* START, repeated START and STOP manually release SDA. */
    if (index_bit == count || script[index_bit].release == 2) {
        assert(index_bit < count && (lines & GPIO_Pin_11));
        ++index_bit;
        return 1;
    }
    return script[index_bit++].level;
}

#include "qmc5883p.c"

static void bit(int release, int level)
{
    assert(count < sizeof(script) / sizeof(script[0]));
    script[count].release = release;
    script[count++].level = level;
}

static void send(unsigned value, int nack)
{
    unsigned mask;
    for (mask = 128; mask; mask >>= 1) bit(!!(value & mask), !!(value & mask));
    bit(1, nack);
}

static void receive(unsigned value, int last)
{
    unsigned mask;
    for (mask = 128; mask; mask >>= 1) bit(1, !!(value & mask));
    bit(last, last);
}

static void address(unsigned reg)
{
    bit(2, 1);
    send(0x58, 0);
    send(reg, 0);
}

static void expect_write(unsigned reg, unsigned value)
{
    address(reg);
    send(value, 0);
    bit(2, 1);
}

static void expect_read(unsigned reg, const uint8_t *bytes, unsigned len)
{
    unsigned i;
    address(reg);
    bit(2, 1);
    send(0x59, 0);
    for (i = 0; i < len; ++i) receive(bytes[i], i + 1 == len);
    bit(2, 1);
}

static void done(unsigned expected_starts, unsigned expected_stops)
{
    assert(index_bit == count && lines == (SCL | SDA));
    assert(starts == expected_starts && stops == expected_stops);
    starts = stops = index_bit = count = 0;
}

int main(void)
{
    int16_t raw[3];
    uint8_t id = 0x80, status = 0;
    const uint8_t xyz[] = {0xfe, 0xff, 0, 0x80, 0x34, 0x12};
    expect_write(0x0b, 0x80);
    expect_read(0, &id, 1);
    expect_write(0x0b, 0x0c);
    expect_write(0x0a, 0x05);
    assert(qmc_init());
    done(5, 4);
    expect_read(0x09, &status, 1);
    assert(qmc_read(raw) == MAG_NOT_READY);
    done(2, 1);
    status = 3;
    expect_read(0x09, &status, 1);
    assert(qmc_read(raw) == MAG_OVERFLOW);
    done(2, 1);
    status = 1;
    expect_read(0x09, &status, 1);
    expect_read(0x01, xyz, 6);
    assert(qmc_read(raw) == MAG_NEW);
    assert(raw[0] == -2 && raw[1] == INT16_MIN && raw[2] == 0x1234);
    done(4, 2);
    bit(2, 1);
    send(0x58, 1);
    bit(2, 1);
    assert(qmc_read(raw) == MAG_IO_ERROR);
    done(1, 1);
    clock_stuck = 1;
    assert(qmc_read(raw) == MAG_IO_ERROR);
    return 0;
}
