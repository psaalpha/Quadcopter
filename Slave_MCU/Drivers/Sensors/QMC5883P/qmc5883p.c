#include "qmc5883p.h"
#include "rtos_support.h"
#include "Delay.h"

#define SCL GPIO_Pin_10
#define SDA GPIO_Pin_11
#define ADDRESS 0x2cu
#define DRDY 0x01u
#define OVFL 0x02u

/* PB10/PB11 have external pull-ups. Only MagnetometerTask uses this bus.
 * Preemption may extend a pulse. Do not mask interrupts across a transfer. */
static int clock_high(void)
{
    GPIO_SetBits(GPIOB, SCL);
    Delay_us(5);
    return GPIO_ReadInputDataBit(GPIOB, SCL);
}

static int start(void)
{
    GPIO_SetBits(GPIOB, SDA);
    Delay_us(5);
    if (!clock_high() || !GPIO_ReadInputDataBit(GPIOB, SDA)) return 0;
    GPIO_ResetBits(GPIOB, SDA);
    Delay_us(5);
    GPIO_ResetBits(GPIOB, SCL);
    return 1;
}

static int stop(void)
{
    GPIO_ResetBits(GPIOB, SCL | SDA);
    Delay_us(5);
    if (!clock_high()) {
        GPIO_SetBits(GPIOB, SDA);
        return 0;
    }
    GPIO_SetBits(GPIOB, SDA);
    Delay_us(5);
    return GPIO_ReadInputDataBit(GPIOB, SDA);
}

/* Release SDA to read a bit or to send a one. End each bit with SCL low. */
static int transfer_bit(int release)
{
    int bit;
    GPIO_WriteBit(GPIOB, SDA, release ? Bit_SET : Bit_RESET);
    Delay_us(5);
    if (!clock_high()) return -1;
    bit = GPIO_ReadInputDataBit(GPIOB, SDA);
    GPIO_ResetBits(GPIOB, SCL);
    return bit;
}

static int send_byte(uint8_t value)
{
    unsigned mask;
    for (mask = 0x80; mask; mask >>= 1)
        if (transfer_bit(value & mask) < 0) return 0;
    return transfer_bit(1) == 0;  /* ACK */
}

static int read_regs(uint8_t reg, uint8_t *data, unsigned count)
{
    unsigned i, j;
    int ok = start() && send_byte(ADDRESS << 1) && send_byte(reg) &&
             start() && send_byte((ADDRESS << 1) | 1u);
    for (i = 0; ok && i < count; ++i) {
        uint8_t value = 0;
        for (j = 0; j < 8; ++j) {
            int bit = transfer_bit(1);
            if (bit < 0) {
                ok = 0;
                break;
            }
            value = (uint8_t)((value << 1) | bit);
        }
        data[i] = value;
        if (ok) ok = transfer_bit(i + 1 == count) >= 0; /* final NACK */
    }
    return stop() && ok;
}

static int write_reg(uint8_t reg, uint8_t value)
{
    int ok = start() && send_byte(ADDRESS << 1) && send_byte(reg) && send_byte(value);
    return stop() && ok;
}

int qmc_init(void)
{
    GPIO_InitTypeDef gpio;
    uint8_t id;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_SetBits(GPIOB, SCL | SDA);
    gpio.GPIO_Pin = SCL | SDA;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &gpio);
    if (!write_reg(0x0b, 0x80)) return 0;  /* soft reset */
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
    return read_regs(0x00, &id, 1) && id == 0x80 &&
           write_reg(0x0b, 0x0c) &&  /* RNG[3:2] = 11, +/-2 G, auto set/reset */
           write_reg(0x0a, 0x05);    /* 50 Hz, normal mode */
}

MagResult qmc_read(int16_t raw[3])
{
    uint8_t status, bytes[6];
    unsigned i;
    if (!read_regs(0x09, &status, 1)) return MAG_IO_ERROR;
    if (status & OVFL) return MAG_OVERFLOW;
    if (!(status & DRDY)) return MAG_NOT_READY;
    if (!read_regs(0x01, bytes, sizeof(bytes))) return MAG_IO_ERROR;
    for (i = 0; i < 3; ++i)
        raw[i] = (int16_t)(bytes[2*i] | (bytes[2*i+1] << 8));
    return MAG_NEW;
}
