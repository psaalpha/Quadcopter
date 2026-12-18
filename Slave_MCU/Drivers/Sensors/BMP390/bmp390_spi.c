#include "rtos_support.h"
#include "bmp390_spi.h"

static void spi_start(void)
{
    SPI_InitTypeDef spi;
    SPI_I2S_DeInit(SPI1);
    SPI_StructInit(&spi);
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_DataSize = SPI_DataSize_8b;
    spi.SPI_CPOL = SPI_CPOL_Low;
    spi.SPI_CPHA = SPI_CPHA_1Edge;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

static int wait_flag(uint16_t flag, FlagStatus expected)
{
    unsigned remaining = 2000u;
    while (remaining--) {
        if (SPI_I2S_GetFlagStatus(SPI1, flag) == expected) return 1;
    }
    return 0;
}

/* SPI is full duplex. Drain RX even for the address and write bytes. */
static int exchange(uint8_t tx, uint8_t *rx)
{
    if (!wait_flag(SPI_I2S_FLAG_TXE, SET)) return 0;
    SPI_I2S_SendData(SPI1, tx);
    if (!wait_flag(SPI_I2S_FLAG_RXNE, SET)) return 0;
    *rx = (uint8_t)SPI_I2S_ReceiveData(SPI1);
    return 1;
}

/* Bosch supplies the R/W bit and includes the read dummy byte in len. */
static int8_t transaction(uint8_t address, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    uint32_t i;
    uint8_t discard;
    int ok;
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);
    ok = exchange(address, &discard);
    for (i = 0; ok && i < len; ++i) {
        ok = exchange(tx ? tx[i] : 0xffu, rx ? &rx[i] : &discard);
    }
    if (ok) ok = wait_flag(SPI_I2S_FLAG_BSY, RESET);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
    if (!ok) spi_start(); /* Clear stale RX/overrun state after a timeout. */
    return ok ? 0 : -1;
}

static int8_t spi_read(uint8_t reg, uint8_t *data, uint32_t len, void *context)
{
    (void)context;
    return transaction(reg, NULL, data, len);
}

static int8_t spi_write(uint8_t reg, const uint8_t *data, uint32_t len, void *context)
{
    (void)context;
    return transaction(reg, data, NULL, len);
}

static void sensor_delay(uint32_t us, void *context)
{
    (void)context;
    /* The driver requests 2 or 5 ms during setup. Allow a partial first tick. */
    vTaskDelay(pdMS_TO_TICKS((us + 999u) / 1000u) + 1u);
}

void bmp390_spi_init(struct bmp3_dev *dev)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_SPI1, ENABLE);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
    gpio.GPIO_Pin = GPIO_Pin_4;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);
    spi_start();

    dev->intf = BMP3_SPI_INTF;
    dev->intf_ptr = dev;
    dev->read = spi_read;
    dev->write = spi_write;
    dev->delay_us = sensor_delay;
}
