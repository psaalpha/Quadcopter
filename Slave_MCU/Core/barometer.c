#include <math.h>
#include "barometer.h"
#include "bmp3.h"

#define POLL_MS         20u
#define INIT_RETRY_MS 1000u
#define STACK_WORDS    256u

static int configure_sensor(struct bmp3_dev *dev)
{
    struct bmp3_settings settings = {0};
    uint32_t filters = BMP3_SEL_PRESS_OS | BMP3_SEL_TEMP_OS |
                       BMP3_SEL_IIR_FILTER | BMP3_SEL_ODR;

    if (bmp3_init(dev) != BMP3_OK) return 0;
    settings.press_en = BMP3_ENABLE;
    settings.temp_en = BMP3_ENABLE;
    if (bmp3_set_sensor_settings(BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_EN,
                                 &settings, dev) != BMP3_OK) return 0;

    settings.odr_filter.press_os = BMP3_OVERSAMPLING_8X;
    settings.odr_filter.temp_os = BMP3_OVERSAMPLING_2X;
    settings.odr_filter.iir_filter = BMP3_IIR_FILTER_COEFF_3;
    settings.odr_filter.odr = BMP3_ODR_25_HZ;
    if (bmp3_set_sensor_settings(filters, &settings, dev) != BMP3_OK) return 0;
    settings.op_mode = BMP3_MODE_NORMAL;
    return bmp3_set_op_mode(&settings, dev) == BMP3_OK;
}

typedef enum { NO_SAMPLE, READ_ERROR, NEW_SAMPLE } ReadResult;

static ReadResult poll_sensor(struct bmp3_dev *dev, BarometerData *data, TickType_t now)
{
    const uint8_t both = BMP3_DRDY_PRESS | BMP3_DRDY_TEMP;
    uint8_t status;
    struct bmp3_data sample;

    if (bmp3_get_regs(BMP3_REG_SENS_STATUS, &status, 1, dev) == BMP3_OK) {
        if ((status & both) != both) return NO_SAMPLE;
        if (bmp3_get_sensor_data(BMP3_PRESS_TEMP, &sample, dev) == BMP3_OK &&
            sample.pressure > 0.0) {
            data->pressure = (float)sample.pressure;
            data->temperature = (float)sample.temperature;
            data->altitude = 44330.0f * (1.0f - powf(data->pressure / 101325.0f, 0.190295f));
            data->timestamp = now;
            data->valid = 1;
            return NEW_SAMPLE;
        }
    }
    /* Keep the last measurement and its timestamp together on failure. */
    data->valid = 0;
    return READ_ERROR;
}

#ifdef QUADCOPTER_FREERTOS
#include "rtos_support.h"
#include "queue.h"
#include "bmp390_spi.h"

static StaticTask_t barometer_cb;
static StackType_t barometer_stack[STACK_WORDS];
static StaticQueue_t queue_cb;
static uint8_t queue_storage[sizeof(BarometerData)];
static QueueHandle_t barometer_queue;
static volatile uint32_t barometer_init_errors, barometer_read_errors;

static void BarometerTask(void *argument)
{
    static struct bmp3_dev dev;
    BarometerData data = {0};
    TickType_t wake;
    (void)argument;
    bmp390_spi_init(&dev);
    while (!configure_sensor(&dev)) {
        ++barometer_init_errors;
        xQueueOverwrite(barometer_queue, &data);
        vTaskDelay(pdMS_TO_TICKS(INIT_RETRY_MS));
    }

    wake = xTaskGetTickCount();
    for (;;) {
        ReadResult result;
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
        result = poll_sensor(&dev, &data, xTaskGetTickCount());
        if (result == NO_SAMPLE) continue;
        if (result == READ_ERROR) ++barometer_read_errors;
        xQueueOverwrite(barometer_queue, &data);
    }
}

BaseType_t barometer_peek(BarometerData *data)
{
    return xQueuePeek(barometer_queue, data, 0);
}

void barometer_create_task(void)
{
    TaskHandle_t task;
    barometer_queue = xQueueCreateStatic(1, sizeof(BarometerData), queue_storage, &queue_cb);
    configASSERT(barometer_queue != NULL);
    task = xTaskCreateStatic(BarometerTask, "Barometer", STACK_WORDS, NULL,
                             3, barometer_stack, &barometer_cb);
    configASSERT(task != NULL);
}
#endif
