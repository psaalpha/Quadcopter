#ifndef SLAVE_BAROMETER_H
#define SLAVE_BAROMETER_H

#include "FreeRTOS.h"

typedef struct {
    float pressure;        /* Pa */
    float temperature;     /* degrees Celsius */
    float altitude;        /* m, pressure altitude relative to 101325 Pa */
    TickType_t timestamp;  /* Tick of last successful read */
    uint8_t valid;
} BarometerData;

void barometer_create_task(void);
/* pdFAIL for an empty mailbox. On pdPASS check valid before using the values. */
BaseType_t barometer_peek(BarometerData *data);

#endif
