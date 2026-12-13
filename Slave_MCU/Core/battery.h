#ifndef SLAVE_BATTERY_H
#define SLAVE_BATTERY_H

#include <stdint.h>
#include "FreeRTOS.h"

typedef struct {
    float voltage;          /* V, retained if the transfer fails */
    TickType_t timestamp;   /* Tick of the last valid sample */
    uint8_t valid;
    uint8_t low_battery;
} BatteryData;

void battery_create_task(void);
/* pdFAIL before the first publication. On pdPASS also check data->valid. */
BaseType_t battery_peek(BatteryData *data);

#endif
