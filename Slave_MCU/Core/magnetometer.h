#ifndef SLAVE_MAGNETOMETER_H
#define SLAVE_MAGNETOMETER_H

#include "FreeRTOS.h"

typedef struct {
    int16_t mag_x, mag_y, mag_z;  /* Calibrated counts in sensor axes */
    float heading_deg;           /* Level heading for display, [0, 360) */
} MagnetometerData;

void magnetometer_create_task(void);
/* Nonblocking. During calibration the last published sample stays in the queue. */
BaseType_t magnetometer_peek(MagnetometerData *data);

#endif
