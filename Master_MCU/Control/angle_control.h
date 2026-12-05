#ifndef ANGLE_CONTROL_H
#define ANGLE_CONTROL_H
#include "crsf.h"

typedef struct {
    float roll_deg, pitch_deg, yaw_deg;
    float roll_rate_dps, pitch_rate_dps, yaw_rate_dps;
    uint32_t sample_ms, sequence;
} AttitudeSnapshot;

typedef struct {
    float roll_rate_target_dps, pitch_rate_target_dps, yaw_rate_target_dps;
    float base_duty_percent;
    uint8_t valid; /* computed at least once, not a freshness or safety flag */
} AngleOutput;

typedef struct {
    float heading_deg;
    uint8_t tracking;
} AngleState;

void angle_set_gain(uint8_t axis, float value);
AngleOutput angle_step(AngleState *state, const RC_Command *rc,
                       const AttitudeSnapshot *imu);
#ifdef QUADCOPTER_FREERTOS
void control_create_tasks(QueueHandle_t commands);
#endif
#endif
