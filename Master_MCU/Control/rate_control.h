#ifndef RATE_CONTROL_H
#define RATE_CONTROL_H
#include "angle_control.h"
#include "tuning.h"

typedef struct {
    float integral, previous_dps, filtered_d;
} RateAxis;

typedef struct {
    RateAxis roll, pitch, yaw;
    uint32_t last_sequence, missed_samples;
    uint8_t started, active;
} RateState;

typedef struct {
    float roll_correction, pitch_correction, yaw_correction;
    float base_duty_percent;
    uint32_t imu_sequence;
} RateOutput;

void rate_set_gain(RateState *state, const GainCommand *cmd, const AttitudeSnapshot *imu);

/* Zero-initialize state. Returns 0 for a duplicate sample, leaving out intact. */
int rate_step(RateState *state, const AngleOutput *target,
              const AttitudeSnapshot *imu, RateOutput *out);
#endif
