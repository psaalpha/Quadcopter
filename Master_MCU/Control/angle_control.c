#include "angle_control.h"
#include "board_config.h"

/* freertos: Shared/Protocol/flight_parameters.c factory defaults. */
static float angle_kp[3] = {12.03f, 6.03f, 5.72f};

void angle_set_gain(uint8_t axis, float value)
{
    angle_kp[axis] = value;
}

static float limit_angle(float deg)
{
    return deg < -30.0f ? -30.0f : deg > 30.0f ? 30.0f : deg;
}

AngleOutput angle_step(AngleState *state, const RC_Command *rc,
                       const AttitudeSnapshot *imu)
{
    AngleOutput out = {0};
    float roll, pitch, yaw_error;
    roll = limit_angle(rc->roll_percent * 0.1f + BOARD_RC_ROLL_TRIM_DEG);
    pitch = limit_angle(rc->pitch_percent * 0.1f + BOARD_RC_PITCH_TRIM_DEG);
    if (!state->tracking) {
        state->heading_deg = imu->yaw_deg;
        state->tracking = 1;
    }
    /* 0.1 deg/s per unit, integrated over one 10 ms step. */
    if (rc->yaw_dps_x10 > 30 || rc->yaw_dps_x10 < -30) {
        state->heading_deg += rc->yaw_dps_x10 * 0.001f;
        if (state->heading_deg < 0.0f) state->heading_deg += 360.0f;
        if (state->heading_deg >= 360.0f) state->heading_deg -= 360.0f;
    }
    yaw_error = state->heading_deg - imu->yaw_deg;
    if (yaw_error > 180.0f) yaw_error -= 360.0f;
    if (yaw_error < -180.0f) yaw_error += 360.0f;

    out.roll_rate_target_dps = angle_kp[0] * (roll - limit_angle(imu->roll_deg));
    out.pitch_rate_target_dps = angle_kp[1] * (pitch - limit_angle(imu->pitch_deg));
    out.yaw_rate_target_dps = angle_kp[2] * yaw_error;
    out.base_duty_percent = rc->throttle_percent;
    out.valid = 1;
    return out;
}
