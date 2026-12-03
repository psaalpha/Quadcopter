#include "angle_control.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.002f);
}

int main(void)
{
    RC_Command rc = {0};
    AttitudeSnapshot imu = {0};
    AngleState state = {0};
    AngleOutput out;
    rc.valid = 1;
    rc.roll_percent = 100;
    rc.pitch_percent = -100;
    rc.throttle_percent = 72;
    rc.yaw_dps_x10 = 900;
    imu.yaw_deg = 359.5f;
    out = angle_step(&state, &rc, &imu);
    assert(out.valid && out.base_duty_percent == 72);
    near(out.roll_rate_target_dps, 120.3f);
    near(out.pitch_rate_target_dps, -60.3f);
    near(out.yaw_rate_target_dps, 0.9f * 5.72f);
    near(state.heading_deg, 0.4f);

    imu.roll_deg = 60;
    imu.pitch_deg = -60;
    imu.yaw_deg = 1;
    rc.yaw_dps_x10 = 30;
    out = angle_step(&state, &rc, &imu);
    near(out.roll_rate_target_dps, -20 * 12.03f);
    near(out.pitch_rate_target_dps, 20 * 6.03f);
    near(out.yaw_rate_target_dps, -0.6f * 5.72f);
    rc.yaw_dps_x10 = -900;
    out = angle_step(&state, &rc, &imu);
    near(out.yaw_rate_target_dps, -1.5f * 5.72f);
    near(state.heading_deg, 359.5f);

    rc.yaw_dps_x10 = -30;
    out = angle_step(&state, &rc, &imu);
    near(state.heading_deg, 359.5f);
    near(out.yaw_rate_target_dps, -1.5f * 5.72f);
    return 0;
}
