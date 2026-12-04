#include "rate_control.h"
#include <assert.h>
#include <math.h>

static void near(float a, float b) { assert(fabsf(a-b) < 0.0001f); }

int main(void)
{
    RateState s = {0};
    RateOutput o;
    AngleOutput t = {0};
    AttitudeSnapshot m = {0};
    int k;
    t.base_duty_percent = 40;
    t.roll_rate_target_dps = t.pitch_rate_target_dps = t.yaw_rate_target_dps = 10;
    m.sequence = UINT32_MAX;
    assert(rate_step(&s, &t, &m, &o));
    near(o.roll_correction, -8.0021f);
    near(o.pitch_correction, -1.792116f);
    near(o.yaw_correction, 28.700502f);
    near(o.base_duty_percent, 40);
    assert(!rate_step(&s, &t, &m, &o));
    near(s.roll.integral, -0.0021f);

    ++m.sequence;
    m.roll_rate_dps = m.pitch_rate_dps = m.yaw_rate_dps = 1;
    assert(rate_step(&s, &t, &m, &o));
    assert(s.missed_samples == 0 && o.imu_sequence == 0);
    near(s.roll.filtered_d, -0.27f);
    near(s.pitch.filtered_d, -0.2757f);
    near(s.yaw.filtered_d, -0.51666f);
    ++m.sequence;
    t.roll_rate_target_dps = 0;
    assert(rate_step(&s, &t, &m, &o));
    near(s.roll.integral, 0);
    near(s.roll.filtered_d, -0.27f * 0.7f);

    m.sequence += 3;
    m.roll_rate_dps = 20;
    assert(rate_step(&s, &t, &m, &o));
    assert(s.missed_samples == 2);
    near(s.roll.filtered_d, 0);
    for (k = 0; k < 10000; ++k) {
        ++m.sequence;
        assert(rate_step(&s, &t, &m, &o));
    }
    near(s.roll.integral, 5);
    near(s.pitch.integral, -5);
    near(s.yaw.integral, 3);

    t.base_duty_percent = 1;
    ++m.sequence;
    assert(rate_step(&s, &t, &m, &o));
    near(s.roll.integral, 0);
    near(s.pitch.integral, 0);
    near(s.yaw.integral, 0);
    near(o.roll_correction, 0);
    near(o.pitch_correction, 0);
    near(o.yaw_correction, 0);
    near(o.base_duty_percent, 1);
    t.base_duty_percent = 2;
    m.roll_rate_dps = -10;
    ++m.sequence;
    assert(rate_step(&s, &t, &m, &o));
    near(o.roll_correction, -8.0021f);
    return 0;
}
