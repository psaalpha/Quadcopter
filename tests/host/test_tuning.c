#include "rate_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static GainParser parser;
static GainCommand cmd;
static int feed(const char *text)
{
    int result = 0;
    while (*text) result = gain_feed(&parser, (uint8_t)*text++, &cmd);
    return result;
}

int main(void)
{
    AngleState angle = {0};
    RateState rate = {0};
    AttitudeSnapshot imu = {0};
    RC_Command rc = {0};
    AngleOutput target;
    RateOutput out;
    const char *suffix[] = {"AKp","Kp","Ki","Kd"};
    char frame[40];
    for (unsigned a = 0; a < 3; ++a)
        for (unsigned k = 0; k < 4; ++k) {
            snprintf(frame,sizeof(frame),"[set,%c%s,0.01]","RPY"[a],suffix[k]);
            assert(feed(frame) == 1 && cmd.axis == a && cmd.kind == (GainKind)k);
        }
    assert(feed("[get,RKp]") == -1);
    assert(feed("[set,PKi,1.1]") == -1);
    assert(feed("[set,RKd,0.18]") == -1);
    assert(feed("[set,RKp,nan]") == -1);
    assert(feed("[set,RKp,1,2]") == -1);
    assert(feed("[set,RKp,-1]") == -1);
    assert(feed("[set,XYZ,1]") == -1);
    assert(feed("[") == 0);
    for (int i = 0; i < 99; ++i) assert(feed("x") == 0);
    assert(feed("x") == -1);
    assert(feed("[broken[slider,PA") == 0);
    assert(feed("Kp,7]") == 1);
    angle_set_gain(cmd.axis, cmd.value);
    rc.pitch_percent = 20;
    rc.throttle_percent = 40;
    target = angle_step(&angle, &rc, &imu);
    assert(target.pitch_rate_target_dps == 14);
    assert(rate_step(&rate,&target,&imu,&out));
    assert(feed("[set,PKi,0]") == 1);
    rate_set_gain(&rate,&cmd,&imu);
    assert(rate.pitch.integral == 0);
    assert(feed("[set,RKd,2e-3]") == 1);
    imu.roll_rate_dps = 10;
    rate_set_gain(&rate,&cmd,&imu);
    ++imu.sequence;
    assert(rate_step(&rate,&target,&imu,&out));
    assert(rate.roll.filtered_d == 0);
    ++imu.sequence;
    imu.roll_rate_dps = 11;
    assert(rate_step(&rate,&target,&imu,&out));
    assert(fabsf(rate.roll.filtered_d + 0.3f) < 0.00001f);
    return 0;
}
