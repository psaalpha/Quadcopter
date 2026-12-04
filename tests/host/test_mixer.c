#include "mixer.h"
#include <assert.h>
#include <math.h>

static void near(float a, float b) { assert(fabsf(a - b) < 0.0001f); }

static MotorCommand mix(float base, float r, float p, float y)
{
    RateOutput in = {0};
    in.base_duty_percent = base;
    in.roll_correction = r;
    in.pitch_correction = p;
    in.yaw_correction = y;
    return mix_step(&in);
}

static void check(MotorCommand m, float fl, float fr, float rl, float rr)
{
    near(m.front_left, fl);
    near(m.front_right, fr);
    near(m.rear_left, rl);
    near(m.rear_right, rr);
}

int main(void)
{
    check(mix(40,10,0,0), 30,50,30,50);
    check(mix(90,20,0,0), 60,100,60,100);
    check(mix(5,20,0,0), 0,10,0,10);
    check(mix(100,0,0,0), 100,100,100,100);
    check(mix(0,10,15,-5), 0,0,0,0);
    check(mix(50,10,5,2), 47,63,33,57);
    /* Both rails exceeded: span 200, scale 0.5, base lowered to 55. */
    check(mix(80,60,40,10), 50,100,0,70);
    /* Same span, lower bound requires even smaller scale (0.1). */
    check(mix(11,60,40,10), 10,20,0,14);

    for (int b = 0; b <= 100; b += 5)
    for (int r = -89; r <= 89; r += 13)
    for (int p = -89; p <= 89; p += 13)
    for (int y = -89; y <= 89; y += 13) {
        MotorCommand m = mix(b,r,p,y);
        float a = m.front_left, c = m.front_right, d = m.rear_left, e = m.rear_right;
        float mean = (a+c+d+e)*0.25f;
        float roll = (-a+c-d+e)*0.25f;
        float pitch = (a+c-d-e)*0.25f;
        float yaw = (a-c-d+e)*0.25f;
        /* Recover the common scale by projecting onto the requested axes. */
        float scale = (roll*r+pitch*p+yaw*y)/(r*r+p*p+y*y);
        assert(a>=0 && a<=100 && c>=0 && c<=100);
        assert(d>=0 && d<=100 && e>=0 && e<=100);
        assert(mean <= b+0.0001f && scale>=0 && scale<=1.00001f);
        near(roll, scale*r);
        near(pitch, scale*p);
        near(yaw, scale*y);
    }
    return 0;
}
