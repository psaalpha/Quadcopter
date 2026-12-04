#include "mixer.h"

static float lower(float a, float b) { return a < b ? a : b; }
static float higher(float a, float b) { return a > b ? a : b; }

/* Only trim floating-point roundoff at the endpoints. */
static float percent(float value)
{
    return lower(100.0f, higher(0.0f, value));
}

MotorCommand mix_step(const RateOutput *in)
{
    float r = in->roll_correction;
    float p = in->pitch_correction;
    float y = in->yaw_correction;
    float fl =  p - r + y;
    float fr =  p + r - y;
    float rl = -p - r - y;
    float rr = -p + r + y;
    float lo = lower(lower(fl, fr), lower(rl, rr));
    float hi = higher(higher(fl, fr), higher(rl, rr));
    float base = in->base_duty_percent;
    float scale = 1.0f;
    MotorCommand out;

    /* Keep full corrections whenever a downward shift alone can fit them.
     * Otherwise shrink just enough to meet BOTH constraints:
     *   scaled span <= 100 and scaled minimum >= -requested base. */
    if (hi - lo > 100.0f)
        scale = 100.0f / (hi - lo);
    if (-lo > base)
        scale = lower(scale, base / -lo);

    /* Shift all four down only as far as needed to fit the highest. */
    base = lower(base, 100.0f - scale * hi);
    out.front_left  = percent(base + scale * fl);
    out.front_right = percent(base + scale * fr);
    out.rear_left   = percent(base + scale * rl);
    out.rear_right  = percent(base + scale * rr);
    return out;
}
