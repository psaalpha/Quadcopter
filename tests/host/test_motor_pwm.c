#include "motor_pwm.h"
#include <assert.h>

int main(void)
{
    MotorCommand m = {48,32,0,100};
    MotorCompare c = motor_pwm_map(&m);
    assert(c.ch1 == 500 && c.ch2 == 660 && c.ch3 == 740 && c.ch4 == 1000);
    m.front_left = 40.125f;
    c = motor_pwm_map(&m);
    assert(c.ch3 == 700);
    return 0;
}
