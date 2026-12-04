#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H
#include "mixer.h"

typedef struct {
    uint16_t ch1, ch2, ch3, ch4;
} MotorCompare;

MotorCompare motor_pwm_map(const MotorCommand *motors);
void motor_pwm_init(void);
void motor_pwm_write(const MotorCommand *motors);
#endif
