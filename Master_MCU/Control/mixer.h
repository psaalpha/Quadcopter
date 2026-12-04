#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H
#include "rate_control.h"

/* Command percentages, not PWM duty cycles. */
typedef struct {
    float front_left, front_right, rear_left, rear_right;
} MotorCommand;

/* Input: base in [0,100], finite PID corrections in percentage points. */
MotorCommand mix_step(const RateOutput *in);
#endif
