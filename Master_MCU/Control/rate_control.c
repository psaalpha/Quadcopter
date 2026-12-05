#include "rate_control.h"

#define DT_S 0.002f
#define D_ALPHA 0.3f

typedef struct {
    float kp, ki, kd, i_limit;
} Gains;

/* freertos factory defaults after apply_parameters() scales roll/pitch Kd. */
static Gains roll_gains  = {0.8f,   0.105f,  0.0018f,    5.0f};
static Gains pitch_gains = {0.179f, 0.1058f, 0.001838f,  5.0f};
static Gains yaw_gains   = {2.87f,  0.0251f, 0.0034444f, 3.0f};

void rate_set_gain(RateState *state, const GainCommand *cmd, const AttitudeSnapshot *imu)
{
    Gains *g;
    RateAxis *axis;
    float measured;
    if (cmd->axis == 0) {
        g = &roll_gains; axis = &state->roll; measured = imu->roll_rate_dps;
    } else if (cmd->axis == 1) {
        g = &pitch_gains; axis = &state->pitch; measured = imu->pitch_rate_dps;
    } else {
        g = &yaw_gains; axis = &state->yaw; measured = imu->yaw_rate_dps;
    }
    if (cmd->kind == RATE_P) g->kp = cmd->value;
    if (cmd->kind == RATE_I) {
        g->ki = cmd->value;
        if (cmd->value == 0) axis->integral = 0;
    }
    if (cmd->kind == RATE_D) {
        g->kd = cmd->value;
        axis->previous_dps = measured;
        axis->filtered_d = 0;
    }
}

static float axis_step(RateAxis *axis, const Gains *g, float measured,
                       float error, int continuous)
{
    float i = axis->integral + g->ki * error * DT_S;
    if ((error > 0 && i < 0) || (error < 0 && i > 0)) i = 0;
    if (i > g->i_limit) i = g->i_limit;
    if (i < -g->i_limit) i = -g->i_limit;
    axis->integral = i;

    /* Match legacy measurement derivative, including its sign on all axes. */
    if (continuous) {
        float d = g->kd * (axis->previous_dps - measured) / DT_S;
        axis->filtered_d = D_ALPHA * d + (1.0f - D_ALPHA) * axis->filtered_d;
    } else {
        axis->filtered_d = 0;
    }
    axis->previous_dps = measured;
    return g->kp * error + i + axis->filtered_d;
}

int rate_step(RateState *state, const AngleOutput *target,
              const AttitudeSnapshot *imu, RateOutput *out)
{
    uint32_t delta = state->started ? imu->sequence - state->last_sequence : 1u;
    int continuous = state->active && delta == 1u;
    if (!delta) return 0;
    state->started = 1;
    state->last_sequence = imu->sequence;
    state->missed_samples += delta - 1u;
    out->imu_sequence = imu->sequence;
    out->base_duty_percent = target->base_duty_percent;

    if (target->base_duty_percent <= 1.0f) {
        const RateAxis zero = {0};
        state->roll = state->pitch = state->yaw = zero;
        state->active = 0;
        out->roll_correction = out->pitch_correction = out->yaw_correction = 0;
        return 1;
    }
    /* Preserve legacy P/I signs for comparison with the future mixer. */
    out->roll_correction = axis_step(&state->roll, &roll_gains, imu->roll_rate_dps,
        imu->roll_rate_dps - target->roll_rate_target_dps, continuous);
    out->pitch_correction = axis_step(&state->pitch, &pitch_gains, imu->pitch_rate_dps,
        imu->pitch_rate_dps - target->pitch_rate_target_dps, continuous);
    out->yaw_correction = axis_step(&state->yaw, &yaw_gains, imu->yaw_rate_dps,
        target->yaw_rate_target_dps - imu->yaw_rate_dps, continuous);
    state->active = 1;
    return 1;
}
