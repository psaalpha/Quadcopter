#include <assert.h>
#include "health.c"

int main(void)
{
    PendingWork rate = {0}, rc = {0};
    HealthInputs input = {0};
    HealthStatus result = evaluate(&input, 0, &rate, &rc);
    ErrorReport report = {0};
    uint32_t previous[ERROR_COUNT] = {0};
    assert(!result.imu_ok && !result.angle_ok && !result.imu_fresh && !result.rc_fresh);

    /* Tick zero is a valid completion time. No RC or IMU data is required to feed. */
    input.imu_started = input.angle_started = 1;
    result = evaluate(&input, 9, &rate, &rc);
    assert(result.imu_ok && result.angle_ok && !result.imu_fresh && !result.rc_fresh);
    assert(!evaluate(&input, 10, &rate, &rc).imu_ok);
    assert(evaluate(&input, 49, &rate, &rc).angle_ok);
    assert(!evaluate(&input, 50, &rate, &rc).angle_ok);

    input.imu_valid = input.rc_valid = 1;
    input.imu.last_valid_data_tick = UINT32_MAX - 4u;
    input.imu.last_progress_tick = 5;
    assert(evaluate(&input, 4, &rate, &rc).imu_fresh);
    result = evaluate(&input, 5, &rate, &rc);
    assert(result.imu_ok && !result.imu_fresh);
    assert(evaluate(&input, 99, &rate, &rc).rc_fresh);
    assert(!evaluate(&input, 100, &rate, &rc).rc_fresh);

    /* Event tasks may block indefinitely without outstanding work. */
    result = evaluate(&input, 1000, &rate, &rc);
    assert(!result.rate_stalled && !result.rc_stalled);
    input.rate_pending = input.rc_pending = 1;
    result = evaluate(&input, 1005, &rate, &rc);
    assert(!result.rate_stalled && !result.rc_stalled);
    assert(evaluate(&input, 1015, &rate, &rc).rate_stalled);
    input.rate_tick = 1020;
    assert(!evaluate(&input, 1020, &rate, &rc).rate_stalled);
    assert(evaluate(&input, 1105, &rate, &rc).rc_stalled);
    input.rc_pending = 0;
    assert(!evaluate(&input, 1110, &rate, &rc).rc_stalled);

    assert(sizeof(report) == 104u);
    previous[ERR_RC_CRC] = UINT32_MAX;
    report.total[ERR_RC_CRC] = 2;
    compute_deltas(&report, previous);
    assert(report.delta[ERR_RC_CRC] == 3);
    compute_deltas(&report, previous);
    assert(report.delta[ERR_RC_CRC] == 0 && report.total[ERR_RC_CRC] == 2);
    return 0;
}
