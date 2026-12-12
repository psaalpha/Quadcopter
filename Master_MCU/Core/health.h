#ifndef MASTER_HEALTH_H
#define MASTER_HEALTH_H

#include <stdint.h>

/* One tick is 1 ms. Keep the timestamps independent even on read errors. */
typedef struct {
    uint32_t last_progress_tick;
    uint32_t last_valid_data_tick;
} TaskHealth;

typedef struct {
    TaskHealth imu, rc;
    uint32_t angle_tick, rate_tick;
    uint8_t imu_started, angle_started, imu_valid, rc_valid;
    uint8_t rate_pending, rc_pending;
} HealthInputs;

typedef struct {
    uint8_t imu_ok, angle_ok, rate_stalled, rc_stalled;
    uint8_t imu_fresh, rc_fresh;
} HealthStatus;

typedef enum {
    ERR_IMU_READ, ERR_IMU_COALESCED, ERR_ANGLE_COALESCED, ERR_RATE_MISSED,
    ERR_RC_CRC, ERR_RC_HW, ERR_RC_AMBIGUOUS, ERR_RC_OVERRUN, ERR_RC_UNCERTAIN,
    ERR_BT_RX, ERR_BT_DROP, ERR_BT_TX, ERR_BT_UNEXPECTED, ERROR_COUNT
} ErrorIndex;

typedef struct {
    uint32_t total[ERROR_COUNT];
    uint32_t delta[ERROR_COUNT];
} ErrorReport;

/* HealthTask holds a short critical section while copying these fields. */
void control_read_health(HealthInputs *sample);
void crsf_read_health(HealthInputs *sample);
void control_read_errors(ErrorReport *report);
void crsf_read_errors(ErrorReport *report);
void bluetooth_read_errors(ErrorReport *report);
void bluetooth_submit_log(const ErrorReport *report);
void health_create_task(void);

#endif
