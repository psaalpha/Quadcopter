#include "health.h"

#define CHECK_MS          5u
#define LOG_MS         1000u
#define HEARTBEAT_PERIODS 5u
#define IMU_TIMEOUT_MS   (2u * HEARTBEAT_PERIODS)
#define ANGLE_TIMEOUT_MS (10u * HEARTBEAT_PERIODS)
#define IMU_DATA_MS      10u
#define RC_DATA_MS      100u
#define RATE_PENDING_MS  10u
#define RC_PENDING_MS   100u

/* An idle event consumer has no deadline. Start timing when work is
 * first observed, and restart the interval whenever the consumer advances. */
typedef struct {
    uint32_t since, last_progress;
    uint8_t waiting;
} PendingWork;

static uint8_t stalled(PendingWork *work, uint8_t pending, uint32_t progress,
                       uint32_t now, uint32_t timeout)
{
    if (!work->waiting || work->last_progress != progress)
        work->since = now;
    work->last_progress = progress;
    work->waiting = pending;
    return pending && now - work->since >= timeout;
}

static HealthStatus evaluate(const HealthInputs *input, uint32_t now,
                             PendingWork *rate, PendingWork *rc)
{
    HealthStatus status;
    status.imu_ok = input->imu_started &&
        now - input->imu.last_progress_tick < IMU_TIMEOUT_MS;
    status.angle_ok = input->angle_started && now - input->angle_tick < ANGLE_TIMEOUT_MS;
    status.imu_fresh = input->imu_valid &&
        now - input->imu.last_valid_data_tick < IMU_DATA_MS;
    status.rc_fresh = input->rc_valid &&
        now - input->rc.last_valid_data_tick < RC_DATA_MS;
    status.rate_stalled = stalled(rate, input->rate_pending, input->rate_tick,
                                  now, RATE_PENDING_MS);
    status.rc_stalled = stalled(rc, input->rc_pending, input->rc.last_progress_tick,
                                now, RC_PENDING_MS);
    return status;
}

static void compute_deltas(ErrorReport *report, uint32_t *previous)
{
    unsigned i;
    for (i = 0; i < ERROR_COUNT; ++i) {
        report->delta[i] = report->total[i] - previous[i];
        previous[i] = report->total[i];
    }
}

#ifdef QUADCOPTER_FREERTOS
#include "rtos_support.h"
#include "stm32f10x_iwdg.h"

static StaticTask_t health_cb;
static StackType_t health_stack[256];
static volatile HealthStatus health_status; /* Keil Watch */

static void start_watchdog(void)
{
    /* Enabling starts the LSI. 625 counts at 40 kHz / 32 give 500 ms. */
    IWDG_Enable();
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(624u);
    while (IWDG_GetFlagStatus(IWDG_FLAG_PVU) || IWDG_GetFlagStatus(IWDG_FLAG_RVU)) {
        /* Hardware watchdog is already counting during synchronisation. */
    }
    IWDG_ReloadCounter();
}

static void submit_errors(void)
{
    static uint32_t previous[ERROR_COUNT];
    ErrorReport report;
    taskENTER_CRITICAL();
    control_read_errors(&report);
    crsf_read_errors(&report);
    bluetooth_read_errors(&report);
    taskEXIT_CRITICAL();
    compute_deltas(&report, previous);
    bluetooth_submit_log(&report);
}

static void HealthTask(void *argument)
{
    PendingWork rate = {0}, rc = {0};
    HealthInputs input;
    HealthStatus status;
    TickType_t wake, now;
    unsigned checks = 0;
    (void)argument;
    start_watchdog();
    wake = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(CHECK_MS));
        taskENTER_CRITICAL();
        control_read_health(&input);
        crsf_read_health(&input);
        now = xTaskGetTickCount();
        taskEXIT_CRITICAL();

        status = evaluate(&input, now, &rate, &rc);
        health_status = status;
        if (status.imu_ok && status.angle_ok)
            IWDG_ReloadCounter();

        if (++checks == LOG_MS / CHECK_MS) {
            checks = 0;
            submit_errors();
        }
    }
}

void health_create_task(void)
{
    TaskHandle_t task = xTaskCreateStatic(HealthTask, "Health", 256, NULL, 1,
                                          health_stack, &health_cb);
    configASSERT(task != NULL);
}
#endif
