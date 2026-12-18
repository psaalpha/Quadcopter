#include "rtos_support.h"
#include "battery.h"
#include "barometer.h"
#include "magnetometer.h"

int main(void)
{
    /* Both Keil and GCC startup code call SystemInit before main. */
    SystemCoreClockUpdate();
    configASSERT(SystemCoreClock == 72000000u);
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    battery_create_task();
    barometer_create_task();
    magnetometer_create_task();

    /* The kernel supplies static storage for its idle task. */
    vTaskStartScheduler();
    rtos_fault_stop();
    return 0;
}
