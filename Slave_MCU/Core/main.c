#include "rtos_support.h"

int main(void)
{
    /* Both Keil and GCC startup code call SystemInit before main. */
    SystemCoreClockUpdate();
    configASSERT(SystemCoreClock == 72000000u);
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* The kernel supplies static storage for its idle task. */
    vTaskStartScheduler();
    rtos_fault_stop();
    return 0;
}
