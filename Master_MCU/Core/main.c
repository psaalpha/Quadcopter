#include "stm32f10x.h"
#include "rtos_support.h"
#include "angle_control.h"
#include "health.h"

int main(void)
{
    /* Both startup files call SystemInit before main. */
    SystemCoreClockUpdate();
    configASSERT(SystemCoreClock == 72000000u);
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* Free-running DWT for ISR-to-copy measurements. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    *(volatile uint32_t *)0xE0001000u |= 1u;

    control_create_tasks(crsf_create_task());
    health_create_task();
    vTaskStartScheduler();
    rtos_fault_stop();
    return 0;
}
