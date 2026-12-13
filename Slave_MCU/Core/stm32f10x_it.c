#include "stm32f10x_it.h"
#include "rtos_support.h"

/* The FreeRTOS Cortex-M3 port owns SVC, PendSV and SysTick. */
void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    rtos_fault_stop();
}

void MemManage_Handler(void)
{
    rtos_fault_stop();
}

void BusFault_Handler(void)
{
    rtos_fault_stop();
}

void UsageFault_Handler(void)
{
    rtos_fault_stop();
}

void DebugMon_Handler(void)
{
}
