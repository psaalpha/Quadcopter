#include "rtos_support.h"

void rtos_fault_stop(void)
{
    __disable_irq();
    for (;;) { }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    rtos_fault_stop();
}
