#include "stm32f10x.h"
#include "Delay.h"
#include "app_scheduler.h"
#include "bluetooth_serial.h"
#include "flight_controller.h"
#include "master_runtime.h"
#include "watchdog.h"

void system_clock_configure(void)
{
	uint8_t retry = 0;

	/* 复位时钟配置 */
	RCC_DeInit();
	SystemCoreClockUpdate();

	/* 启动外部高速晶振 HSE */
	RCC_HSEConfig(RCC_HSE_ON);

	/* 等待 HSE 稳定，超时后重新拉起，降低长按复位后的起振风险 */
	while (RCC_WaitForHSEStartUp() != SUCCESS)
	{
		retry++;
		if(retry > 10)
		{
			RCC_HSEConfig(RCC_HSE_OFF);
			Delay_ms(10);
			RCC_HSEConfig(RCC_HSE_ON);
			retry = 0;
		}
	}

	/* 72MHz 下必须配置 Flash 预取和等待周期 */
	FLASH_PrefetchBufferCmd(FLASH_PrefetchBuffer_Enable);
	FLASH_SetLatency(FLASH_Latency_2);

	/* 总线分频：AHB=72MHz，APB1=36MHz，APB2=72MHz */
	RCC_HCLKConfig(RCC_SYSCLK_Div1);
	RCC_PCLK1Config(RCC_HCLK_Div2);
	RCC_PCLK2Config(RCC_HCLK_Div1);

	/* PLL = 8MHz * 9 = 72MHz */
	RCC_PLLConfig(RCC_PLLSource_HSE_Div1, RCC_PLLMul_9);
	RCC_PLLCmd(ENABLE);

	/* 等待 PLL 锁定 */
	while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET);

	/* 切换系统时钟到 PLL */
	RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
	while (RCC_GetSYSCLKSource() != 0x08);
}

int main(void)
{
    Delay_us(500);
    system_clock_configure();
    SystemCoreClockUpdate();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    app_scheduler_init();
    flight_controller_init();
    bluetooth_serial_init();
    watchdog_init();
    flight_controller_set_reset_flags(RCC->CSR & 0xfc000000u);
    RCC_ClearFlag();

    master_runtime_start();
    return 0;
}
