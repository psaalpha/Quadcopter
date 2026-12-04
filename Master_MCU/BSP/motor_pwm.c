#include "motor_pwm.h"
#include "board_config.h"

#define ESC_MIN_CCR 500u

/* Legacy truncation. One TIM4 count is 2 us. */
static uint16_t compare(float percent)
{
    return (uint16_t)(ESC_MIN_CCR + percent * 5.0f);
}

MotorCompare motor_pwm_map(const MotorCommand *motors)
{
    MotorCompare c;
    c.ch1 = compare(motors->rear_left);
    c.ch2 = compare(motors->front_right);
    c.ch3 = compare(motors->front_left);
    c.ch4 = compare(motors->rear_right);
    return c;
}

#ifdef QUADCOPTER_FREERTOS
void motor_pwm_init(void)
{
    TIM_TimeBaseInitTypeDef base;
    TIM_OCInitTypeDef oc;
    GPIO_InitTypeDef pins;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    TIM_DeInit(TIM4);
    TIM_TimeBaseStructInit(&base);
    base.TIM_Prescaler = 143;
    base.TIM_Period = 9999; /* 72 MHz / 144 / 10000 = 50 Hz */
    TIM_TimeBaseInit(TIM4, &base);
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = ESC_MIN_CCR;
    TIM_OC1Init(TIM4, &oc);
    TIM_OC2Init(TIM4, &oc);
    TIM_OC3Init(TIM4, &oc);
    TIM_OC4Init(TIM4, &oc);
    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM4, TIM_OCPreload_Enable);

    /* Start in the low part of the period before connecting the pins. */
    TIM_SetCounter(TIM4, base.TIM_Period);
    pins.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
    pins.GPIO_Speed = GPIO_Speed_50MHz;
    pins.GPIO_Mode = BOARD_PWM_BENCH_OUTPUT ? GPIO_Mode_AF_PP : GPIO_Mode_Out_PP;
    GPIO_ResetBits(GPIOB, pins.GPIO_Pin);
    GPIO_Init(GPIOB, &pins);
    TIM_Cmd(TIM4, ENABLE);
}

void motor_pwm_write(const MotorCommand *motors)
{
    MotorCompare c = motor_pwm_map(motors);
    /* Single writer. Keep the counter running, inhibit preload transfer
     * across these four stores. A coincident rollover retains the old set. */
    TIM_UpdateDisableConfig(TIM4, ENABLE);
    TIM_SetCompare1(TIM4, c.ch1);
    TIM_SetCompare2(TIM4, c.ch2);
    TIM_SetCompare3(TIM4, c.ch3);
    TIM_SetCompare4(TIM4, c.ch4);
    TIM_UpdateDisableConfig(TIM4, DISABLE);
}
#endif
