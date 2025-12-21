#include "pwm.h"
#include "stm32f4xx.h"

void PWM_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct;
    TIM_TimeBaseInitTypeDef TIM_InitStruct;
    TIM_OCInitTypeDef OC_InitStruct;

    // 1. 使能时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);  // 修正为APB1

    // 2. 配置 PA8 为 TIM1_CH1
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStruct.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStruct.GPIO_PuPd = GPIO_PuPd_NOPULL;  // 电调建议无上下拉
    GPIO_Init(GPIOA, &GPIO_InitStruct);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_TIM1);

    // 3. 配置 TIM1 - 修正为50Hz PWM
    TIM_InitStruct.TIM_Period = 20000 - 1;        // 50Hz: 84MHz/4200 = 20kHz? 修正为50Hz
    TIM_InitStruct.TIM_Prescaler = 84 - 1;        // 84MHz/84 = 1MHz
    TIM_InitStruct.TIM_ClockDivision = 0;
    TIM_InitStruct.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_InitStruct);

    // 4. 配置 PWM 模式
    OC_InitStruct.TIM_OCMode = TIM_OCMode_PWM1;
    OC_InitStruct.TIM_OutputState = TIM_OutputState_Enable;
    OC_InitStruct.TIM_OutputNState = TIM_OutputNState_Disable;
    OC_InitStruct.TIM_Pulse = 1000;                // 初始1ms (中位)
    OC_InitStruct.TIM_OCPolarity = TIM_OCPolarity_High;
    OC_InitStruct.TIM_OCNPolarity = TIM_OCNPolarity_High;
    OC_InitStruct.TIM_OCIdleState = TIM_OCIdleState_Set;
    OC_InitStruct.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &OC_InitStruct);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM1, ENABLE);

    // 5. 启动定时器
    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

void PWM_SetPulseWidth(uint16_t pulseWidth) {
    // pulseWidth: 1000-2000 对应 1ms-2ms
    if(pulseWidth < 1000) pulseWidth = 1000;
    if(pulseWidth > 2000) pulseWidth = 2000;
    
    TIM1->CCR1 = pulseWidth;
}
