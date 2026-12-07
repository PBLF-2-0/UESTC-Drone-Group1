#include "pwm.h"

//系统时钟初始化
void RCC_Configuration(void) {
  RCC_HSEConfig(RCC_HSE_ON);  // 使能外部高速时钟HSE（8MHz）
  while (RCC_GetFlagStatus(RCC_FLAG_HSERDY) == RESET);  // 等待HSE稳定

  // 配置PLL：HSE*9=72MHz（8MHz*9=72MHz）
  RCC_PLLConfig(RCC_PLLSource_HSE_Div1, RCC_PLLMul_9);
  RCC_PLLCmd(ENABLE);
  while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET);  // 等待PLL稳定

  // 设置系统时钟源为PLL，AHB时钟=72MHz，APB1=36MHz，APB2=72MHz
  RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
  RCC_HCLKConfig(RCC_SYSCLK_Div1);    // AHB = SYSCLK = 72MHz
  RCC_PCLK1Config(RCC_HCLK_Div2);     // APB1 = AHB/2 = 36MHz（定时器时钟=APB1*2=72MHz）
  RCC_PCLK2Config(RCC_HCLK_Div1);     // APB2 = AHB = 72MHz

  // 使能外设时钟（定时器、GPIO）
  RCC_APB1PeriphClockCmd(MOTOR_TIM_CLK, ENABLE);
  RCC_APB2PeriphClockCmd(MOTOR_GPIO_CLK | RCC_APB2Periph_AFIO, ENABLE);
}

//GPIO初始化
void GPIO_Configuration(void) {
  GPIO_InitTypeDef GPIO_InitStructure;

  // 配置PA0为复用推挽输出（TIM2_CH1）
  GPIO_InitStructure.GPIO_Pin = MOTOR_GPIO_PIN;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;  // 复用推挽（定时器输出）
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_Init(MOTOR_GPIO_PORT, &GPIO_InitStructure);
}

void TIM_PWM_Configuration(void) {
  TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
  TIM_OCInitTypeDef TIM_OCInitStructure;

  // ① 配置定时器时基参数（生成20ms周期）
  // 定时器时钟 = 72MHz（APB1=36MHz，定时器2属于APB1，时钟=36*2=72MHz）
  // 周期计算公式：T(us) = (PSC+1) * (ARR+1) / (TIM_CLK(MHz)) * 1000
  // 目标：T=20000us → (PSC+1)*(ARR+1) = 72 * 20000 / 1000 = 1440
  // 修正：我们想要20000us，每个计数1us，所以ARR+1=20000，ARR=19999
  TIM_TimeBaseStructure.TIM_Period = 19999;  // ARR=19999（+1=20000）
  TIM_TimeBaseStructure.TIM_Prescaler = 71; // PSC=71（+1=72）→ 72MHz/72=1MHz（1us计数一次）
  TIM_TimeBaseStructure.TIM_ClockDivision = 0;
  TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
  TIM_TimeBaseInit(MOTOR_TIM, &TIM_TimeBaseStructure);

  // ② 配置PWM输出模式（模式1：计数器<CCR时输出高电平）
  TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
  TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
  TIM_OCInitStructure.TIM_Pulse = MIN_PULSE_US;  // 初始脉冲宽度（1000us）
  TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;  // 高电平有效

  // 配置对应通道（此处为CH1）
  if (MOTOR_TIM_CHANNEL == TIM_Channel_1) {
    TIM_OC1Init(MOTOR_TIM, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(MOTOR_TIM, TIM_OCPreload_Enable);  // 使能CCR1预装载
  }

  // ③ 使能定时器预装载和计数器
  TIM_ARRPreloadConfig(MOTOR_TIM, ENABLE);  // 使能ARR预装载
  TIM_Cmd(MOTOR_TIM, ENABLE);  // 启动定时器
}

// 设置脉冲宽度（us），范围：MIN_PULSE_US ~ MAX_PULSE_US
void Motor_SetPulse(uint16_t pulse_us) {
  if (pulse_us < MIN_PULSE_US) pulse_us = MIN_PULSE_US;
  if (pulse_us > MAX_PULSE_US) pulse_us = MAX_PULSE_US;

  // 根据通道设置CCR值（此处为CH1）
  if (MOTOR_TIM_CHANNEL == TIM_Channel_1) {
    TIM_SetCompare1(MOTOR_TIM, pulse_us);
  }
}
