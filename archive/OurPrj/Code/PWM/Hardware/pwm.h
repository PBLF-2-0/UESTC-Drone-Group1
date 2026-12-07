#ifndef __pwm_h
#define __pwm_h

#include "stm32f10x.h"

// 定时器与引脚定义（TIM2_CH1 -> PA0）
#define MOTOR_TIM TIM2
#define MOTOR_TIM_CLK RCC_APB1Periph_TIM2
#define MOTOR_GPIO_PORT GPIOA
#define MOTOR_GPIO_CLK RCC_APB2Periph_GPIOA
#define MOTOR_GPIO_PIN GPIO_Pin_0
#define MOTOR_TIM_CHANNEL TIM_Channel_1

// PWM参数：周期20ms（50Hz），脉冲宽度1000~2000μs
#define PWM_PERIOD_US 20000    // 周期20000μs（20ms）
#define MIN_PULSE_US 1000      // 最小脉冲（停止）
#define MAX_PULSE_US 2000      // 最大脉冲（满速）

void RCC_Configuration(void);
void GPIO_Configuration(void);
void TIM_PWM_Configuration(void);
void Motor_SetPulse(uint16_t pulse_us);

#endif
