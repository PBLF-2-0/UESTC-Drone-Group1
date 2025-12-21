#ifndef __MAIN_H
#define __MAIN_H

#include "stm32f4xx.h"

// 时钟配置
#define HSE_VALUE    ((uint32_t)8000000)

// 函数声明
void SystemClock_Config(void);
void Error_Handler(void);

#endif