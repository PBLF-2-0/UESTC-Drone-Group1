#ifndef PWM_H
#define PWM_H

#include "stm32f4xx.h"

void PWM_Init(void);
void PWM_SetPulseWidth(uint16_t duty);  // duty: 0~1000

#endif
