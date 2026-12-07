#include "stm32f10x.h"                  // Device header
#include "pwm.h"
#include "Delay.h"
#include "Key.h"

uint8_t KeyNum0;
uint8_t KeyNum1;

int main(void) {
		//初始化所有模块
		
    RCC_Configuration();
    GPIO_Configuration();   
    TIM_PWM_Configuration();
	
		Key_Init();

    // 等待2秒，让系统稳定
    Delay_ms(2000);
	
		Motor_SetPulse(2000);

    while (1) {
			KeyNum0 = Key_GetNum0();
			KeyNum1 = Key_GetNum1();
			if(KeyNum0 == 1){
				Motor_SetPulse(1000);
				Delay_ms(1000);
			}if(KeyNum1 == 1){
				Motor_SetPulse(2000);
				Delay_ms(1000);
			}
		}
}
