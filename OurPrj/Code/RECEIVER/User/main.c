#include "stm32f4xx.h"                  // Device header
#include "ppm.h"
#include "pwm.h"
#include "delay.h"
#include "key.h"

int main(void)
{
    // 系统初始化
    RCC_Configuration();
    PWM_GPIO_Configuration();
		PPM_GPIO_Configuration();
    
    // 外设初始化
    TIM3_PWM_Configuration();  // 电机PWM输出
    TIM2_PPM_Configuration();  // PPM输入捕获
    
    // 电机安全启动 - 发送最低油门
    Motor_SetPulse(1000);  // 1ms脉冲 - 最低油门/停止
    Delay_ms(3000);        // 延迟确保电调识别
    
    while(1)
    {
        if(PPM_IsFrameReady())  // 检查是否有新数据
        {
            // 使用函数安全获取通道值
            uint16_t throttle_value = PPM_GetChannel(7);  // 通道8
            
            // 安全范围限制
            if(throttle_value < 1000) throttle_value = 1000;
            if(throttle_value > 2000) throttle_value = 2000;
            
            // 设置电机PWM
            Motor_SetPulse(throttle_value);
        }
        
        Delay_ms(100);
    }
}
