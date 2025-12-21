#include "stm32f4xx.h"

void Delay_us(uint32_t xus)
{
    SysTick->LOAD = 84 * xus;
    SysTick->VAL = 0x00;                    // 不变（清空计数）
    SysTick->CTRL = 0x00000005;             // 不变（HCLK时钟+启动定时器）
    while(!(SysTick->CTRL & 0x00010000));   // 不变（等待计数完成）
    SysTick->CTRL &= ~0x00000001;           // 关键修改：优化关闭方式（F103/F401通用）
}

void Delay_ms(uint32_t xms)
{
    while(xms--)
    {
        Delay_us(1000);  // 不变（1ms=1000us）
    }
}

void Delay_s(uint32_t xs)
{
    while(xs--)
    {
        Delay_ms(1000);  // 不变（1s=1000ms）
    }
}
