//delay.h
#ifndef DELAY_H
#define DELAY_H

#include <stdint.h>  // 固定宽度整数类型；不依赖特定编译器的设备头文件

// 函数声明
void Delay_Init(void);          // 延时函数初始化
void Delay_us(uint32_t us);     // 微秒级延时
void Delay_ms(uint32_t ms);     // 毫秒级延时

#endif /* DELAY_H */
