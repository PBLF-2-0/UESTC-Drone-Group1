//usart6.c
#include "usart6.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"
#include <stdio.h>
#include <stdarg.h> 

void USART6_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    
    // 1. 使能GPIOC和USART6时钟（USART6在APB2！）
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);
    
    // 2. 配置PC6(TX)和PC7(RX)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    
    // 3. 引脚复用（PC6/7 -> USART6）
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6);
    
    // 4. USART配置（与USART1完全相同）
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART6, &USART_InitStructure);
    
    USART_Cmd(USART6, ENABLE);
}

void USART6_SendChar(uint8_t ch)
{
    while (USART_GetFlagStatus(USART6, USART_FLAG_TXE) == RESET);
    USART_SendData(USART6, ch);
}

void USART6_SendString(char *str)
{
    while (*str)
    {
        USART6_SendChar(*str++);
    }
}

void USART6_SendNumber(int32_t num)
{
    char buffer[12];
    char *ptr = buffer + 11;
    *ptr = '\0';
    
    // 处理0的情况
    if (num == 0)
    {
        USART6_SendChar('0');
        return;
    }
    
    // 处理负数
    int is_negative = 0;
    if (num < 0)
    {
        is_negative = 1;
        num = -num;
    }
    
    // 从低位到高位转换
    while (num > 0)
    {
        *--ptr = (num % 10) + '0';
        num /= 10;
    }
    
    // 添加负号
    if (is_negative)
    {
        *--ptr = '-';
    }
    
    // 发送字符串
    USART6_SendString(ptr);
}
