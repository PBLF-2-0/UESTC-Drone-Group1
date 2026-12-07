#include "i2c2.h"

// I2C3 引脚定义
#define I2C_PORT                GPIOC
#define I2C_SCL_PIN             GPIO_Pin_0
#define I2C_SDA_PIN             GPIO_Pin_1
#define I2C_CLK                 RCC_AHB1Periph_GPIOC

// I2C延时函数
static void I2C_Delay(void){
	Delay_us(5);
}

// PC0为SDA输入模式
static void SDA_IN(void){
	GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_PORT, &GPIO_InitStructure);
}

// PC1为SDA输出模式
static void SDA_OUT(void){
	GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(I2C_PORT, &GPIO_InitStructure);
}

//产生I2C起始信息
static void I2C_Start(void);

//产生I2C停止信息
static void I2C_Stop(void);

//等待I2C应答
static uint8_t I2C_Wait_Ack(void);

//产生应答
static void I2C_Ack(void);

//不产生应答应答
static void I2C_NAck(void);
static void I2C_Send_Byte(uint8_t data);
static uint8_t I2C_Read_Byte(uint8_t ack);

void I2C3_Init(void);
void I2C_WriteByte(uint8_t dev_addr, uint8_t reg_addr, uint8_t data);
void I2C_ReadBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buffer, uint8_t count);

