#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"
#include "stm32f4xx_i2c.h"
#include <stdio.h>
#include <string.h>

// Sensor address definitions
#define MPU6050_ADDR    0x68
#define HMC5883L_ADDR   0x1E
#define MS5611_ADDR     0x77

// MPU6050 register definitions
#define MPU6050_WHO_AM_I     0x75
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_SMPLRT_DIV   0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_INT_ENABLE   0x38
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_TEMP_OUT_H   0x41
#define MPU6050_GYRO_XOUT_H  0x43

// HMC5883L register definitions
#define HMC5883L_CONFIG_A    0x00
#define HMC5883L_CONFIG_B    0x01
#define HMC5883L_MODE        0x02
#define HMC5883L_DATA_X_MSB  0x03
#define HMC5883L_DATA_X_LSB  0x04
#define HMC5883L_DATA_Z_MSB  0x05
#define HMC5883L_DATA_Z_LSB  0x06
#define HMC5883L_DATA_Y_MSB  0x07
#define HMC5883L_DATA_Y_LSB  0x08

// Sensor data structures
typedef struct {
    int16_t accel_x, accel_y, accel_z;
    int16_t temp;
    int16_t gyro_x, gyro_y, gyro_z;
} MPU6050_Data;

typedef struct {
    int16_t mag_x, mag_y, mag_z;
} HMC5883L_Data;

// Global variables
MPU6050_Data mpu_data;
HMC5883L_Data hmc_data;
uint8_t mpu_whoami;
char uart_buf[100];

// Function declarations
void SystemClock_Config(void);
void GPIO_Init(void);
void USART2_Init(void);
void I2C3_Init(void);
void Delay_ms(uint32_t ms);
void USART2_SendString(char *str);

uint8_t I2C_WriteByte(uint8_t dev_addr, uint8_t reg_addr, uint8_t data);
uint8_t I2C_ReadBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint8_t len);

uint8_t GY86_Init(void);
uint8_t Check_MPU6050_Connection(void);
uint8_t Read_MPU6050_All(void);
uint8_t Read_HMC5883L_All(void);
void Process_Sensor_Data(void);
void Print_Sensor_Data(void);

int main(void)
{
    // Initialize system
    SystemClock_Config();
    GPIO_Init();
    USART2_Init();
    I2C3_Init();
    
    // Send startup message
    USART2_SendString("GY-86 Sensor System Starting...\r\n");
    USART2_SendString("STM32F401RET6 - I2C3(PC0-SCL, PC1-SDA)\r\n");
    
    // LED blink to indicate startup
    for(int i = 0; i < 3; i++) {
        GPIO_SetBits(GPIOA, GPIO_Pin_5);
        Delay_ms(200);
        GPIO_ResetBits(GPIOA, GPIO_Pin_5);
        Delay_ms(200);
    }
    
    // Initialize GY-86 sensors
    if(GY86_Init()) {
        USART2_SendString("GY-86 Initialization Complete\r\n");
    } else {
        USART2_SendString("GY-86 Initialization Failed\r\n");
        while(1);
    }
    
    // Check MPU6050 connection
    if(Check_MPU6050_Connection()) {
        USART2_SendString("MPU6050 Found!\r\n");
    } else {
        USART2_SendString("MPU6050 Not Found!\r\n");
    }
    
    // Main loop
    while(1) {
        // Read sensor data
        if(Read_MPU6050_All()) {
            Read_HMC5883L_All();
            
            // Process data
            Process_Sensor_Data();
            
            // Print data
            Print_Sensor_Data();
            
            // LED blink to indicate data reading
            GPIO_SetBits(GPIOA, GPIO_Pin_5);
            Delay_ms(10);
            GPIO_ResetBits(GPIOA, GPIO_Pin_5);
        } else {
            USART2_SendString("Sensor read error!\r\n");
        }
        
        Delay_ms(100); // 100ms delay
    }
}

// System Clock Configuration - 168MHz
void SystemClock_Config(void)
{
    // Enable HSE
    RCC->CR |= RCC_CR_HSEON;
    while(!(RCC->CR & RCC_CR_HSERDY));
    
    // Configure PLL: HSE(8MHz) * 336 / 2 / 2 = 168MHz
    RCC->PLLCFGR = (8 << 0)   | // PLLM = 8
                   (336 << 6) | // PLLN = 336
                   (0 << 16)  | // PLLP = 2 (00: /2)
                   (7 << 24)  | // PLLQ = 7 (/7 for 48MHz USB)
                   RCC_PLLCFGR_PLLSRC_HSE;
    
    // Enable PLL
    RCC->CR |= RCC_CR_PLLON;
    while(!(RCC->CR & RCC_CR_PLLRDY));
    
    // Configure flash latency
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS;
    
    // Set prescalers
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1  | // AHB  = 168MHz
                 RCC_CFGR_PPRE1_DIV4 | // APB1 = 42MHz
                 RCC_CFGR_PPRE2_DIV2;  // APB2 = 84MHz
    
    // Switch to PLL
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);
}

// GPIO Initialization
void GPIO_Init(void)
{
    // Enable GPIO clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
    
    // Configure PA5 (LED) as output
    GPIOA->MODER |= GPIO_MODER_MODER5_0; // Output mode
    
    // Configure PC0 (I2C3_SCL) and PC1 (I2C3_SDA) as AF4
    GPIOC->MODER |= GPIO_MODER_MODER0_1 | GPIO_MODER_MODER1_1; // Alternate function
    GPIOC->OTYPER |= GPIO_OTYPER_OT_0 | GPIO_OTYPER_OT_1; // Open-drain
    GPIOC->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR0 | GPIO_OSPEEDER_OSPEEDR1; // High speed
    GPIOC->AFR[0] |= (4 << (0 * 4)) | (4 << (1 * 4)); // AF4 for I2C3
    
    // Configure PA2 (USART2_TX) and PA3 (USART2_RX) as AF7
    GPIOA->MODER |= GPIO_MODER_MODER2_1 | GPIO_MODER_MODER3_1; // Alternate function
    GPIOA->AFR[0] |= (7 << (2 * 4)) | (7 << (3 * 4)); // AF7 for USART2
}

// USART2 Initialization - 115200 baud rate
void USART2_Init(void)
{
    // Enable USART2 clock
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    
    // Configure USART2
    USART2->BRR = (42000000 + 115200 / 2) / 115200; // APB1 = 42MHz
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

// I2C3 Initialization
void I2C3_Init(void)
{
    // Enable I2C3 clock
    RCC->APB1ENR |= RCC_APB1ENR_I2C3EN;
    
    // Reset I2C3
    RCC->APB1RSTR |= RCC_APB1RSTR_I2C3RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C3RST;
    
    // Configure I2C3
    I2C3->CR1 = 0; // Disable I2C
    
    // Standard mode (100kHz), APB1 = 42MHz
    I2C3->CR2 = 42; // 42MHz
    I2C3->CCR = 210; // 42MHz / (2 * 100kHz) = 210
    I2C3->TRISE = 43; // 1000ns max rise time
    
    // Enable I2C3
    I2C3->CR1 = I2C_CR1_PE;
}

// I2C Write Single Byte
uint8_t I2C_WriteByte(uint8_t dev_addr, uint8_t reg_addr, uint8_t data)
{
    // Wait until I2C is not busy
    while(I2C3->SR2 & I2C_SR2_BUSY);
    
    // Generate START condition
    I2C3->CR1 |= I2C_CR1_START;
    while(!(I2C3->SR1 & I2C_SR1_SB));
    
    // Send device address (write mode)
    I2C3->DR = dev_addr << 1;
    while(!(I2C3->SR1 & I2C_SR1_ADDR));
    (void)I2C3->SR2; // Clear ADDR flag
    
    // Send register address
    while(!(I2C3->SR1 & I2C_SR1_TXE));
    I2C3->DR = reg_addr;
    
    // Send data
    while(!(I2C3->SR1 & I2C_SR1_TXE));
    I2C3->DR = data;
    
    // Wait for transmission complete
    while(!(I2C3->SR1 & I2C_SR1_BTF));
    
    // Generate STOP condition
    I2C3->CR1 |= I2C_CR1_STOP;
    
    return 1;
}

// I2C Read Multiple Bytes
uint8_t I2C_ReadBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, uint8_t len)
{
    if(len == 0) return 0;
    
    // Wait until I2C is not busy
    while(I2C3->SR2 & I2C_SR2_BUSY);
    
    // Phase 1: Write register address
    I2C3->CR1 |= I2C_CR1_START;
    while(!(I2C3->SR1 & I2C_SR1_SB));
    
    I2C3->DR = dev_addr << 1; // Write mode
    while(!(I2C3->SR1 & I2C_SR1_ADDR));
    (void)I2C3->SR2; // Clear ADDR flag
    
    while(!(I2C3->SR1 & I2C_SR1_TXE));
    I2C3->DR = reg_addr;
    while(!(I2C3->SR1 & I2C_SR1_BTF));
    
    // Phase 2: Restart and read data
    I2C3->CR1 |= I2C_CR1_START;
    while(!(I2C3->SR1 & I2C_SR1_SB));
    
    I2C3->DR = (dev_addr << 1) | 0x01; // Read mode
    while(!(I2C3->SR1 & I2C_SR1_ADDR));
    (void)I2C3->SR2; // Clear ADDR flag
    
    // Enable ACK
    I2C3->CR1 |= I2C_CR1_ACK;
    
    // Read data
    for(uint8_t i = 0; i < len; i++) {
        if(i == len - 1) {
            // Last byte, disable ACK
            I2C3->CR1 &= ~I2C_CR1_ACK;
        }
        
        while(!(I2C3->SR1 & I2C_SR1_RXNE));
        data[i] = I2C3->DR;
    }
    
    // Generate STOP condition
    I2C3->CR1 |= I2C_CR1_STOP;
    
    // Re-enable ACK
    I2C3->CR1 |= I2C_CR1_ACK;
    
    return 1;
}

// GY-86 Initialization
uint8_t GY86_Init(void)
{
    USART2_SendString("Initializing MPU6050...\r\n");
    
    // Initialize MPU6050
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x80)) return 0; // Device reset
    Delay_ms(100);
    
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x00)) return 0; // Wake up
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_SMPLRT_DIV, 0x07)) return 0; // Sample rate
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_CONFIG, 0x00)) return 0;     // Config
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_GYRO_CONFIG, 0x00)) return 0; // ±250°/s
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_ACCEL_CONFIG, 0x00)) return 0; // ±2g
    if(!I2C_WriteByte(MPU6050_ADDR, MPU6050_INT_ENABLE, 0x00)) return 0; // Disable interrupts
    
    USART2_SendString("Initializing HMC5883L...\r\n");
    
    // Initialize HMC5883L
    if(!I2C_WriteByte(HMC5883L_ADDR, HMC5883L_CONFIG_A, 0x70)) return 0; // 8 samples, 15Hz
    if(!I2C_WriteByte(HMC5883L_ADDR, HMC5883L_CONFIG_B, 0xA0)) return 0; // Gain = 5
    if(!I2C_WriteByte(HMC5883L_ADDR, HMC5883L_MODE, 0x00)) return 0;     // Continuous mode
    
    return 1;
}

// Check MPU6050 Connection
uint8_t Check_MPU6050_Connection(void)
{
    uint8_t whoami;
    
    if(I2C_ReadBytes(MPU6050_ADDR, MPU6050_WHO_AM_I, &whoami, 1)) {
        mpu_whoami = whoami;
        
        // Print WHO_AM_I value
        sprintf(uart_buf, "WHO_AM_I: 0x%02X\r\n", whoami);
        USART2_SendString(uart_buf);
        
        return (whoami == 0x68);
    }
    
    return 0;
}

// Read All MPU6050 Data
uint8_t Read_MPU6050_All(void)
{
    uint8_t raw_data[14];
    
    if(I2C_ReadBytes(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, raw_data, 14)) {
        // Convert raw data
        mpu_data.accel_x = (int16_t)((raw_data[0] << 8) | raw_data[1]);
        mpu_data.accel_y = (int16_t)((raw_data[2] << 8) | raw_data[3]);
        mpu_data.accel_z = (int16_t)((raw_data[4] << 8) | raw_data[5]);
        mpu_data.temp = (int16_t)((raw_data[6] << 8) | raw_data[7]);
        mpu_data.gyro_x = (int16_t)((raw_data[8] << 8) | raw_data[9]);
        mpu_data.gyro_y = (int16_t)((raw_data[10] << 8) | raw_data[11]);
        mpu_data.gyro_z = (int16_t)((raw_data[12] << 8) | raw_data[13]);
        
        return 1;
    }
    
    return 0;
}

// Read All HMC5883L Data
uint8_t Read_HMC5883L_All(void)
{
    uint8_t raw_data[6];
    
    if(I2C_ReadBytes(HMC5883L_ADDR, HMC5883L_DATA_X_MSB, raw_data, 6)) {
        // Note: HMC5883L data order is X, Z, Y
        hmc_data.mag_x = (int16_t)((raw_data[0] << 8) | raw_data[1]);
        hmc_data.mag_z = (int16_t)((raw_data[2] << 8) | raw_data[3]);
        hmc_data.mag_y = (int16_t)((raw_data[4] << 8) | raw_data[5]);
        
        return 1;
    }
    
    return 0;
}

// Sensor Data Processing
void Process_Sensor_Data(void)
{
    // Add data filtering, calibration, etc. here
    // Example: Calculate accelerometer magnitude
    int32_t accel_magnitude = mpu_data.accel_x * mpu_data.accel_x +
                             mpu_data.accel_y * mpu_data.accel_y +
                             mpu_data.accel_z * mpu_data.accel_z;
    
    // Store processing results for other uses
}

// Print Sensor Data
void Print_Sensor_Data(void)
{
    // Print accelerometer data
    sprintf(uart_buf, "Accel: %6d, %6d, %6d\r\n", 
            mpu_data.accel_x, mpu_data.accel_y, mpu_data.accel_z);
    USART2_SendString(uart_buf);
    
    // Print gyroscope data
    sprintf(uart_buf, "Gyro:  %6d, %6d, %6d\r\n", 
            mpu_data.gyro_x, mpu_data.gyro_y, mpu_data.gyro_z);
    USART2_SendString(uart_buf);
    
    // Print magnetometer data
    sprintf(uart_buf, "Mag:   %6d, %6d, %6d\r\n", 
            hmc_data.mag_x, hmc_data.mag_y, hmc_data.mag_z);
    USART2_SendString(uart_buf);
    
    // Print separator
    USART2_SendString("----------\r\n");
}

// USART2 Send String
void USART2_SendString(char *str)
{
    while(*str) {
        while(!(USART2->SR & USART_SR_TXE)); // Wait for TX buffer empty
        USART2->DR = *str++;
    }
}

// Simple Delay Function
void Delay_ms(uint32_t ms)
{
    for(uint32_t i = 0; i < ms; i++) {
        for(uint32_t j = 0; j < 16800; j++); // ~1ms at 168MHz
    }
}