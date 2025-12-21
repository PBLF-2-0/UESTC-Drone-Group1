//main.c
#include "stm32f4xx.h"
#include "usart6.h"
#include "delay.h"
#include "GY86.h"
#include "I2C.h"

//GY86_Data sensor_data;

//int main(void)
//{
//    SystemInit();
//    Delay_Init();  // 确保延时初始化
//    
//    // 第1步：先初始化USART6，确认通信正常
//    USART6_Init(9600);
//    USART6_SendString("=== System Start ===\r\n");
//    USART6_SendString("USART6 OK!\r\n");
//    
//    Delay_ms(100);
//    
//    // 第2步：初始化I2C
//    GY86_I2C_Init();
//    USART6_SendString("I2C Initialized\r\n");
//    
//    Delay_ms(100);
//    
//    // 第3步：逐步初始化GY-86，并检查每一步
//    USART6_SendString("Initializing GY-86...\r\n");
//    
//    // 3.1 初始化MPU6050
//    USART6_SendString("  MPU6050: ");
//    if(MPU6050_Init() == 0)
//    {
//        USART6_SendString("OK\r\n");
//    }
//    else
//    {
//        USART6_SendString("FAILED!\r\n");
//        while(1)
//        {
//            USART6_SendString("MPU6050 Error!\r\n");
//            Delay_ms(1000);
//        }
//    }
//    
//    Delay_ms(10);
//    
//    // 3.2 启用Bypass模式
//    USART6_SendString("  Bypass Mode: ");
//    if(MPU6050_EnableBypass() == 0)
//    {
//        USART6_SendString("OK\r\n");
//    }
//    else
//    {
//        USART6_SendString("FAILED!\r\n");
//    }
//    
//    Delay_ms(10);
//    
//    // 3.3 初始化HMC5883L
//    USART6_SendString("  HMC5883L: ");
//    if(HMC5883L_Init() == 0)
//    {
//        USART6_SendString("OK\r\n");
//    }
//    else
//    {
//        USART6_SendString("FAILED!\r\n");
//    }
//    
//    Delay_ms(10);
//    
//    // 3.4 初始化MS5611
//    USART6_SendString("  MS5611: ");
//    if(MS5611_Init() == 0)
//    {
//        USART6_SendString("OK\r\n");
//    }
//    else
//    {
//        USART6_SendString("FAILED!\r\n");
//    }
//    
//    USART6_SendString("GY-86 Initialization Complete!\r\n");
//    USART6_SendString("==============================\r\n");
//    
//    // 测试读取传感器数据
//    int16_t test_accel[3], test_gyro[3], test_mag[3];
//    int32_t temp, press;
//    
//    // 测试读取MPU6050
//    USART6_SendString("Testing MPU6050...\r\n");
//    if(MPU6050_ReadAccelGyro(test_accel, test_gyro) == 0)
//    {
//        USART6_SendString("  Accel: ");
//        USART6_SendNumber(test_accel[0]);
//        USART6_SendString(" ");
//        USART6_SendNumber(test_accel[1]);
//        USART6_SendString(" ");
//        USART6_SendNumber(test_accel[2]);
//        USART6_SendString("\r\n");
//        
//        USART6_SendString("  Gyro: ");
//        USART6_SendNumber(test_gyro[0]);
//        USART6_SendString(" ");
//        USART6_SendNumber(test_gyro[1]);
//        USART6_SendString(" ");
//        USART6_SendNumber(test_gyro[2]);
//        USART6_SendString("\r\n");
//    }
//    else
//    {
//        USART6_SendString("  MPU6050 Read Failed!\r\n");
//    }
//    
//    Delay_ms(100);
//    
//    // 测试读取HMC5883L
//    USART6_SendString("Testing HMC5883L...\r\n");
//    if(HMC5883L_ReadMag(test_mag) == 0)
//    {
//        USART6_SendString("  Mag: ");
//        USART6_SendNumber(test_mag[0]);
//        USART6_SendString(" ");
//        USART6_SendNumber(test_mag[1]);
//        USART6_SendString(" ");
//        USART6_SendNumber(test_mag[2]);
//        USART6_SendString("\r\n");
//    }
//    else
//    {
//        USART6_SendString("  HMC5883L Read Failed!\r\n");
//    }
//    
//    Delay_ms(100);
//    
//    // 测试读取MS5611
//    USART6_SendString("Testing MS5611...\r\n");
//    if(MS5611_ReadData(&temp, &press) == 0)
//    {
//        USART6_SendString("  Temp: ");
//        USART6_SendNumber(temp/100);
//        USART6_SendString("C  Press: ");
//        USART6_SendNumber(press/100);
//        USART6_SendString("hPa\r\n");
//    }
//    else
//    {
//        USART6_SendString("  MS5611 Read Failed!\r\n");
//    }
//    
//    USART6_SendString("=== Start Reading Sensor Data ===\r\n");
//    
//    // 主循环
//    uint32_t counter = 0;
//    while (1)
//    {
//        counter++;
//        
//        // 每10次发送一次标题
//        if(counter % 10 == 1)
//        {
//            USART6_SendString("Cnt AccX AccY AccZ GryX GryY GryZ MagX MagY MagZ Temp(C) Press(hPa)\r\n");
//        }
//        
//        if(GY86_ReadAll(&sensor_data) == 0)
//        {
//            // 发送计数
//            USART6_SendNumber(counter % 100);
//            USART6_SendString(" ");
//            
//            // 加速度计
//            USART6_SendNumber(sensor_data.accel_x);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.accel_y);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.accel_z);
//            USART6_SendString(" ");
//            
//            // 陀螺仪
//            USART6_SendNumber(sensor_data.gyro_x);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.gyro_y);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.gyro_z);
//            USART6_SendString(" ");
//            
//            // 磁力计
//            USART6_SendNumber(sensor_data.mag_x);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.mag_y);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.mag_z);
//            USART6_SendString(" ");
//            
//            // 温度和气压
//            USART6_SendNumber(sensor_data.temperature / 100);
//            USART6_SendString(" ");
//            USART6_SendNumber(sensor_data.pressure / 100);
//            USART6_SendString("\r\n");
//        }
//        else
//        {
//            USART6_SendString("Read Error\r\n");
//        }
//        
//        Delay_ms(500);  // 2Hz更新频率
//    }
//}

char buffer[128];
GY86_Data sensor_data;
	
int main(void)
{

    // 系统初始化
    SystemInit();
    
	  //初始化GY-86
	  GY86_Init();
	
    // 初始化USART2
    USART6_Init(9600);
    
    // 发送测试信息
    USART6_SendString("HC-05 Initialized!\r\n");
    
    // 主循环
    while (1)
    {
		if(GY86_ReadAll(&sensor_data) == 0)
        {
            // 发送加速度计数据
			USART6_Printf("Accel: X=%d Y=%d Z=%d | ", 
                                sensor_data.accel_x, sensor_data.accel_y, sensor_data.accel_z);
            
            // 发送陀螺仪数据
            USART6_Printf("Gyro: X=%d Y=%d Z=%d | ",
                                sensor_data.gyro_x, sensor_data.gyro_y, sensor_data.gyro_z);
            
            // 发送磁力计数据
            USART6_Printf("Mag: X=%d Y=%d Z=%d | ",
                                sensor_data.mag_x, sensor_data.mag_y, sensor_data.mag_z);
            
            // 发送温度和气压数据
            USART6_Printf("Temp: %d Press: %d\r\n",
                                sensor_data.temperature / 100, sensor_data.pressure / 100);
        }
        else
        {
            // 读取失败时发送错误信息
            USART6_SendString("Error reading sensor data!\r\n");
        }
        
        // 延迟200ms，控制发送频率
        Delay_ms(200);
    }
}




