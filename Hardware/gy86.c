//gy86.c
#include "gy86.h"
#include "i2c.h"
#include "delay.h"
#include "imu_rate.h"

//MS5611的校准数据
static uint16_t ms5611_cal[8]; // 全部 PROM 字，包括 CRC。

// MPU6050初始化
uint8_t MPU6050_Init(void) {
    uint8_t check;

    // 检查设备ID 确认是MPU6050的设备ID
    if(I2C_ReadByte(MPU6050_ADDRESS, MPU6050_WHO_AM_I, &check)) return 1;
    if(check != 0x68) return 1;

    // 触发复位设备
    if(I2C_WriteByte(MPU6050_ADDRESS, MPU6050_PWR_MGMT_1, 0x80)) return 1;
    Delay_ms(100);

    return MPU6050_Reconfigure();
}

// 不复位、不等待地重写全部配置（用于通信异常后的在线恢复）：传输失败后芯片可能
// 掉电复位（处于睡眠且寄存器恢复默认），也可能未复位；整组重写对两种情况均成立。
uint8_t MPU6050_Reconfigure(void) {
    uint8_t ignored;
    return MPU6050_ReconfigureReport(&ignored);
}

uint8_t MPU6050_ReconfigureReport(uint8_t *was_reset) {
    uint8_t check, power;
    *was_reset = 0;
    if(I2C_ReadByte(MPU6050_ADDRESS, MPU6050_WHO_AM_I, &check)) return 1;
    if(check != 0x68) return 1;
    // 写之前先读 PWR_MGMT_1：复位值 0x40（SLEEP=1）说明芯片掉电复位过（正常运行为 0x01）
    if(I2C_ReadByte(MPU6050_ADDRESS, MPU6050_PWR_MGMT_1, &power)) return 1;
    *was_reset = (power & 0x40u) ? 1u : 0u;
    // 唤醒设备，使用PLL作为时钟源
    if(I2C_WriteByte(MPU6050_ADDRESS, MPU6050_PWR_MGMT_1, 0x01)) return 1;
    // 设置加速度计±8g量程，陀螺仪±2000°/s量程（FS_SEL=3，16.4 LSB/(°/s)，见 gy86.h）
    if(I2C_WriteByte(MPU6050_ADDRESS, MPU6050_ACCEL_CONFIG, 0x10)) return 1;
    if(I2C_WriteByte(MPU6050_ADDRESS, MPU6050_GYRO_CONFIG, (uint8_t)(MPU6050_GYRO_FS_SEL << 3))) return 1;
    // 设置DLPF带宽44Hz，滤除高频噪声
    if(I2C_WriteByte(MPU6050_ADDRESS, MPU6050_CONFIG, 0x03)) return 1;
    // 采样率 1 kHz / (1 + SMPLRT_DIV)：默认 250 Hz，可选 100 Hz（imu_rate.h）
    if(I2C_WriteByte(MPU6050_ADDRESS, 0x19, (uint8_t)IMU_SAMPLE_DIV)) return 1;

    return 0;
}

// 使能Bypass模式，让主控MCU可以直接访问HMC5883L
uint8_t MPU6050_EnableBypass(void) {
    if(I2C_WriteByte(MPU6050_ADDRESS, 0x6A, 0x00)) return 1; // 关闭辅助I2C主机
    return I2C_WriteByte(MPU6050_ADDRESS, MPU6050_INT_PIN_CFG, 0x02);
}

/* TEMP_OUT of the last sample (bytes 6..7 of the burst): deg C = raw / 340 + 36.53. */
static int16_t last_temperature_raw;
int16_t MPU6050_TemperatureRaw(void) { return last_temperature_raw; }

static void decode_accel_gyro(const uint8_t* buffer, int16_t* accel, int16_t* gyro) {
    last_temperature_raw = (int16_t)((buffer[6] << 8) | buffer[7]);
    accel[0] = (int16_t)((buffer[0] << 8) | buffer[1]);   // Accel X
    accel[1] = (int16_t)((buffer[2] << 8) | buffer[3]);   // Accel Y
    accel[2] = (int16_t)((buffer[4] << 8) | buffer[5]);   // Accel Z
    gyro[0] = (int16_t)((buffer[8] << 8) | buffer[9]);    // Gyro X
    gyro[1] = (int16_t)((buffer[10] << 8) | buffer[11]);  // Gyro Y
    gyro[2] = (int16_t)((buffer[12] << 8) | buffer[13]); // Gyro Z
}

uint8_t MPU6050_ReadAccelGyro(int16_t* accel, int16_t* gyro) {
    if(!accel || !gyro) return 1;
    uint8_t status;
    if(I2C_ReadByte(MPU6050_ADDRESS, MPU6050_INT_STATUS, &status)) return 1;
    if(!(status & 1u)) return GY86_NOT_READY;
    uint8_t buffer[14];
    if(I2C_ReadData(MPU6050_ADDRESS, MPU6050_ACCEL_XOUT_H, buffer, sizeof buffer)) return 1;
    decode_accel_gyro(buffer, accel, gyro);
    return 0;
}

uint8_t MPU6050_ReadAccelGyroOnReady(int16_t* accel, int16_t* gyro) {
    if(!accel || !gyro) return 1;
    /* INT_STATUS is adjacent to the sample. One burst keeps all axes coherent. */
    uint8_t buffer[15];
    if(I2C_ReadData(MPU6050_ADDRESS, MPU6050_INT_STATUS, buffer, sizeof buffer)) return 1;
    if(!(buffer[0] & 1u)) return GY86_NOT_READY;
    decode_accel_gyro(buffer + 1, accel, gyro);
    return 0;
}

// HMC5883L初始化
uint8_t HMC5883L_Init(void) {
    uint8_t id[3];
    if(I2C_ReadData(HMC5883L_ADDRESS, 0x0A, id, 3)) return 1;
    if(id[0]!='H' || id[1]!='4' || id[2]!='3') return 1;
    // 设置采样率75Hz，正常测量模式
    if(I2C_WriteByte(HMC5883L_ADDRESS, HMC5883L_CONFIG_A, 0x78)) return 1;
    // 设置增益±1.3Ga
    if(I2C_WriteByte(HMC5883L_ADDRESS, HMC5883L_CONFIG_B, 0x20)) return 1;
    // 设置连续测量模式
    if(I2C_WriteByte(HMC5883L_ADDRESS, HMC5883L_MODE, 0x00)) return 1;
    
    return 0;
}

// 读取HMC5883L磁力计数据
uint8_t HMC5883L_ReadMag(int16_t* mag) {
    if(!mag) return 1;
    uint8_t buffer[6];
    uint8_t status;
    if(I2C_ReadByte(HMC5883L_ADDRESS, 0x09, &status)) return 1;
    if(!(status & 1u)) return GY86_NOT_READY;
    
    if(I2C_ReadData(HMC5883L_ADDRESS, HMC5883L_DATA_X_MSB, buffer, 6)) return 1;
    
    mag[0] = (int16_t)((buffer[0] << 8) | buffer[1]);   // Mag X
    mag[2] = (int16_t)((buffer[2] << 8) | buffer[3]);   // 硬件寄存器次序是 X、Z、Y
    mag[1] = (int16_t)((buffer[4] << 8) | buffer[5]);   // 对外仍为 X、Y、Z
    if(mag[0]==-4096 || mag[1]==-4096 || mag[2]==-4096) return 1;
    
    return 0;
}

// MS5611初始化
uint8_t MS5611_Init(void) {
    uint8_t i;
    uint8_t buffer[2];
    
    // 复位MS5611
    if(I2C_WriteCommand(MS5611_ADDRESS, MS5611_RESET)) return 1;
    Delay_ms(10);
    
    // 读取校准数据
    for(i = 0; i < 8; i++) {
        if(I2C_ReadData(MS5611_ADDRESS, 0xA0 + i * 2, buffer, 2)) return 1;
        ms5611_cal[i] = (buffer[0] << 8) | buffer[1];
    }
    
    for(i=1;i<=6;i++) if(ms5611_cal[i]==0 || ms5611_cal[i]==0xFFFF) return 1;
    if(ms5611_crc4(ms5611_cal)!=(ms5611_cal[7]&15u)) return 1;
    return 0;
}

// 读取MS5611数据
uint8_t MS5611_ReadData(int32_t* temperature, int32_t* pressure) {
    uint8_t buffer[3];
    uint32_t d1 = 0, d2 = 0;
    if(!temperature || !pressure) return 1;

    // 开始D1转换（压力），OSR=4096，最多9.04ms。
    if(I2C_WriteCommand(MS5611_ADDRESS, MS5611_CONV_D1 | 0x08)) return 1;
    Delay_ms(10);
    // ADC_READ 是命令，不是“寄存器+伪数据”写操作。
    if(I2C_ReadData(MS5611_ADDRESS, MS5611_ADC_READ, buffer, 3)) return 1;
    d1 = ((uint32_t)buffer[0] << 16) | ((uint32_t)buffer[1] << 8) | buffer[2];

    // 开始D2转换（温度）
    if(I2C_WriteCommand(MS5611_ADDRESS, MS5611_CONV_D2 | 0x08)) return 1;
    Delay_ms(10);
    if(I2C_ReadData(MS5611_ADDRESS, MS5611_ADC_READ, buffer, 3)) return 1;
    d2 = ((uint32_t)buffer[0] << 16) | ((uint32_t)buffer[1] << 8) | buffer[2];

    // 计算实际温度和压力值，含低温二阶补偿；错误不发布为有效数据。
    return ms5611_compensate(ms5611_cal, d1, d2, temperature, pressure) ? 0 : 1;
}

// GY86整体初始化
uint8_t GY86_Init(void) {
    if(MPU6050_Init()) return 1;
    Delay_ms(10);
    
    if(MPU6050_EnableBypass()) return 1;
    Delay_ms(10);
    
    if(HMC5883L_Init()) return 1;
    Delay_ms(10);
    
    if(MS5611_Init()) return 1;
    Delay_ms(10);
    
    return 0;
}

// 读取所有传感器数据
uint8_t GY86_ReadAll(GY86_Data* data) {
    if(!data) return 1;
    int16_t accel[3], gyro[3], mag[3];
    
    if(MPU6050_ReadAccelGyro(accel, gyro)) return 1;
    if(HMC5883L_ReadMag(mag)) return 1;
    if(MS5611_ReadData(&data->temperature, &data->pressure)) return 1;
    
    data->accel_x = accel[0]; data->accel_y = accel[1]; data->accel_z = accel[2];
    data->gyro_x = gyro[0]; data->gyro_y = gyro[1]; data->gyro_z = gyro[2];
    data->mag_x = mag[0]; data->mag_y = mag[1]; data->mag_z = mag[2];
    
    return 0;
}
