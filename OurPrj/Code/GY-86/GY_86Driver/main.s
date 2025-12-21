; GY-86驱动主程序 - STM32F401RET6
; 使用I2C3 (PC0-SCL, PC1-SDA) 和 USART2 (PA2-TX, PA3-RX)
    AREA    MAIN_PROGRAM, CODE, READONLY
    EXPORT  __main
    IMPORT  SystemClock_Init
    IMPORT  I2C1_Init
    IMPORT  I2C_WriteByte
    IMPORT  I2C_ReadBytes
    THUMB

; 常量定义
MPU6050_ADDR     EQU  0x68
HMC5883L_ADDR    EQU  0x1E
MS5611_ADDR      EQU  0x77

; MPU6050寄存器
MPU6050_WHO_AM_I     EQU  0x75
MPU6050_PWR_MGMT_1   EQU  0x6B
MPU6050_SMPLRT_DIV   EQU  0x19
MPU6050_CONFIG       EQU  0x1A
MPU6050_GYRO_CONFIG  EQU  0x1B
MPU6050_ACCEL_CONFIG EQU  0x1C
MPU6050_INT_ENABLE   EQU  0x38
MPU6050_ACCEL_XOUT_H EQU  0x3B
MPU6050_TEMP_OUT_H   EQU  0x41
MPU6050_GYRO_XOUT_H  EQU  0x43

; HMC5883L寄存器
HMC5883L_CONFIG_A    EQU  0x00
HMC5883L_CONFIG_B    EQU  0x01
HMC5883L_MODE        EQU  0x02
HMC5883L_DATA_X_MSB  EQU  0x03
HMC5883L_DATA_X_LSB  EQU  0x04
HMC5883L_DATA_Z_MSB  EQU  0x05
HMC5883L_DATA_Z_LSB  EQU  0x06
HMC5883L_DATA_Y_MSB  EQU  0x07
HMC5883L_DATA_Y_LSB  EQU  0x08

; 硬件地址常量
RCC_BASE        EQU  0x40023800
GPIOA_BASE      EQU  0x40020000
USART2_BASE     EQU  0x40004400

__main PROC
    ; 使用MOVW/MOVT加载地址，避免文字池问题
    BL SystemClock_Init      ; 初始化系统时钟(168MHz)
    BL I2C1_Init            ; 初始化I2C3 (PC0,PC1)
    BL LED_Init             ; 初始化LED (PA5)
    BL USART_Init           ; 初始化串口 (PA2,PA3)
    
    ; 发送启动消息
    MOVW R0, #:lower16:msg_startup
    MOVT R0, #:upper16:msg_startup
    BL USART_SendString
    
    ; LED闪烁3次表示初始化开始
    MOV R5, #3
init_blink
    BL LED_Blink
    SUBS R5, R5, #1
    BNE init_blink
    
    ; 初始化GY-86传感器
    BL GY86_Init
    
    ; 验证MPU6050连接
    BL Check_MPU6050_Connection
    
    ; 发送初始化完成消息
    MOVW R0, #:lower16:msg_init_ok
    MOVT R0, #:upper16:msg_init_ok
    BL USART_SendString
    
    ; 添加文字池
    LTORG
    
main_loop
    ; 读取MPU6050数据
    BL Read_MPU6050_All
    
    ; 读取HMC5883L数据
    BL Read_HMC5883L_All
    
    ; 数据处理和转换
    BL Process_Sensor_Data
    
    ; 输出传感器数据到串口
    BL Print_Sensor_Data
    
    ; 每次读取成功LED闪烁一次
    BL LED_Blink
    
    ; 延时约100ms
    BL Delay_100ms
    
    B main_loop
    ENDP

; LED初始化 (PA5 - 开发板LED)
LED_Init PROC
    ; 使能GPIOA时钟
    MOVW R0, #:lower16:RCC_BASE
    MOVT R0, #:upper16:RCC_BASE
    LDR R1, [R0, #0x30]      ; RCC_AHB1ENR
    ORR R1, R1, #0x00000001  ; 使能GPIOA时钟
    STR R1, [R0, #0x30]
    
    ; 配置PA5为输出
    MOVW R0, #:lower16:GPIOA_BASE
    MOVT R0, #:upper16:GPIOA_BASE
    LDR R1, [R0, #0x00]      ; GPIOA_MODER
    BIC R1, R1, #0x00000C00  ; 清除PA5配置
    ORR R1, R1, #0x00000400  ; PA5输出模式(01)
    STR R1, [R0, #0x00]
    
    ; 默认关闭LED
    MOV R1, #0x00200000      ; PA5复位
    STR R1, [R0, #0x18]      ; GPIOA_BSRR
    
    BX LR
    ENDP

; LED闪烁函数
LED_Blink PROC
    PUSH {R0-R2, LR}
    MOVW R0, #:lower16:GPIOA_BASE
    MOVT R0, #:upper16:GPIOA_BASE
    
    ; LED亮
    MOV R1, #0x0020          ; PA5置位
    STR R1, [R0, #0x18]      ; GPIOA_BSRR
    
    BL Delay_Short
    
    ; LED灭
    MOV R1, #0x00200000      ; PA5复位
    STR R1, [R0, #0x18]      ; GPIOA_BSRR
    
    POP {R0-R2, PC}
    ENDP

; USART2初始化 (PA2-TX, PA3-RX)
USART_Init PROC
    ; 使能GPIOA和USART2时钟
    MOVW R0, #:lower16:RCC_BASE
    MOVT R0, #:upper16:RCC_BASE
    LDR R1, [R0, #0x30]      ; RCC_AHB1ENR
    ORR R1, R1, #0x00000001  ; 使能GPIOA时钟
    STR R1, [R0, #0x30]
    
    LDR R1, [R0, #0x44]      ; RCC_APB1ENR
    ORR R1, R1, #0x00020000  ; 使能USART2时钟
    STR R1, [R0, #0x44]
    
    ; 配置PA2(TX), PA3(RX)为AF7
    MOVW R0, #:lower16:GPIOA_BASE
    MOVT R0, #:upper16:GPIOA_BASE
    LDR R1, [R0, #0x00]      ; GPIOA_MODER
    BIC R1, R1, #0x000000F0  ; 清除PA2,PA3配置
    ORR R1, R1, #0x000000A0  ; PA2,PA3设置为AF模式(10)
    STR R1, [R0, #0x00]
    
    LDR R1, [R0, #0x20]      ; GPIOA_AFRL
    BIC R1, R1, #0x0000FF00  ; 清除PA2,PA3 AF配置
    ORR R1, R1, #0x00007700  ; PA2,PA3设置为AF7 (USART2)
    STR R1, [R0, #0x20]
    
    ; 配置USART2
    MOVW R0, #:lower16:USART2_BASE
    MOVT R0, #:upper16:USART2_BASE
    
    ; 波特率 115200 (84MHz/115200 = 729.166)
    MOV R1, #0x02D9          ; 729 = 0x2D9
    STR R1, [R0, #0x08]      ; USART_BRR
    
    ; 使能USART, TX, RX, 8位数据
    MOV R1, #0x0000000C      ; TE=1, RE=1
    STR R1, [R0, #0x0C]      ; USART_CR1
    MOV R1, #0x00002000      ; UE=1
    STR R1, [R0, #0x0C]      ; USART_CR1
    
    BX LR
    ENDP

; 串口发送一个字符
USART_SendChar PROC
    ; R0: 要发送的字符
    PUSH {R1-R2, LR}
    MOVW R1, #:lower16:USART2_BASE
    MOVT R1, #:upper16:USART2_BASE
    
wait_txe
    LDR R2, [R1, #0x1C]      ; USART_SR
    TST R2, #0x00000080      ; 检查TXE标志
    BEQ wait_txe
    
    STR R0, [R1, #0x04]      ; USART_DR
    POP {R1-R2, PC}
    ENDP

; 串口发送字符串
USART_SendString PROC
    ; R0: 字符串地址
    PUSH {R0-R1, LR}
    MOV R1, R0
    
send_loop
    LDRB R0, [R1], #1
    CMP R0, #0
    BEQ send_done
    BL USART_SendChar
    B send_loop
    
send_done
    POP {R0-R1, PC}
    ENDP

; 发送16位有符号数
USART_SendS16 PROC
    ; R0: 要发送的16位有符号数
    PUSH {R0-R5, LR}
    MOV R4, R0
    
    ; 检查是否为负数
    MOV R5, #0               ; 符号标志
    CMP R4, #0
    BGE positive
    MOV R5, #1               ; 设置为负数
    MOV R0, #'-'
    BL USART_SendChar
    MVN R4, R4
    ADD R4, R4, #1
    
positive
    ; 转换为十进制字符串
    MOVW R3, #:lower16:temp_buffer
    MOVT R3, #:upper16:temp_buffer
    ADD R3, R3, #10          ; 缓冲区末尾
    
    MOV R0, #0
    STRB R0, [R3]            ; 字符串结束符
    
    ; 处理0的特殊情况
    CMP R4, #0
    BNE convert_loop
    MOV R0, #'0'
    BL USART_SendChar
    B send_done_s16
    
convert_loop
    SUB R3, R3, #1
    MOV R0, R4
    MOV R1, #10
    BL Divide                ; 调用除法函数
    ADD R2, R1, #'0'         ; 余数转换为ASCII
    STRB R2, [R3]
    MOV R4, R0               ; 商
    CMP R4, #0
    BNE convert_loop
    
    ; 发送转换后的字符串
    MOV R0, R3
    BL USART_SendString
    
send_done_s16
    POP {R0-R5, PC}
    ENDP

; 简单的除法函数
Divide PROC
    ; R0: 被除数, R1: 除数
    ; 返回: R0: 商, R1: 余数
    PUSH {R2}
    MOV R2, #0
divide_loop
    CMP R0, R1
    BLT divide_done
    SUB R0, R0, R1
    ADD R2, R2, #1
    B divide_loop
divide_done
    MOV R1, R0
    MOV R0, R2
    POP {R2}
    BX LR
    ENDP

; 检查MPU6050连接
Check_MPU6050_Connection PROC
    PUSH {R0-R5, LR}
    
    ; 读取WHO_AM_I寄存器 (应该返回0x68)
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_WHO_AM_I
    MOVW R2, #:lower16:mpu_whoami
    MOVT R2, #:upper16:mpu_whoami
    MOV R3, #1
    BL I2C_ReadBytes
    
    ; 检查返回值
    LDRB R4, [R2]
    CMP R4, #0x68
    BNE check_failed
    
    ; 连接成功
    MOVW R0, #:lower16:msg_mpu_found
    MOVT R0, #:upper16:msg_mpu_found
    BL USART_SendString
    
    ; 输出WHO_AM_I值
    MOVW R0, #:lower16:msg_whoami
    MOVT R0, #:upper16:msg_whoami
    BL USART_SendString
    MOV R0, R4
    BL USART_SendS16
    MOVW R0, #:lower16:msg_newline
    MOVT R0, #:upper16:msg_newline
    BL USART_SendString
    
    B check_done
    
check_failed
    ; 连接失败
    MOVW R0, #:lower16:msg_mpu_not_found
    MOVT R0, #:upper16:msg_mpu_not_found
    BL USART_SendString
    
    ; 输出实际值
    MOVW R0, #:lower16:msg_whoami
    MOVT R0, #:upper16:msg_whoami
    BL USART_SendString
    MOV R0, R4
    BL USART_SendS16
    MOVW R0, #:lower16:msg_newline
    MOVT R0, #:upper16:msg_newline
    BL USART_SendString
    
check_done
    POP {R0-R5, PC}
    ENDP

; GY-86初始化
GY86_Init PROC
    PUSH {R0-R2, LR}
    
    MOVW R0, #:lower16:msg_init_mpu
    MOVT R0, #:upper16:msg_init_mpu
    BL USART_SendString
    
    ; 初始化MPU6050
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_PWR_MGMT_1
    MOV R2, #0x80           ; 设备复位
    BL I2C_WriteByte
    
    BL Delay_Short
    
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_PWR_MGMT_1
    MOV R2, #0x00           ; 退出睡眠模式
    BL I2C_WriteByte
    
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_SMPLRT_DIV
    MOV R2, #0x07           ; 采样率分频
    BL I2C_WriteByte
    
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_CONFIG
    MOV R2, #0x00           ; 配置
    BL I2C_WriteByte
    
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_GYRO_CONFIG
    MOV R2, #0x00           ; ±250°/s范围
    BL I2C_WriteByte
    
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_ACCEL_CONFIG
    MOV R2, #0x00           ; ±2g范围
    BL I2C_WriteByte
    
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_INT_ENABLE
    MOV R2, #0x00           ; 禁用中断
    BL I2C_WriteByte
    
    MOVW R0, #:lower16:msg_init_hmc
    MOVT R0, #:upper16:msg_init_hmc
    BL USART_SendString
    
    ; 初始化HMC5883L
    MOV R0, #HMC5883L_ADDR
    MOV R1, #HMC5883L_CONFIG_A
    MOV R2, #0x70           ; 8样本平均，15Hz输出
    BL I2C_WriteByte
    
    MOV R0, #HMC5883L_ADDR
    MOV R1, #HMC5883L_CONFIG_B
    MOV R2, #0xA0           ; 增益=5
    BL I2C_WriteByte
    
    MOV R0, #HMC5883L_ADDR
    MOV R1, #HMC5883L_MODE
    MOV R2, #0x00           ; 连续测量模式
    BL I2C_WriteByte
    
    POP {R0-R2, PC}
    ENDP

; 读取MPU6050所有数据 (加速度计、温度、陀螺仪)
Read_MPU6050_All PROC
    PUSH {R0-R3, LR}
    
    ; 从0x3B开始读取14个字节
    MOV R0, #MPU6050_ADDR
    MOV R1, #MPU6050_ACCEL_XOUT_H
    MOVW R2, #:lower16:mpu6050_raw_data
    MOVT R2, #:upper16:mpu6050_raw_data
    MOV R3, #14
    BL I2C_ReadBytes
    
    ; 转换原始数据为有符号整数
    BL Convert_MPU6050_Data
    
    POP {R0-R3, PC}
    ENDP

; 转换MPU6050原始数据
Convert_MPU6050_Data PROC
    PUSH {R0-R7, LR}
    MOVW R0, #:lower16:mpu6050_raw_data
    MOVT R0, #:upper16:mpu6050_raw_data
    MOVW R1, #:lower16:mpu6050_processed_data
    MOVT R1, #:upper16:mpu6050_processed_data
    
    ; 加速度计X轴
    LDRB R2, [R0, #0]       ; ACCEL_XOUT_H
    LDRB R3, [R0, #1]       ; ACCEL_XOUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #0]       ; 存储为有符号16位
    
    ; 加速度计Y轴
    LDRB R2, [R0, #2]       ; ACCEL_YOUT_H
    LDRB R3, [R0, #3]       ; ACCEL_YOUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #2]
    
    ; 加速度计Z轴
    LDRB R2, [R0, #4]       ; ACCEL_ZOUT_H
    LDRB R3, [R0, #5]       ; ACCEL_ZOUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #4]
    
    ; 温度
    LDRB R2, [R0, #6]       ; TEMP_OUT_H
    LDRB R3, [R0, #7]       ; TEMP_OUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #6]
    
    ; 陀螺仪X轴
    LDRB R2, [R0, #8]       ; GYRO_XOUT_H
    LDRB R3, [R0, #9]       ; GYRO_XOUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #8]
    
    ; 陀螺仪Y轴
    LDRB R2, [R0, #10]      ; GYRO_YOUT_H
    LDRB R3, [R0, #11]      ; GYRO_YOUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #10]
    
    ; 陀螺仪Z轴
    LDRB R2, [R0, #12]      ; GYRO_ZOUT_H
    LDRB R3, [R0, #13]      ; GYRO_ZOUT_L
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #12]
    
    POP {R0-R7, PC}
    ENDP

; 读取HMC5883L所有数据
Read_HMC5883L_All PROC
    PUSH {R0-R3, LR}
    
    ; 从0x03开始读取6个字节
    MOV R0, #HMC5883L_ADDR
    MOV R1, #HMC5883L_DATA_X_MSB
    MOVW R2, #:lower16:hmc5883l_raw_data
    MOVT R2, #:upper16:hmc5883l_raw_data
    MOV R3, #6
    BL I2C_ReadBytes
    
    ; 转换原始数据为有符号整数
    BL Convert_HMC5883L_Data
    
    POP {R0-R3, PC}
    ENDP

; 转换HMC5883L原始数据
Convert_HMC5883L_Data PROC
    PUSH {R0-R7, LR}
    MOVW R0, #:lower16:hmc5883l_raw_data
    MOVT R0, #:upper16:hmc5883l_raw_data
    MOVW R1, #:lower16:hmc5883l_processed_data
    MOVT R1, #:upper16:hmc5883l_processed_data
    
    ; X轴 (注意：HMC5883L数据顺序是X, Z, Y)
    LDRB R2, [R0, #0]       ; DATA_X_MSB
    LDRB R3, [R0, #1]       ; DATA_X_LSB
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #0]
    
    ; Z轴
    LDRB R2, [R0, #2]       ; DATA_Z_MSB
    LDRB R3, [R0, #3]       ; DATA_Z_LSB
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #2]
    
    ; Y轴
    LDRB R2, [R0, #4]       ; DATA_Y_MSB
    LDRB R3, [R0, #5]       ; DATA_Y_LSB
    LSL R2, R2, #8
    ORR R2, R2, R3
    STRH R2, [R1, #4]
    
    POP {R0-R7, PC}
    ENDP

; 传感器数据处理
Process_Sensor_Data PROC
    PUSH {R0-R5, LR}
    
    ; 这里可以添加数据滤波、校准等处理
    ; 示例：计算加速度计模值
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R1, [R0, #0]      ; accel_x
    LDRSH R2, [R0, #2]      ; accel_y  
    LDRSH R3, [R0, #4]      ; accel_z
    
    ; 计算平方和 (简化版)
    MUL R4, R1, R1
    MUL R5, R2, R2
    ADD R4, R4, R5
    MUL R5, R3, R3
    ADD R4, R4, R5
    
    MOVW R0, #:lower16:sensor_calculations
    MOVT R0, #:upper16:sensor_calculations
    STR R4, [R0, #0]        ; 存储加速度模值平方
    
    POP {R0-R5, PC}
    ENDP

; 输出传感器数据
Print_Sensor_Data PROC
    PUSH {R0-R2, LR}
    
    ; 输出加速度计数据
    MOVW R0, #:lower16:msg_accel
    MOVT R0, #:upper16:msg_accel
    BL USART_SendString
    
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R0, [R0, #0]       ; Accel X
    BL USART_SendS16
    
    MOV R0, #','
    BL USART_SendChar
    MOV R0, #' '
    BL USART_SendChar
    
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R0, [R0, #2]       ; Accel Y
    BL USART_SendS16
    
    MOV R0, #','
    BL USART_SendChar
    MOV R0, #' '
    BL USART_SendChar
    
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R0, [R0, #4]       ; Accel Z
    BL USART_SendS16
    
    MOVW R0, #:lower16:msg_newline
    MOVT R0, #:upper16:msg_newline
    BL USART_SendString
    
    ; 输出陀螺仪数据
    MOVW R0, #:lower16:msg_gyro
    MOVT R0, #:upper16:msg_gyro
    BL USART_SendString
    
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R0, [R0, #8]       ; Gyro X
    BL USART_SendS16
    
    MOV R0, #','
    BL USART_SendChar
    MOV R0, #' '
    BL USART_SendChar
    
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R0, [R0, #10]      ; Gyro Y
    BL USART_SendS16
    
    MOV R0, #','
    BL USART_SendChar
    MOV R0, #' '
    BL USART_SendChar
    
    MOVW R0, #:lower16:mpu6050_processed_data
    MOVT R0, #:upper16:mpu6050_processed_data
    LDRSH R0, [R0, #12]      ; Gyro Z
    BL USART_SendS16
    
    MOVW R0, #:lower16:msg_newline
    MOVT R0, #:upper16:msg_newline
    BL USART_SendString
    
    ; 输出磁力计数据
    MOVW R0, #:lower16:msg_mag
    MOVT R0, #:upper16:msg_mag
    BL USART_SendString
    
    MOVW R0, #:lower16:hmc5883l_processed_data
    MOVT R0, #:upper16:hmc5883l_processed_data
    LDRSH R0, [R0, #0]       ; Mag X
    BL USART_SendS16
    
    MOV R0, #','
    BL USART_SendChar
    MOV R0, #' '
    BL USART_SendChar
    
    MOVW R0, #:lower16:hmc5883l_processed_data
    MOVT R0, #:upper16:hmc5883l_processed_data
    LDRSH R0, [R0, #4]       ; Mag Y
    BL USART_SendS16
    
    MOV R0, #','
    BL USART_SendChar
    MOV R0, #' '
    BL USART_SendChar
    
    MOVW R0, #:lower16:hmc5883l_processed_data
    MOVT R0, #:upper16:hmc5883l_processed_data
    LDRSH R0, [R0, #2]       ; Mag Z
    BL USART_SendS16
    
    MOVW R0, #:lower16:msg_newline
    MOVT R0, #:upper16:msg_newline
    BL USART_SendString
    
    ; 输出分隔线
    MOVW R0, #:lower16:msg_separator
    MOVT R0, #:upper16:msg_separator
    BL USART_SendString
    
    POP {R0-R2, PC}
    ENDP

; 短延时
Delay_Short PROC
    PUSH {R0}
    MOV R0, #10000
delay_short_loop
    SUBS R0, R0, #1
    BNE delay_short_loop
    POP {R0}
    BX LR
    ENDP

; 100ms延时 (168MHz时钟)
Delay_100ms PROC
    PUSH {R0}
    MOV R0, #1680000        ; 168MHz下约100ms
delay_100ms_loop
    SUBS R0, R0, #1
    BNE delay_100ms_loop
    POP {R0}
    BX LR
    ENDP

; 在代码段末尾添加文字池
    LTORG

; 数据段定义
    AREA    SENSOR_DATA, DATA, READWRITE

; 传感器原始数据缓冲区
mpu6050_raw_data          SPACE 14
mpu6050_processed_data    SPACE 14
hmc5883l_raw_data         SPACE 6
hmc5883l_processed_data   SPACE 6
mpu_whoami                SPACE 1
sensor_calculations       SPACE 16
temp_buffer               SPACE 12

; 消息字符串
msg_startup        DCB "GY-86 Sensor System Starting...\r\n",0
msg_init_ok        DCB "GY-86 Initialization Complete\r\n",0
msg_init_mpu       DCB "Initializing MPU6050...\r\n",0
msg_init_hmc       DCB "Initializing HMC5883L...\r\n",0
msg_mpu_found      DCB "MPU6050 Found!\r\n",0
msg_mpu_not_found  DCB "MPU6050 Not Found!\r\n",0
msg_whoami         DCB "WHO_AM_I: ",0
msg_accel          DCB "Accel: ",0
msg_gyro           DCB "Gyro:  ",0
msg_mag            DCB "Mag:   ",0
msg_newline        DCB "\r\n",0
msg_separator      DCB "----------\r\n",0

    END