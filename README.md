# UESTC-Drone-Group1

## 项目介绍

本项目是电子科技大学嵌入式综合设计课程的四轴飞行器项目。飞控采用 STM32F401RET6 主控和 uC/OS-II 实时操作系统，支持 Keil µVision 5 和 ARM GNU 工具链。

**指导教师**　廖勇

**小组成员**　郑炜诚、郭涵怡、陶镇松、高楷

## 仓库内容

- **V3.5 飞控固件**在仓库根目录，包含源码、[Keil 工程](f401_integrated.uvprojx)和[构建配置](Makefile)。
- **[历史资料](archive/)**保留小组原有工程、依赖资料和[原项目说明](archive/README.md)。

## 硬件平台与外设映射

| 模块 | 外设 / 引脚 | 说明 |
| :--- | :--- | :--- |
| MCU | STM32F401RET6 | 8 MHz HSE + PLL 84 MHz SYSCLK（无外部晶振时自动切换 HSI + PLL 84 MHz），FPv4-SP-D16 硬浮点 |
| 电调输出（M1–M4） | TIM3 CH1–CH4（PA6/PA7/PB0/PB1） | 默认 DShot300（+ DMA1，500 Hz 控制周期）；可选标准 50 Hz ESC PWM（1000–2000 µs） |
| IMU / 磁力计 / 气压计 | I2C1（PB8 SCL / PB9 SDA） | MPU6050（±8 g，±2000 °/s）+ HMC5883L / QMC5883L + BMP180 / MS5611；默认 250 Hz / 400 kHz + 数据就绪中断（PD2/PB4），可选无中断引脚纯 I2C 轮询与 100 Hz / 80 kHz |
| 光流 / ToF 测距 | USART6 RX（PC7，115200 + DMA2 S1） | MTF-02P（自动识别 MicoLink / MSP 协议），支持空闲中断打标 |
| 遥控接收机 | TIM2 CH2（PA1 + DMA1 S6） | 默认 SBUS 双边沿定时捕获解码（含失控保护）；可选标准 CPPM / PPM-SUM（4–8 通道） |
| 串口遥测链路 | USART1（PA9 TX / PA10 RX + DMA2） | 蓝牙串口通信，支持 9600 / 115200 波特率自适应 |
| 板载 Flash | SPI3（PC10/PC11/PC12 + CS） | W25Q128（16 MB），用于参数持久保存与飞行日志环形记录 |
| OLED 显示 | I2C3（PA8 SCL / PC9 SDA，128×32） | 5 页状态轮询显示与按键交互 |
| 电源监测与板载外设 | ADC1 + DMA2 / TIM1 + DMA2 | 电池电压与电流采样、蜂鸣器、WS2812 状态灯、按键与独立看门狗（IWDG） |

## 目录结构

```text
.
├── Config/                  # uC/OS-II 与固件功能配置头文件
├── Hardware/                # STM32F401 裸寄存器外设驱动（DShot/PWM、I2C、IMU、光流、SBUS/PPM、Flash、OLED 等）
├── Include/                 # 模块头文件、参数表与状态结构定义
├── Start/                   # 启动文件与中断向量表（GCC startup.c / Keil startup_stm32f401xx_keil.s）
├── System/                  # 飞控控制律、传感器融合、姿态/速率 PID、看门狗与链路协议
├── User/                    # 主程序入口（main.c）与 OLED 页面渲染（oled_status.c）
├── linker/                  # 链接脚本（stm32f401re.ld / stm32f401re_keil.sct）
├── scripts/                 # 工具链包装、OpenOCD 与 ST-LINK 序列号选择脚本
├── third_party/ucos2/       # uC/OS-II 内核与 ARMv7-M 移植层（GNU / ARM）
├── f401_integrated.uvprojx  # Keil uVision5 工程文件
├── Makefile                 # ARM GNU GCC 编译与烧录入口
├── flash.sh                 # 一键编译并烧录校验脚本
└── openocd.cfg              # ST-LINK SWD OpenOCD 配置
```

## 工程浏览与编译烧录

### Keil uVision5

直接双击打开根目录下的 `f401_integrated.uvprojx` 即可在 Keil MDK uVision5 中按模块分组（`User`、`Hardware`、`System`、`Start`、`Include`、`Config`、`UCOS-II Core`、`UCOS-II Port`）浏览全部固件源码与头文件。

### ARM GNU GCC（Linux / WSL）

需要安装 `arm-none-eabi-gcc`、`arm-none-eabi-objcopy`、`arm-none-eabi-size`、`openocd` 与 `python3`。

1. **编译固件**：

```sh
make integrated
```

默认输出位于 `build/sbus/`：
- `build/sbus/integrated.elf`
- `build/sbus/integrated.bin`
- `build/sbus/integrated.hex`
- `build/sbus/integrated.map`

2. **自定义配置（可选构建参数）**：

固件默认采用 **DShot300 电调 + SBUS 接收机 + GY-87/GY-86 数据就绪中断（250 Hz IMU / 400 kHz I2C）**，同时支持通过 `make` 参数按外设接线与硬件方案自由组合编译：

| 参数 | 可选值 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `MOTOR_MODE` | `dshot` / `pwm` | `dshot` | 电调信号：`dshot` 为 DShot300；`pwm` 为 50 Hz 标准 ESC PWM（1000–2000 µs，PA6/PA7/PB0/PB1） |
| `RC_MODE` | `sbus` / `ppm` | `sbus` | 接收机协议：`sbus` 为 SBUS（PA1）；`ppm` 为标准 CPPM / PPM-SUM（PA1，4–8 通道） |
| `IMU_IRQ` | `1` / `0` | `1` | GY-87/GY-86 采样方式：`1` 使用 PD2/PB4 数据就绪外部中断；`0` 仅通过 I2C1 定时轮询，无需连接 INT/DRDY 引脚 |
| `IMU_HZ` | `250` / `100` | `250` | MPU6050 采样与姿态更新频率（Hz） |
| `I2C_HZ` | `400000` / `80000` | `400000` | I2C1 总线速率（Hz） |

常见构建示例：

```sh
# 兼容 PWM 电调 + PPM 接收机 + 无中断引脚 GY-87（仅 4 线 I2C 轮询）
make integrated MOTOR_MODE=pwm RC_MODE=ppm IMU_IRQ=0

# 切换为 100 Hz IMU / 80 kHz I2C 低速总线配置（可与上述选项任意组合）
make integrated IMU_HZ=100 I2C_HZ=80000
make integrated MOTOR_MODE=pwm RC_MODE=ppm IMU_IRQ=0 IMU_HZ=100 I2C_HZ=80000
```

- 非默认参数组合的输出位于 `build/<RC_MODE>-<MOTOR_MODE>-irq<IMU_IRQ>-imu<IMU_HZ>-i2c<I2C_HZ>/`，与默认目录 `build/sbus/` 互不覆盖。
- `make size`（可附加相同构建参数）：查看固件 Flash / RAM 占用。
- `make clean`：清理 `build/` 目录。
- 在 Keil uVision5 中切换上述配置时，可在 `Options for Target -> C/C++ -> Define` 修改 `ENABLE_DSHOT`、`RC_MODE_PPM`、`ENABLE_IMU_IRQ`、`IMU_RATE_HZ`、`HW_I2C_HZ`，并同步切换 `Hardware` 分组中互斥驱动文件（`motor_dshot.c` / `motor_pwm.c`、`sbus_capture.c` + `sbus_decoder.c` / `ppm_capture.c`）的 `Include in Target Build` 勾选状态。

3. **烧录固件**（通过 ST-LINK/V2 连接 SWD 接口）：

```sh
./flash.sh
# 按自定义构建选项编译并烧录：
MOTOR_MODE=pwm RC_MODE=ppm IMU_IRQ=0 ./flash.sh
```

或使用 `make` 目标（连接多个调试器时可通过 `STLINK_SERIAL` 指定序列号）：

```sh
make probe
make flash
# 或附带构建参数烧录：
make flash MOTOR_MODE=pwm RC_MODE=ppm IMU_IRQ=0
```

## 开源许可说明

- `third_party/ucos2/` 遵循其目录内 `LICENSE` 与 `NOTICE` 声明的 Apache-2.0 许可协议。
