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
| 电调输出（M1–M4） | TIM3 CH1–CH4 + DMA1 | DShot300 四通道同步输出，500 Hz 控制周期 |
| IMU / 磁力计 / 气压计 | I2C1（PB8 SCL / PB9 SDA，400 kHz） | MPU6050（±8 g，±2000 °/s，250 Hz 数据就绪中断）+ HMC5883L / QMC5883L + BMP180 / MS5611 |
| 光流 / ToF 测距 | USART6 RX（PC7，115200 + DMA2 S1） | MTF-02P（自动识别 MicoLink / MSP 协议），支持空闲中断打标 |
| 遥控接收机 | TIM2 CH2（PA1 + DMA1 S6） | SBUS 双边沿定时捕获解码，支持失控保护检测 |
| 串口遥测链路 | USART1（PA9 TX / PA10 RX + DMA2） | 蓝牙串口通信，支持 9600 / 115200 波特率自适应 |
| 板载 Flash | SPI3（PC10/PC11/PC12 + CS） | W25Q128（16 MB），用于参数持久保存与飞行日志环形记录 |
| OLED 显示 | I2C3（PA8 SCL / PC9 SDA，128×32） | 5 页状态轮询显示与按键交互 |
| 电源监测与板载外设 | ADC1 + DMA2 / TIM1 + DMA2 | 电池电压与电流采样、蜂鸣器、WS2812 状态灯、按键与独立看门狗（IWDG） |

## 目录结构

```text
.
├── Config/                  # uC/OS-II 与固件功能配置头文件
├── Hardware/                # STM32F401 裸寄存器外设驱动（DShot、I2C、IMU、光流、SBUS、Flash、OLED 等）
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

可选构建参数：
- `IMU_HZ=100 I2C_HZ=80000`：切换为 100 Hz IMU / 80 kHz I2C 配置。
- `make size`：查看固件 Flash / RAM 占用。
- `make clean`：清理 `build/` 目录。

2. **烧录固件**（通过 ST-LINK/V2 连接 SWD 接口）：

```sh
./flash.sh
```

或使用 `make` 目标（连接多个调试器时可通过 `STLINK_SERIAL` 指定序列号）：

```sh
make probe
make flash
```

## 开源许可说明

- `third_party/ucos2/` 遵循其目录内 `LICENSE` 与 `NOTICE` 声明的 Apache-2.0 许可协议。
