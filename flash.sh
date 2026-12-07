#!/bin/sh
# 编译、烧录、回读校验并复位 STM32F401RE 飞控固件。
# 可通过环境变量指定编译选项，例如：
#   MOTOR_MODE=pwm RC_MODE=ppm IMU_IRQ=0 ./flash.sh [ST-LINK序列号]
set -eu
cd "$(dirname -- "$0")"
if [ "$#" -gt 1 ]; then echo '用法：[MOTOR_MODE=dshot|pwm] [RC_MODE=sbus|ppm] [IMU_IRQ=1|0] [IMU_HZ=250|100] [I2C_HZ=400000|80000] ./flash.sh [ST-LINK序列号]' >&2; exit 1; fi
STLINK_SERIAL=$(python3 scripts/select-probe.py "${1:-}")
export STLINK_SERIAL
if [ ! -x .tools/root/usr/bin/arm-none-eabi-gcc ] && ! command -v arm-none-eabi-gcc >/dev/null 2>&1; then
    echo '未找到 arm-none-eabi-gcc，请先安装 ARM GNU 工具链并加入 PATH。' >&2
    exit 1
fi
image=$(make --no-print-directory print-elf)
make -j4 integrated
exec sh scripts/openocd.sh \
    -c 'init; set chip [lindex [read_memory 0xe0042000 32 1] 0]; if {($chip & 0xfff) != 0x433} {error "Expected STM32F401; refusing to program"}' \
    -c "program $image verify reset exit"
