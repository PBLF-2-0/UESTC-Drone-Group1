SHELL := /bin/sh
TOOL := sh scripts/tool.sh
CC := $(TOOL) arm-none-eabi-gcc
OC := sh scripts/openocd.sh
export STLINK_SERIAL
PORT := third_party/ucos2/Ports/ARM-Cortex-M/ARMv7-M
CPU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS := $(CPU) -std=gnu11 -Og -g3 -ffreestanding -fno-builtin -ffunction-sections -fdata-sections -Wall -Wextra -Werror
CPPFLAGS := -IInclude -IConfig -Ithird_party/ucos2/Source -I$(PORT)/GNU -DENABLE_OLED=1 -DENABLE_BOARD_BENCH=1 -DENABLE_DSHOT=1 -DENABLE_DIRECT_MOTOR_KEYS=1 -DENABLE_BOARD_FLASH=1
FW_BUILD := build/sbus
IMU_HZ ?= 250
I2C_HZ ?= 400000
ifeq ($(filter $(IMU_HZ),100 250),)
$(error IMU_HZ must be 100 or 250)
endif
ifeq ($(filter $(I2C_HZ),80000 400000),)
$(error I2C_HZ must be 80000 or 400000)
endif
CPPFLAGS += -DIMU_RATE_HZ=$(IMU_HZ)u -DHW_I2C_HZ=$(I2C_HZ)u
ifneq ($(IMU_HZ)-$(I2C_HZ),250-400000)
FW_BUILD := $(FW_BUILD)-imu$(IMU_HZ)-i2c$(I2C_HZ)
endif
COMMON := System/board.c System/board_clock.c System/control.c System/mcu_load.c Start/startup.c System/runtime.c third_party/ucos2/Source/ucos_ii.c $(PORT)/os_cpu_c.c $(PORT)/GNU/os_dbg.c $(PORT)/GNU/os_cpu_a.S
STAGE_SRC := System/stage_control.c System/stage_params.c System/stage_math.c System/stage_link.c System/stage_protocol.c System/stage_flow_cal.c System/stage_flow_diag.c
INTEGRATED_SRC := User/main.c User/oled_status.c System/platform_guard.c System/status_ui.c System/motor_bench.c System/remote_bench.c System/rate_pid.c System/pid_trial.c System/beeper.c $(STAGE_SRC) $(wildcard Hardware/*.c) $(COMMON)
INTEGRATED_OBJ := $(addprefix $(FW_BUILD)/,$(addsuffix .o,$(INTEGRATED_SRC)))

.PHONY: all clean flash flash-integrated integrated server debug size probe backup

all: integrated

$(FW_BUILD)/Hardware/attitude.c.o $(FW_BUILD)/Hardware/sensor_cal.c.o $(addprefix $(FW_BUILD)/,$(addsuffix .o,$(STAGE_SRC))): CFLAGS += -O2 -fno-math-errno

$(FW_BUILD)/%.c.o: %.c Config/os_cfg.h Config/app_cfg.h Config/integration_cfg.h Makefile
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(CFLAGS) -MMD -MP -c $< -o $@

$(FW_BUILD)/%.S.o: %.S Config/os_cfg.h Makefile
	@mkdir -p $(dir $@)
	$(CC) $(CPPFLAGS) $(CPU) -g3 -c $< -o $@

integrated: $(FW_BUILD)/integrated.elf $(FW_BUILD)/integrated.bin $(FW_BUILD)/integrated.hex

$(FW_BUILD)/integrated.elf: $(INTEGRATED_OBJ) linker/stm32f401re.ld
	$(CC) $(CPU) -nostdlib -Tlinker/stm32f401re.ld -Wl,--gc-sections,-Map=$(FW_BUILD)/integrated.map $(INTEGRATED_OBJ) -lgcc -o $@
	$(TOOL) arm-none-eabi-size $@

$(FW_BUILD)/integrated.bin: $(FW_BUILD)/integrated.elf
	$(TOOL) arm-none-eabi-objcopy -O binary $< $@

$(FW_BUILD)/integrated.hex: $(FW_BUILD)/integrated.elf
	$(TOOL) arm-none-eabi-objcopy -O ihex $< $@

flash: flash-integrated

flash-integrated: integrated
	$(OC) -c 'program $(FW_BUILD)/integrated.elf verify reset exit'

probe:
	$(OC) -c 'init; targets; shutdown'

backup:
	@mkdir -p backups
	@test ! -e backups/original-flash.bin || { echo 'Original backup already exists; refusing to overwrite it.'; exit 1; }
	$(OC) -c 'init; reset halt; dump_image backups/original-flash.bin 0x08000000 0x80000; reset run; shutdown'

server:
	$(OC)

debug: integrated
	$(TOOL) gdb-multiarch -q $(FW_BUILD)/integrated.elf -ex 'target extended-remote localhost:3333' -ex 'monitor reset halt' -ex 'break main' -ex continue

size: $(FW_BUILD)/integrated.elf
	$(TOOL) arm-none-eabi-size $<

clean:
	rm -rf build

-include $(INTEGRATED_OBJ:.o=.d)
