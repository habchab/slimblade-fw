# Makefile - Dual-sensor trackball firmware for the STM32F401.
#
#   make deps    fetch ST's HAL / CMSIS / USB library into third_party/
#   make         build build/slimblade.elf, .bin and .hex
#   make flash   program over SWD with an ST-Link (st-flash)
#   make dfu     program over USB with the built-in DFU bootloader
#   make test    compile and run the math unit tests on this PC
#   make sim     run the Python simulation
#   make clean
#
# Options:  make RAW_SENSOR_REPORT=1   (raw counts for calibration)
#           make PREFIX=/opt/gcc-arm/bin/arm-none-eabi-

TARGET      := slimblade
BUILD       := build

# ---- Toolchain ---------------------------------------------------------
PREFIX      ?= arm-none-eabi-
CC          := $(PREFIX)gcc
OBJCOPY     := $(PREFIX)objcopy
SIZE        := $(PREFIX)size
HOST_CC     ?= cc
PYTHON      ?= python3

# ---- Third-party code (see scripts/fetch_deps.sh) ----------------------
THIRD_PARTY := third_party
HAL_DIR     := $(THIRD_PARTY)/stm32f4xx_hal_driver
DEVICE_DIR  := $(THIRD_PARTY)/cmsis_device_f4
CORE_DIR    := $(THIRD_PARTY)/cmsis_core
USB_DIR     := $(THIRD_PARTY)/stm32_mw_usb_device

# ---- Sources -----------------------------------------------------------
APP_SRC := \
	src/main.c \
	src/board.c \
	src/adns7550.c \
	src/rotation.c \
	src/motion.c \
	src/frame_sync.c \
	src/buttons.c \
	src/buzzer.c \
	src/notch_click.c \
	src/stm32f4xx_it.c \
	src/startup_stm32f401.c \
	src/usb/usb_hid_trackball.c \
	src/usb/usbd_conf.c \
	src/usb/usbd_desc.c

HAL_MODULES := \
	stm32f4xx_hal stm32f4xx_hal_cortex stm32f4xx_hal_dma \
	stm32f4xx_hal_flash stm32f4xx_hal_flash_ex stm32f4xx_hal_gpio \
	stm32f4xx_hal_pcd stm32f4xx_hal_pcd_ex stm32f4xx_hal_pwr \
	stm32f4xx_hal_pwr_ex stm32f4xx_hal_rcc stm32f4xx_hal_rcc_ex \
	stm32f4xx_hal_spi stm32f4xx_ll_usb

VENDOR_SRC := \
	$(addprefix $(HAL_DIR)/Src/, $(addsuffix .c, $(HAL_MODULES))) \
	$(DEVICE_DIR)/Source/Templates/system_stm32f4xx.c \
	$(USB_DIR)/Core/Src/usbd_core.c \
	$(USB_DIR)/Core/Src/usbd_ctlreq.c \
	$(USB_DIR)/Core/Src/usbd_ioreq.c

INCLUDES := \
	-Isrc \
	-Isrc/usb \
	-I$(HAL_DIR)/Inc \
	-I$(DEVICE_DIR)/Include \
	-I$(CORE_DIR)/Include \
	-I$(USB_DIR)/Core/Inc

# ---- Flags -------------------------------------------------------------
RAW_SENSOR_REPORT ?= 0

CPU      := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFINES  := -DSTM32F401xC -DUSE_HAL_DRIVER -DRAW_SENSOR_REPORT=$(RAW_SENSOR_REPORT)
COMMON   := $(CPU) $(DEFINES) $(INCLUDES) -std=gnu11 -Os -g3 \
            -ffunction-sections -fdata-sections -MMD -MP
APP_WARN := -Wall -Wextra -Wdouble-promotion -Wshadow
VENDOR_WARN := -w

LDSCRIPT := linker/stm32f401cc.ld
LDFLAGS  := $(CPU) -T$(LDSCRIPT) -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map \
            -Wl,--print-memory-usage --specs=nano.specs --specs=nosys.specs
LDLIBS   := -lm

APP_OBJ    := $(APP_SRC:%.c=$(BUILD)/%.o)
VENDOR_OBJ := $(VENDOR_SRC:%.c=$(BUILD)/%.o)
OBJ        := $(APP_OBJ) $(VENDOR_OBJ)

# ---- Firmware ----------------------------------------------------------
.PHONY: all
all: check-deps $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex
	$(SIZE) $(BUILD)/$(TARGET).elf

$(BUILD)/$(TARGET).elf: $(OBJ) $(LDSCRIPT)
	$(CC) $(LDFLAGS) $(OBJ) $(LDLIBS) -o $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

# Our code: strict warnings.  Vendor code: warnings off (not ours to fix).
$(BUILD)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(COMMON) $(APP_WARN) -c $< -o $@

$(BUILD)/$(THIRD_PARTY)/%.o: $(THIRD_PARTY)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(COMMON) $(VENDOR_WARN) -c $< -o $@

.PHONY: check-deps
check-deps:
	@test -d $(HAL_DIR) -a -d $(DEVICE_DIR) -a -d $(CORE_DIR) -a -d $(USB_DIR) || \
	  { echo "Missing ST libraries in $(THIRD_PARTY)/ - run 'make deps' first."; exit 1; }

.PHONY: deps
deps:
	scripts/fetch_deps.sh

# ---- Programming -------------------------------------------------------
# SWD with an ST-Link:  https://github.com/stlink-org/stlink
.PHONY: flash
flash: $(BUILD)/$(TARGET).bin
	st-flash --reset write $< 0x08000000

# USB DFU: hold BOOT0, tap NRST, release BOOT0, then run this.
.PHONY: dfu
dfu: $(BUILD)/$(TARGET).bin
	dfu-util -a 0 -s 0x08000000:leave -D $<

# ---- Host-side checks --------------------------------------------------
.PHONY: test
test: $(BUILD)/host/test_math
	$(BUILD)/host/test_math

TEST_SRC := src/rotation.c src/motion.c src/frame_sync.c src/notch_click.c
$(BUILD)/host/test_math: tests/test_math.c $(TEST_SRC) $(TEST_SRC:.c=.h)
	@mkdir -p $(dir $@)
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Isrc tests/test_math.c $(TEST_SRC) -lm -o $@

.PHONY: sim
sim:
	$(PYTHON) sim/simulate.py

.PHONY: clean
clean:
	rm -rf $(BUILD)

-include $(OBJ:.o=.d)
