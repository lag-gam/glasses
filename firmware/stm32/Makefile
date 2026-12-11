# Command-line build for the NUCLEO-L4R5ZI firmware.
#   ./fetch_deps.sh      (once: clones the ST HAL + CMSIS into ./deps)
#   make                 -> build/glasses.elf, .bin, .hex
#   make flash           -> program over ST-LINK (needs st-flash or STM32_Programmer_CLI)

TARGET  = glasses
BUILD   = build
DEPS   ?= deps
HAL     = $(DEPS)/stm32l4xx_hal_driver
DEVICE  = $(DEPS)/cmsis_device_l4
CORE    = $(DEPS)/cmsis_core/CMSIS/Core

PREFIX  = arm-none-eabi-
CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size

HAL_MODULES = hal hal_adc hal_adc_ex hal_cortex hal_dac hal_dac_ex hal_dma hal_dma_ex \
              hal_exti hal_flash hal_flash_ex hal_gpio hal_i2c hal_i2c_ex hal_pwr hal_pwr_ex \
              hal_rcc hal_rcc_ex hal_tim hal_tim_ex hal_uart hal_uart_ex

C_SRC = app/app.c app/eye.c app/head.c ../../shared/proto.c \
        hw/main.c hw/board.c hw/mpu6050.c hw/console.c hw/link.c hw/stm32l4xx_it.c \
        hw/system_stm32l4xx.c \
        $(foreach m,$(HAL_MODULES),$(HAL)/Src/stm32l4xx_$(m).c)
ASM_SRC = hw/startup_stm32l4r5xx.s

MCU    = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS   = -DSTM32L4R5xx -DUSE_HAL_DRIVER
ifdef GESTURES
DEFS  += -DGESTURES=$(GESTURES)
endif
INCS   = -Iapp -Ihw -I../../shared -I$(HAL)/Inc -I$(DEVICE)/Include -I$(CORE)/Include
CFLAGS = $(MCU) $(DEFS) $(INCS) -std=gnu11 -O2 -g3 -Wall -Wextra -Wno-unused-parameter \
         -ffunction-sections -fdata-sections -fsingle-precision-constant -MMD -MP
LDFLAGS = $(MCU) -TSTM32L4R5ZITX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
          -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -Wl,--print-memory-usage
LIBS   = -lm

OBJS = $(addprefix $(BUILD)/,$(notdir $(C_SRC:.c=.o))) $(addprefix $(BUILD)/,$(notdir $(ASM_SRC:.s=.o)))
vpath %.c $(sort $(dir $(C_SRC)))
vpath %.s $(sort $(dir $(ASM_SRC)))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin $(BUILD)/$(TARGET).hex

$(BUILD):
	mkdir -p $@

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD)/%.o: %.s | $(BUILD)
	$(CC) -c $(MCU) $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) $(LIBS) -o $@
	$(SIZE) $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

flash: $(BUILD)/$(TARGET).bin
	@if command -v st-flash >/dev/null; then st-flash --reset write $< 0x08000000; \
	else STM32_Programmer_CLI -c port=SWD -w $< 0x08000000 -v -rst; fi

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)

.PHONY: all flash clean
