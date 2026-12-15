.DEFAULT_GOAL := all

CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

OUT      := build/firmware
LDSCRIPT ?= STM32H753ZITX_FLASH.ld
STARTUP  ?= startup_stm32h753xx.s

CPUFLAGS := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard

# Put system_stm32h7xx.c in src/. For a CubeH7 tree, set CMSIS to Drivers/CMSIS.
CMSIS ?= cmsis
CPPFLAGS := -DSTM32H753xx -DHSE_VALUE=8000000U -DUSE_PWR_LDO_SUPPLY \
            -Iinc -Isrc -I$(CMSIS) -I$(CMSIS)/Include \
            -I$(CMSIS)/Device/ST/STM32H7xx/Include
CFLAGS := $(CPUFLAGS) -std=c11 -O3 -g -ffunction-sections -fdata-sections \
          -Wall -Wextra -MMD -MP

# The linker script must use ENTRY(Reset_Handler) and KEEP the vector table.
# The project supplies Reset_Handler and its own _init in syscalls.c.
LDFLAGS := $(CPUFLAGS) -nostartfiles -T$(LDSCRIPT) --specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=$(OUT).map
LDLIBS := -Wl,--start-group -lm -lc -lgcc -Wl,--end-group

C_SOURCES := $(wildcard src/*.c)
C_OBJECTS := $(patsubst src/%.c,build/%.o,$(C_SOURCES))
OBJECTS   := $(C_OBJECTS) build/$(basename $(notdir $(STARTUP))).o
DEPS      := $(C_OBJECTS:.o=.d)

.PHONY: all clean size
all: $(OUT).elf $(OUT).bin $(OUT).hex size

build:
	mkdir -p build

build/%.o: src/%.c Makefile | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c $< -o $@

build/$(basename $(notdir $(STARTUP))).o: $(STARTUP) Makefile | build
	$(CC) $(CPUFLAGS) -g -c $< -o $@

$(OUT).elf: $(OBJECTS) $(LDSCRIPT) Makefile
	$(CC) $(LDFLAGS) $(OBJECTS) $(LDLIBS) -o $@

$(OUT).bin: $(OUT).elf
	$(OBJCOPY) -O binary $< $@

$(OUT).hex: $(OUT).elf
	$(OBJCOPY) -O ihex $< $@

size: $(OUT).elf
	$(SIZE) $<

clean:
	rm -rf build

-include $(DEPS)
