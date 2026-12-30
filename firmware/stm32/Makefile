# Builds the STM32F446RE firmware with arm-none-eabi-gcc.  make SIZE=mini|junior|human
SIZE ?= mini
DEPS ?= deps
B := build/$(SIZE)
CC := arm-none-eabi-gcc
CPU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
UPSIZE := $(shell echo $(SIZE) | tr a-z A-Z)
CORE := ../core
SRC := $(wildcard src/*.c) $(wildcard $(CORE)/src/*.c) $(wildcard $(CORE)/src/generated/*.c) \
       $(DEPS)/FreeRTOS-Kernel/tasks.c $(DEPS)/FreeRTOS-Kernel/list.c $(DEPS)/FreeRTOS-Kernel/queue.c $(DEPS)/FreeRTOS-Kernel/portable/GCC/ARM_CM4F/port.c
ASM := $(DEPS)/cmsis_device_f4/Source/Templates/gcc/startup_stm32f446xx.s
INC := -Iinclude -I$(CORE)/src -I$(DEPS)/cmsis_device_f4/Include -I$(DEPS)/CMSIS_5/CMSIS/Core/Include -I$(DEPS)/FreeRTOS-Kernel/include -I$(DEPS)/FreeRTOS-Kernel/portable/GCC/ARM_CM4F
CFLAGS := $(CPU) -std=gnu11 -O2 -g3 -Wall -Wextra -Wdouble-promotion -ffunction-sections -fdata-sections -DSTM32F446xx -DXV_SIZE_$(UPSIZE) $(INC)
OBJ := $(addprefix $(B)/,$(notdir $(SRC:.c=.o))) $(B)/startup.o
VPATH := $(sort $(dir $(SRC)))
all: $(B)/xivix.bin
$(B)/%.o: %.c | $(B) ; $(CC) $(CFLAGS) -c $< -o $@
$(B)/startup.o: $(ASM) | $(B) ; $(CC) $(CPU) -c $< -o $@
$(B)/xivix.elf: $(OBJ) linker.ld ; $(CC) $(CPU) -T linker.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections,-Map=$(B)/xivix.map $(OBJ) -lm -o $@ && arm-none-eabi-size $@
$(B)/xivix.bin: $(B)/xivix.elf ; arm-none-eabi-objcopy -O binary $< $@
$(B): ; mkdir -p $@
deps: ; ./get_deps.sh
clean: ; rm -rf build
.PHONY: all clean deps
