# NUCLEO-F103RB LiFi 송신기 (FreeRTOS 10.3.1, newlib 없이 freestanding)
#   make              -> build/lifi_nucleo.elf/.bin (뮤텍스 버전)
#   make LOCK_BINSEM=1 -> 통계 잠금을 이진 세마포어로 (M1 우선순위 역전 실험)
#   make flash        -> ST-LINK로 기록 (st-flash 또는 openocd)
PREFIX ?= arm-none-eabi-
CC := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE := $(PREFIX)size

LOCK_BINSEM ?= 0
BUILD := build$(if $(filter 1,$(LOCK_BINSEM)),_binsem,)
TARGET := $(BUILD)/lifi_nucleo

FR := third_party/FreeRTOS
SRCS := src/main.c src/board.c src/startup.c ../common/lifi_proto.c \
        $(FR)/tasks.c $(FR)/queue.c $(FR)/list.c $(FR)/timers.c \
        $(FR)/event_groups.c $(FR)/stream_buffer.c \
        $(FR)/portable/GCC/ARM_CM3/port.c $(FR)/portable/MemMang/heap_4.c

INC := -Isrc -Isrc/libc -I../common -I$(FR)/include -I$(FR)/portable/GCC/ARM_CM3 \
       -Ithird_party/CMSIS/Include -Ithird_party/CMSIS/Device

CFLAGS := -mcpu=cortex-m3 -mthumb -Os -g -std=gnu11 -ffreestanding -fno-builtin-printf \
          -ffunction-sections -fdata-sections -Wall -Wextra -Wno-unused-parameter \
          -DSTM32F103xB -DLOCK_BINSEM=$(LOCK_BINSEM) $(INC)
LDFLAGS := -mcpu=cortex-m3 -mthumb -nostdlib -nostartfiles -Tsrc/linker.ld \
           -Wl,--gc-sections -Wl,-Map=$(TARGET).map

OBJS := $(patsubst %.c,$(BUILD)/obj/%.o,$(subst ../,up/,$(SRCS)))

all: $(TARGET).bin

$(BUILD)/obj/up/%.o: ../%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/obj/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET).elf: $(OBJS) src/linker.ld
	$(CC) $(LDFLAGS) $(OBJS) -lgcc -o $@
	$(SIZE) $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

flash: $(TARGET).bin
	./flash.sh $(TARGET).bin

clean:
	rm -rf build build_binsem

.PHONY: all flash clean
