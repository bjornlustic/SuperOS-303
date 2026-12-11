# SuperOS-303 v1.5 (STM32G0B1RET6). make boot: SysEx bootloader (boot/boot.bin, 16 KB at 0x08000000).
# Toolchain: PlatformIO's Teensy ARM GCC (has newlib); Homebrew's arm-none-eabi-gcc has no libc headers.
TC ?= $(HOME)/.platformio/packages/toolchain-gccarmnoneeabi-teensy/bin/arm-none-eabi-
CC = $(TC)gcc
CFLAGS = -mcpu=cortex-m0plus -mthumb -Os -std=c99 -ffreestanding -Wall -Wextra -ffunction-sections -fdata-sections \
         -fno-tree-loop-distribute-patterns
BOOT_LD = -T boot/boot.ld -nostartfiles -nostdlib -Wl,--gc-sections -Wl,-Map=boot/boot.map -lgcc

all: boot app

# ---- app: SuperOS + D650C emulator (combined-norom) on the v1.5 board ----
VERSION ?= $(shell cat ../VERSION)
APP_DEFS = -DSUPEROS_VERSION='"$(VERSION)"' $(EXTRA_DEFS)
APP_INC = -Iapp -I.. -I../src -I../src/d650 -Ilib/MIDI
APP_FLAGS = -mcpu=cortex-m0plus -mthumb -Os -ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns \
            $(APP_DEFS) $(APP_INC) -Wall -Wno-unused-function -Wno-unused-variable
CXXFLAGS_APP = $(APP_FLAGS) -std=gnu++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit
APP_CXX = ../src/main.cpp ../src/midi.cpp ../src/combined.cpp ../src/d650/emu_avr.cpp \
          app/board.cpp app/nvstore.cpp
APP_C = ../src/d650/emu/d650_host.c ../src/d650/emu/emu_notes.c ../src/d650/emu/emu_sync.c ../src/d650/emu/ucom4.c \
        app/startup.c usb_midi.c
APP_OBJ = $(patsubst %,build/%.o,$(notdir $(APP_CXX) $(APP_C)))
vpath %.cpp ../src ../src/d650 app
vpath %.c ../src/d650/emu app .

app: app/app.bin

build/%.cpp.o: %.cpp $(wildcard ../src/*.h ../src/d650/*.h app/*.h lib/MIDI/*.h lib/MIDI/*.hpp)
	@mkdir -p build
	$(TC)g++ $(CXXFLAGS_APP) -c $< -o $@

build/%.c.o: %.c $(wildcard ../src/d650/emu/*.h app/*.h)
	@mkdir -p build
	$(CC) $(APP_FLAGS) -std=gnu11 -c $< -o $@

app/app.elf: $(APP_OBJ) app/app.ld
	$(TC)g++ -mcpu=cortex-m0plus -mthumb -T app/app.ld -nostartfiles --specs=nano.specs --specs=nosys.specs \
	  -Wl,--gc-sections -Wl,-Map=app/app.map $(APP_OBJ) -o $@
	$(TC)size $@

app/app.bin: app/app.elf
	$(TC)objcopy -O binary $< $@
	@test $$(stat -f %z $@) -le 126976 || (echo "app over 124 KB (web editor page guard)"; rm -f $@; false)

boot: boot/boot.bin

boot/boot.elf: boot/boot.c usb_midi.c usb_midi.h regs.h boot/boot.ld
	$(CC) $(CFLAGS) boot/boot.c usb_midi.c $(BOOT_LD) -o $@
	$(TC)size $@
	@test $$($(TC)size -A $@ | awk '/^\.(isr_vector|flashtext|data) /{s+=$$2} END{print s}') -le 16384 || (echo "bootloader over 16 KB"; rm -f $@; false)

boot/boot.bin: boot/boot.elf
	$(TC)objcopy -O binary -j .isr_vector -j .flashtext -j .data $< $@

clean:
	rm -rf build boot/boot.elf boot/boot.bin boot/boot.map app/app.elf app/app.bin app/app.map

.PHONY: all boot app clean
