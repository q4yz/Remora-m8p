# Remora for the Creality v1.1.x (ATmega1284P, 16 MHz): avr-gcc, avr-libc, avrdude
#
#   make                  BUILD/firmware.hex
#   make flash PORT=/dev/ttyUSB0      over USB, with a bootloader (Optiboot / MightyCore, 115200 baud)
#   make flash-isp        with a USBasp on the 6 pin ISP header (no bootloader needed)
#   make size

MCU      = atmega1284p
F_CPU    = 16000000UL
PORT    ?= /dev/ttyUSB0
BAUD    ?= 115200

CC       = avr-gcc
OBJCOPY  = avr-objcopy
SIZE     = avr-size

SRC      = main.c uart.c stepgen.c io.c
BUILD    = BUILD
OBJ      = $(SRC:%.c=$(BUILD)/%.o)

CFLAGS   = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Os -std=gnu11 -Wall -Wextra -Werror \
           -ffunction-sections -fdata-sections -fshort-enums -MMD -MP
LDFLAGS  = -mmcu=$(MCU) -Wl,--gc-sections

all: $(BUILD)/firmware.hex size

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/firmware.elf: $(OBJ)
	$(CC) $(LDFLAGS) $^ -o $@

$(BUILD)/firmware.hex: $(BUILD)/firmware.elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

$(BUILD):
	mkdir -p $(BUILD)

size: $(BUILD)/firmware.elf
	$(SIZE) --format=avr --mcu=$(MCU) $< 2>/dev/null || $(SIZE) $<

flash: $(BUILD)/firmware.hex
	avrdude -p m1284p -c arduino -P $(PORT) -b $(BAUD) -D -U flash:w:$<:i

flash-isp: $(BUILD)/firmware.hex
	avrdude -p m1284p -c usbasp -U flash:w:$<:i

clean:
	rm -rf $(BUILD)

.PHONY: all size flash flash-isp clean

-include $(OBJ:.o=.d)
