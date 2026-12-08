#!/bin/sh
# PC test of the Remora UART link and the AVR step generator math (Firmware/FirmwareSource/Remora-AVR).
# Linux / WSL with gcc:  sh Firmware/Tests/avr/run.sh
cd "$(dirname "$0")"
S=../../FirmwareSource/Remora-AVR
B=$(mktemp -d)
r=0
# the component keeps a copy of the frame header: it must be the same file
cmp -s $S/remoraUart.h ../../../LinuxCNC/Components/Remora-uart/remoraUart.h || {
    echo "FAIL LinuxCNC/Components/Remora-uart/remoraUart.h differs from $S/remoraUart.h"; r=1; }
gcc -std=gnu11 -O1 -g -Wall -Wextra -Werror -I$S test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
for s in crc frames parser count24 dds thermistor; do "$B"/test $s || r=1; done
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
