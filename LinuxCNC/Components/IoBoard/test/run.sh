#!/bin/sh
# PC test of the C io-board component core + SLIP/CRC8 protocol simulator.
# Linux / WSL with gcc:  sh LinuxCNC/Components/IoBoard/test/run.sh
cd "$(dirname "$0")"
B=$(mktemp -d)
gcc -std=c99 -O1 -g -Wall -Wextra \
    -I.. -I../../../../Firmware/FirmwareSource/Remora-OS6/drivers/can \
    ../io_board_core.c ../io_board_sim.c test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
