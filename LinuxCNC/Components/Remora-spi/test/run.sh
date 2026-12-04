#!/bin/sh
# PC test of remora-spi.c: CRC-8 framing, spi_read/spi_write/dead_reckon,
# update_freq control loop and closed-loop pgain stability.
# Linux / WSL with gcc:  sh LinuxCNC/Components/Remora-spi/test/run.sh
cd "$(dirname "$0")"
B=$(mktemp -d)
gcc -std=c99 -O1 -g -Wall -Wextra -Wno-unused-variable -Wno-unused-function \
    -DUNIT_TEST -I.. test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
