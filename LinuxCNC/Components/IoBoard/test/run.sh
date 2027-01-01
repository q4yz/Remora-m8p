#!/bin/sh
# PC tests of the io-board component. Linux / WSL with gcc and g++:
#   sh LinuxCNC/Components/IoBoard/test/run.sh
# 1. the core against its simulator, 2. the core and the program against the
# firmware's node logic (node_test.cpp)
cd "$(dirname "$0")"
B=$(mktemp -d)
S=../../../../Firmware/FirmwareSource/Remora-OS6
D=$S/drivers/can
T=../../../../Firmware/Tests/can/stubs
C="gcc -std=c99 -O1 -g -Wall -Wextra -I.. -I$D"
fail() { rm -rf "$B"; echo "ALL: FAILED"; exit 1; }

$C ../io_board_core.c ../io_board_sim.c test.c -lm -o "$B"/test || fail
$C -c ../io_board_core.c -o "$B"/core.o && $C -c ../io_board_sim.c -o "$B"/sim.o || fail
# as install_hal_components.sh builds it, with a stand-in for hal.h
gcc -std=gnu99 -DULAPI -O2 -Wall -Wextra -Istubs -I.. -Dmain=io_board_main -c program.c -o "$B"/program.o || fail
g++ -std=c++14 -O2 -g -Wall -Wextra -DREMORA_GIT_COMMIT=0x1a2b3c4du -I. -I.. -I$T -I$D -I$S -include vector \
    node_test.cpp $D/CanNode.cpp $D/CanNodeConfig.cpp $D/NodeTmc2209.cpp $D/NodeAdxl345.cpp $T/canNodeIoSim.cpp \
    "$B"/core.o "$B"/sim.o "$B"/program.o -pthread -o "$B"/node_test || fail

r=0
"$B"/test || r=1
"$B"/node_test "$B" || r=1
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
