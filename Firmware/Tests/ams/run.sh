#!/bin/sh
# PC test of the AMS node (ams/AmsCore.cpp, AMS_PROTOCOL.md) on simulated pins.
# Linux / WSL with g++:  sh Firmware/Tests/ams/run.sh
cd "$(dirname "$0")"
S=../../FirmwareSource/Remora-OS6/ams
B=$(mktemp -d)
g++ -std=c++14 -O1 -g -Wall -Wextra -I$S test.cpp $S/AmsCore.cpp -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
