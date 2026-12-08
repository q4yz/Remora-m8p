#!/bin/sh
# PC test of heater.comp: its FUNCTION body, compiled against plain
# variables for its pins, against a simulated heater block.
# Linux / WSL with gcc:  sh LinuxCNC/Components/Heater/test/run.sh
cd "$(dirname "$0")"
B=$(mktemp -d)
awk 'f { print } /^FUNCTION\(_\) \{/ { f = 1 }' ../heater.comp > "$B"/body.inc
gcc -std=c99 -O1 -g -Wall -Wno-unused-variable -I"$B" test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
