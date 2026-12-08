#!/bin/sh
# PC test of bedmesh.comp: its C part (helpers and FUNCTION), compiled
# against plain variables for its pins, against a nozzle moving at print speed.
# Linux / WSL with gcc:  sh LinuxCNC/Components/BedMesh/test/run.sh
cd "$(dirname "$0")"
B=$(mktemp -d)
awk 'f { print } /^;;$/ { f = 1 }' ../bedmesh.comp > "$B"/body.inc
gcc -std=c99 -O1 -g -Wall -Wno-unused-variable -Wno-unused-function -I"$B" test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
