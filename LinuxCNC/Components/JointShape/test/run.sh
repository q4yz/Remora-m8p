#!/bin/sh
# PC test of jointshape.comp: its C part (helpers and FUNCTION), compiled
# against plain variables for its pins, in a loop that plays LinuxCNC.
# Linux / WSL with gcc:  sh LinuxCNC/Components/JointShape/test/run.sh
cd "$(dirname "$0")"
B=$(mktemp -d)
# everything after the ";;" line: the helpers and the function
awk 'f { print } /^;;$/ { f = 1 }' ../jointshape.comp > "$B"/body.inc
printf '#include <math.h>\n' > "$B"/rtapi_math.h
gcc -std=c99 -O1 -g -Wall -Wno-unused-variable -Wno-unused-function -I"$B" test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
