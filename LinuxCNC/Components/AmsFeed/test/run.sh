#!/bin/sh
# PC test of ams_feed.comp: high-water feed-forward, buffer trim, ratio
# adaptation, and buffer-limit pause.
# Linux / WSL with gcc:  sh LinuxCNC/Components/AmsFeed/test/run.sh
cd "$(dirname "$0")"
B=$(mktemp -d)
awk 'f { print } /^FUNCTION\(_\) \{/ { f = 1 }' ../ams_feed.comp > "$B"/body.inc
gcc -std=c99 -O1 -g -Wall -Wno-unused-variable -I"$B" test.c -lm -o "$B"/test || { rm -rf "$B"; exit 1; }
"$B"/test; r=$?
rm -rf "$B"
echo "ALL: $([ $r = 0 ] && echo PASSED || echo FAILED)"
exit $r
