#!/bin/bash
# Build every maintained firmware target and refresh Firmware/FirmwareBin, so the committed
# binaries always match the source. Run it before committing a change to shared code.
#
#   bash Firmware/build.sh            build all, copy the binaries
#   bash Firmware/build.sh MANTA8     only the target named MANTA8 (names in TARGETS below)
#   bash Firmware/build.sh --check    build all, copy nothing (compile check)
#   bash Firmware/build.sh --out DIR  also put every binary in DIR as <name>.bin (CI artifacts)
#
# Needs the mbed CLI (mbed-cli 1) and the GNU Arm toolchain on the PATH.

copy=1
filter=""
out=""
while [ $# -gt 0 ]; do
    case "$1" in
        --check) copy=0 ;;
        --out) shift; mkdir -p "$1" && out=$(cd "$1" && pwd) ;;
        *) filter="$1" ;;
    esac
    shift
done

cd "$(dirname "$0")/FirmwareSource/Remora-OS6" || exit 1
BIN=../../FirmwareBin

# name | mbed target | extra mbed options | build folder | FirmwareBin folder ("-": compile check only)
TARGETS=(
    "MANTA8|MANTA8||BUILD/MANTA8/GCC_ARM-RELEASE|STM32G0B1/BTT_MANTA_M8P"
    "MANTA8_DEBUG|MANTA8|-D REMORA_DEBUG=1|BUILD/MANTA8_DEBUG|STM32G0B1/BTT_MANTA_M8P_DEBUG"
    "EBB42|EBB42||BUILD/EBB42|STM32G0B1/BTT_EBB42"
    "EBB_SB2209|EBB_SB2209||BUILD/EBB_SB2209|STM32G0B1/BTT_EBB_SB2209"
    # USB serial test for EBB42 / SB2209 (TARGET_EBB42/serialTestMain.cpp), runs on both boards
    "EBB_SERIAL_TEST|EBB_SB2209|-D NODE_SERIAL_TEST=1|BUILD/EBB_SERIAL_TEST|STM32G0B1/BTT_EBB_SERIAL_TEST"
    # BTT Octopus / Octopus Pro: F446 (also the Octopus Pro F446) and F429. The upstream Remora
    # binaries stay in STM32F446/BTT_446 and STM32F429/BTT_429
    "OCTOPUS_446|OCTOPUS_446||BUILD/OCTOPUS_446/GCC_ARM-RELEASE|STM32F446/BTT_OCTOPUS_446"
    "OCTOPUS_446_DEBUG|OCTOPUS_446|-D REMORA_DEBUG=1|BUILD/OCTOPUS_446_DEBUG|STM32F446/BTT_OCTOPUS_446_DEBUG"
    "OCTOPUS_429|OCTOPUS_429||BUILD/OCTOPUS_429/GCC_ARM-RELEASE|STM32F429/BTT_OCTOPUS_429"
    # BTT Manta M8P V2.0: STM32H723ZET6
    "MANTA8_V2|MANTA8_V2||BUILD/MANTA8_V2/GCC_ARM-RELEASE|STM32H723/BTT_MANTA_M8P_V2"
    "MANTA8_V2_DEBUG|MANTA8_V2|-D REMORA_DEBUG=1|BUILD/MANTA8_V2_DEBUG|STM32H723/BTT_MANTA_M8P_V2_DEBUG"
    # the same board with the SPI link on its "SPI" header (SPI3, CS PA15) instead of EXP2
    "MANTA8_V2_SPI_HEADER|MANTA8_V2|-D BOARD_LINK_SPI_HEADER=1|BUILD/MANTA8_V2_SPI_HEADER|STM32H723/BTT_MANTA_M8P_V2_SPI_HEADER"
    "MANTA8_V2_SPI_HEADER_DEBUG|MANTA8_V2|-D BOARD_LINK_SPI_HEADER=1 -D REMORA_DEBUG=1|BUILD/MANTA8_V2_SPI_HEADER_DEBUG|STM32H723/BTT_MANTA_M8P_V2_SPI_HEADER_DEBUG"
    # Serial IO nodes: driven by the host's io-board component over a UART (e.g. a filament
    # changer). Creality V4.3.1 (STM32F103RE, Ender-3 V2 Neo) is only built as one
    "CREALITY_V431_IO_BOARD|CREALITY_V431||BUILD/CREALITY_V431_IO_BOARD|STM32F103/CREALITY_V431_IO_BOARD"
    "MANTA8_IO_BOARD|MANTA8|-D REMORA_SERIAL_NODE=1|BUILD/MANTA8_IO_BOARD|STM32G0B1/BTT_MANTA_M8P_IO_BOARD"
    "MANTA8_V2_IO_BOARD|MANTA8_V2|-D REMORA_SERIAL_NODE=1|BUILD/MANTA8_V2_IO_BOARD|STM32H723/BTT_MANTA_M8P_V2_IO_BOARD"
    "OCTOPUS_446_IO_BOARD|OCTOPUS_446|-D REMORA_SERIAL_NODE=1|BUILD/OCTOPUS_446_IO_BOARD|STM32F446/BTT_OCTOPUS_446_IO_BOARD"
    "OCTOPUS_429_IO_BOARD|OCTOPUS_429|-D REMORA_SERIAL_NODE=1|BUILD/OCTOPUS_429_IO_BOARD|STM32F429/BTT_OCTOPUS_429_IO_BOARD"
)

# the serial nodes report the commit they were built from (CFG_INFO): the last one that changed the
# firmware's source, so that committing the binaries does not make them out of date
src=(. ":(exclude)mbed-os")
commit=$(git log -1 --format=%H -- "${src[@]}" 2>/dev/null | cut -c1-8)
dirty=0
[ -n "$(git status --porcelain --ignore-submodules=all -- "${src[@]}" 2>/dev/null)" ] && dirty=1

failed=()
for t in "${TARGETS[@]}"; do
    IFS='|' read -r name target opts build dest <<< "$t"
    [ -n "$filter" ] && [ "$name" != "$filter" ] && continue
    built=$((built + 1))

    echo "== $name"
    case "$name" in
        *_IO_BOARD)
            opts="$opts -D REMORA_GIT_COMMIT=0x${commit:-0}u -D REMORA_GIT_DIRTY=$dirty"
            echo "   commit ${commit:-unknown}$([ $dirty = 1 ] && echo ', changed files')" ;;
    esac
    log=$(mktemp)
    # --build only for folders that are not the mbed default
    buildopt=""
    [[ "$build" != "BUILD/$target/GCC_ARM-RELEASE" ]] && buildopt="--build $build"
    # shellcheck disable=SC2086
    if mbed compile -m "$target" -t GCC_ARM --profile release $opts $buildopt > "$log" 2>&1 && [ -f "$build/firmware.bin" ]; then
        grep -E "^(Total|Image)" "$log" | tail -2
        if [ "$copy" = 1 ] && [ "$dest" != "-" ]; then
            mkdir -p "$BIN/$dest"
            cp "$build/firmware.bin" "$BIN/$dest/firmware.bin"
            echo "   -> FirmwareBin/$dest/firmware.bin"
        fi
        [ -n "$out" ] && cp "$build/firmware.bin" "$out/$name.bin"
    else
        # compiler errors, else the end of the log (an mbed CLI or Python error has no "error:")
        if grep -qE "\[Error\]|error:|undefined reference" "$log"; then
            grep -E "\[Error\]|error:|undefined reference" "$log" | head -20
        else
            tail -30 "$log"
        fi
        failed+=("$name")
    fi
    rm -f "$log"
done

# the 8-bit boards: their own firmware with avr-gcc and make (no mbed); skipped without avr-gcc
if [ -z "$filter" ] || [ "$filter" = "CREALITY_V1_1" ]; then
    built=$((built + 1))
    echo "== CREALITY_V1_1"
    if ! command -v avr-gcc > /dev/null 2>&1; then
        echo "   skipped: no avr-gcc (Linux / WSL: apt install gcc-avr avr-libc)"
    elif make -s -C ../Remora-AVR > /tmp/remora-avr.log 2>&1; then
        grep -E "Program|Data" /tmp/remora-avr.log | head -2
        if [ "$copy" = 1 ]; then
            mkdir -p "$BIN/ATmega1284P/CREALITY_V1_1"
            cp ../Remora-AVR/BUILD/firmware.hex "$BIN/ATmega1284P/CREALITY_V1_1/firmware.hex"
            echo "   -> FirmwareBin/ATmega1284P/CREALITY_V1_1/firmware.hex"
        fi
        [ -n "$out" ] && cp ../Remora-AVR/BUILD/firmware.hex "$out/CREALITY_V1_1.hex"
    else
        grep -E "error|Error" /tmp/remora-avr.log | head -10
        failed+=("CREALITY_V1_1")
    fi
fi

if [ "${built:-0}" = 0 ]; then
    echo "no target named '$filter'"
    exit 1
fi
if [ ${#failed[@]} -gt 0 ]; then
    echo "FAILED: ${failed[*]}"
    exit 1
fi
echo "ALL BUILT"
