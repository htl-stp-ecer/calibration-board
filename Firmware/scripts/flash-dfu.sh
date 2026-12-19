#!/usr/bin/env bash
# Build (if needed) then flash + verify + start over the board's USB port,
# using the STM32 ROM bootloader. No ST-LINK needed, but the board must be in
# DFU mode first (reset with BOOT0 high; lsusb shows 0483:df11).
# Usage: flash-dfu.sh [Debug|Release]   (default: Debug)
source "$(dirname "$(readlink -f "$0")")/_common.sh"
[[ $# -ge 1 ]] && BUILD_TYPE="$1" && BUILD_DIR="$FIRMWARE_DIR/build/$BUILD_TYPE" && ELF="$BUILD_DIR/Firmware.elf"

"$SCRIPT_DIR/build.sh" "$BUILD_TYPE"

if ! lsusb -d 0483:df11 >/dev/null; then
    echo "No STM32 in DFU mode found (0483:df11)." >&2
    exit 1
fi

echo ">>> Flashing $ELF via USB DFU"
"$PROG_CLI" -c port=USB1 -w "$ELF" -v --start 2>&1 | filter_st_output
