#!/bin/sh
# Build and upload a Paparazzi aircraft from this tree, on the host,
# using the STM32 ROM serial bootloader (FLASH_MODE=SERIAL_MATEK).
#
# Usage: ./upload.sh <AIRCRAFT> [serial port]
#   e.g. ./upload.sh Rover_Tana
#        ./upload.sh Rover_Tana /dev/ttyUSB0
#
# Before running: hold BOOT on the Matek while powering it.

if [ -z "$1" ]; then
    echo "Usage: $0 <AIRCRAFT> [serial port, default /dev/ttyACM0]" >&2
    exit 1
fi
AIRCRAFT=$1
PORT=${2:-/dev/ttyACM0}

if [ ! -e "$PORT" ]; then
    echo "$PORT not found. Is the adapter plugged in?" >&2
    exit 1
fi
if [ ! -r "$PORT" ] || [ ! -w "$PORT" ]; then
    echo "No permission on $PORT. Run: sudo usermod -aG dialout \$USER (then log in again)" >&2
    exit 1
fi

# Run from the tree root, wherever the script is called from
cd "$(dirname "$0")" || exit 1

exec make -f Makefile.ac AIRCRAFT="$AIRCRAFT" ap.upload \
    FLASH_MODE=SERIAL_MATEK SERIAL_PORT="$PORT"
