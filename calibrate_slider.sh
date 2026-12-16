#!/usr/bin/env bash
# Slider (box gripper rack) calibration from the keyboard (tools/calibrate_slider.py) over USART1.
# Usage: ./calibrate_slider.sh [/dev/PORT] [--jog 4] [--big-jog 20]; the USB-UART adapter is found automatically.
#   a / d - slowly left / right by a small step, A / D - by a big one (Dynamixel degrees)
#   l - the angle here is the left end, r - the right end: the middle between them is the slider position 0
#   m - to the middle, s - state, x - exit (prints RACK_LEFT_ANGLE / RACK_RIGHT_ANGLE for the firmware)
set -euo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/serial_env.sh"
TOOL="$ROOT/tools/calibrate_slider.py"

if [[ $# -gt 0 && "$1" == /dev/* ]]; then
    PORT="$1"
    shift
    exec "$PYTHON" "$TOOL" --port "$PORT" ${@+"$@"}
fi
# macOS ships bash 3.2, where an empty "$@" is an unbound variable under set -u.
for arg in ${@+"$@"}; do
    case "$arg" in
        --help|-h|--port|--port=*) exec "$PYTHON" "$TOOL" "$@" ;;
    esac
done

find_port
exec "$PYTHON" "$TOOL" --port "$PORT" ${@+"$@"}
