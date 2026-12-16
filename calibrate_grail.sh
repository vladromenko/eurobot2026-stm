#!/usr/bin/env bash
# Grail servo calibration from the keyboard (tools/calibrate_grail.py) over USART1.
# Usage: ./calibrate_grail.sh [/dev/PORT] [--jog 2] [--big-jog 10]; the USB-UART adapter is found automatically.
#   1 / 2 / 3 - pick / table / servo lift, a / d - angle -/+ a small step, A / D - a big one
#   g - type an angle and Enter, s - the angles of all three
#   x - exit (prints the last angles for grail_gripper_task.c); --scan only checks the PCA9685 on its I2C bus
set -euo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/serial_env.sh"
TOOL="$ROOT/tools/calibrate_grail.py"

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
