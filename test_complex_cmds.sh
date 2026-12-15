#!/usr/bin/env bash
# Test the main API commands (tools/complex_cmds.py) on the board over USART1, one by one or as a chain.
# Usage: ./test_complex_cmds.sh [/dev/PORT] COMMAND [ARG] [COMMAND [ARG] ...]; the USB-UART adapter is found automatically.
# The chain stops at the first failed command.
#   ./test_complex_cmds.sh                          list of the commands
#   ./test_complex_cmds.sh state                    upper limit switch, homed, gripper height
#   ./test_complex_cmds.sh home                     home the box gripper height by the upper limit switch
#   ./test_complex_cmds.sh up rotate 0 rotate 1 down
#   ./test_complex_cmds.sh pumps-on 7 wait 3 pumps-off 7
#   ./test_complex_cmds.sh coord get-wall coord     odometry before and after GET_WALL
#   ./test_complex_cmds.sh put-wall
#   ./test_complex_cmds.sh build-door
#   ./test_complex_cmds.sh gun-fire wait 5 stop     fire for 5 s, then the emergency stop
#   ./test_complex_cmds.sh coord wall-get coord     wall gripper: open, 2 cm forward, close
#   ./test_complex_cmds.sh place-grail wall-put     stubs: answer 0
#   ./test_complex_cmds.sh imu
#   ./test_complex_cmds.sh stop                     EMERGENCY STOP
set -euo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/serial_env.sh"
TOOL="$ROOT/tools/complex_cmds.py"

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
if [[ $# -eq 0 ]]; then
    exec "$PYTHON" "$TOOL"
fi

find_port
exec "$PYTHON" "$TOOL" --port "$PORT" "$@"
