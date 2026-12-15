#!/usr/bin/env bash
# Start keyboard teleoperation (tools/teleop.py) over USART1.
# Usage: ./start.sh [/dev/PORT] [teleop.py options...]; the USB-UART adapter is found automatically.
#   ./start.sh                                   keyboard control (W/A/S/D/Q/E base, M arm, T/Y impeller on/off,
#                                                </> its PWM duty -/+5 %, 1/2 grail grippers, 3/4 grail lift up/down,
#                                                U/J gripper height, H cursor, K/L rack, P/O pumps, N/Z valves, 5 IMU,
#                                                6/7 magazine -/+ step, 8 its angle, 9 its torque off, 0 EMERGENCY STOP)
#                                                The mechanisms are driven by the debug commands 0x15..0x27.
#   ./start.sh --emergency-stop                  stop every mechanism and exit
#   ./start.sh --sequence get-wall               run BOARD_BOX_GRIPPER_GET_WALL and exit (answers after the sequence)
#   ./start.sh --sequence put-wall               run BOARD_BOX_GRIPPER_PUT_WALL and exit
#   ./start.sh --sequence build-door             run BOARD_BOX_GRIPPER_BUILD_DOOR and exit (up to a minute)
#   ./start.sh --box-state                       box gripper: upper limit switch, homed, height above the floor
#   ./start.sh --sequence home                   home the box gripper height by the upper limit switch
#   ./start.sh --sequence gun-fire               start BOARD_GUN_FIRE and exit; stop it with --emergency-stop or --impeller off
#   ./start.sh --impeller on                     one impeller command and exit (duty set in the firmware, 75 % after reset)
#   ./start.sh --impeller on --impeller-duty 60  duty 60 % on PWM8
#   ./start.sh --impeller off
#   ./start.sh --impeller status                 state and duty read from the board
#   ./start.sh --impeller-duty 60                set the duty only, the impeller is not turned on or off
#   ./start.sh --pump-mask 7 --valve-mask 0      leave exactly these pumps / valves on and exit
#   ./start.sh --magazine 150                    one magazine command and exit: turn to 150 deg (0..300), answers after the move
#   ./start.sh --magazine status                 magazine angle read from the Dynamixel
#   ./start.sh --magazine release                magazine torque off
#   ./start.sh --magazine-step 20                keyboard control with 6/7 turning the magazine by 20 deg
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV="$ROOT/.venv"
PYTHON="$VENV/bin/python3"
TELEOP="$ROOT/tools/teleop.py"

if [[ ! -x "$PYTHON" ]]; then
    echo "Создаю venv в $VENV"
    python3 -m venv "$VENV"
fi

if ! "$PYTHON" -c 'import serial' 2>/dev/null; then
    echo "Устанавливаю pyserial"
    "$PYTHON" -m pip install --quiet --disable-pip-version-check pyserial
fi

# macOS ships bash 3.2, where an empty "$@" is an unbound variable under set -u.
if [[ $# -gt 0 && "$1" == /dev/* ]]; then
    PORT="$1"
    shift
    exec "$PYTHON" "$TELEOP" --port "$PORT" ${@+"$@"}
fi
# No port is needed for these modes, or it is already given with --port.
for arg in ${@+"$@"}; do
    case "$arg" in
        --list|--help|-h|--port|--port=*) exec "$PYTHON" "$TELEOP" "$@" ;;
    esac
done

PORTS=()
# On Linux /dev/serial/by-id names the same adapter as ttyUSB*, so prefer it to avoid duplicates.
for candidate in /dev/serial/by-id/*; do
    [[ -e "$candidate" ]] && PORTS+=("$candidate")
done
if [[ ${#PORTS[@]} -eq 0 ]]; then
    # USB-UART adapters show up as usbserial/usbmodem/wchusbserial (macOS) or ttyUSB/ttyACM (Linux)
    for candidate in /dev/cu.usbserial* /dev/cu.usbmodem* /dev/cu.wchusbserial* /dev/cu.SLAB_USBtoUART* /dev/ttyUSB* /dev/ttyACM*; do
        [[ -e "$candidate" ]] && PORTS+=("$candidate")
    done
fi
if [[ ${#PORTS[@]} -eq 0 ]]; then
    echo "USB-UART адаптер не найден. Доступные порты:" >&2
    "$PYTHON" "$TELEOP" --list >&2
    echo "Укажите порт явно: ./start.sh /dev/PORT" >&2
    exit 1
fi
if [[ ${#PORTS[@]} -gt 1 ]]; then
    echo "Найдено несколько портов: ${PORTS[*]}" >&2
    echo "Укажите порт явно: ./start.sh /dev/PORT" >&2
    exit 1
fi

echo "Порт: ${PORTS[0]}"
exec "$PYTHON" "$TELEOP" --port "${PORTS[0]}" ${@+"$@"}
