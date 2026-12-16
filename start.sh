#!/usr/bin/env bash
# Start keyboard teleoperation (tools/teleop.py) over USART1.
# Usage: ./start.sh [/dev/PORT] [teleop.py options...]; the USB-UART adapter is found automatically.
#   ./start.sh                                   keyboard control (W/A/S/D/Q/E base, M arm, T/Y impeller on/off,
#                                                </> its PWM duty -/+5 %, 1/2 grail grippers, 3/4 grail lift up/down,
#                                                U/J gripper height, H cursor, K/L rack, P/O pumps, N/Z valves, 5 IMU,
#                                                6/7 magazine -/+ step, 8 its angle, 9 its PWM off, 0 EMERGENCY STOP)
#                                                The mechanisms are driven by the debug commands 0x17..0x2B.
#   ./start.sh --emergency-stop                  stop every mechanism and exit
#   ./start.sh --sequence get-wall               run BOARD_BOX_GRIPPER_GET_WALL and exit (answers after the sequence)
#   ./start.sh --sequence put-wall               run BOARD_BOX_GRIPPER_PUT_WALL and exit
#   ./start.sh --sequence build-door             run BOARD_BOX_GRIPPER_BUILD_DOOR and exit (up to a minute)
#   ./start.sh --rotate 1                        box gripper horizontal (0 - vertical), prints the cursor angle after it
#   ./start.sh --cursor status                   cursor angle (Dynamixel ID 13); --cursor 175 - turn it to 175 deg
#   ./start.sh --cursor watch                    cursor angle 5 times a second; turn it by hand after --emergency-stop
#   ./start.sh --switches                        all four limit switches: pressed / released, homed (read even when disabled)
#   ./start.sh --switches watch                  the same 5 times a second, press them by hand; Ctrl+C - exit
#   ./start.sh --box-state                       box gripper: upper limit switch, homed, height above the floor
#   ./start.sh --sequence home                   home the box gripper height by the upper limit switch
#   ./start.sh --sequence place-grail            run BOARD_GRAIL_GRIPPER_PLACE_GRAIL and exit (up to a minute)
#   ./start.sh --sequence gun-fire               start BOARD_GUN_FIRE and exit; stop it with --emergency-stop or --impeller off
#   ./start.sh --impeller on                     one impeller command and exit (duty set in the firmware, 75 % after reset)
#   ./start.sh --impeller on --impeller-duty 60  duty 60 % on PWM8
#   ./start.sh --impeller off
#   ./start.sh --impeller status                 state and duty read from the board
#   ./start.sh --impeller-duty 60                set the duty only, the impeller is not turned on or off
#   ./start.sh --pump-mask 7 --valve-mask 0      leave exactly these pumps / valve outputs on and exit (valve output on = closed)
#   ./start.sh --magazine 150                    one magazine servo (PWM4) command and exit: turn to 150 deg (0..180)
#   ./start.sh --magazine status                 the last magazine angle sent (the servo has no feedback)
#   ./start.sh --magazine release                magazine PWM off: the servo does not hold
#   ./start.sh --magazine-step 20                keyboard control with 6/7 turning the magazine by 20 deg
set -euo pipefail

source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/serial_env.sh"
TELEOP="$ROOT/tools/teleop.py"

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

find_port
exec "$PYTHON" "$TELEOP" --port "$PORT" ${@+"$@"}
