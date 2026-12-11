#!/usr/bin/env bash
# SSH keyboard control; --bench opens single-device tests/diagnostics.
# Run on the computer physically connected to USART1. No browser/server required.
# SSH example: ./start.sh /dev/ttyUSB0
# UI only, without hardware: ./start.sh --simulate
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PYTHON="$ROOT/.venv/bin/python3"
if [[ ! -x "$PYTHON" ]]; then
    python3 -m venv "$ROOT/.venv"
fi
if [[ " ${*} " != *" --simulate "* && " ${*} " != *" --help "* ]]; then
    if ! "$PYTHON" -c 'import serial' 2>/dev/null; then
        "$PYTHON" -m pip install --disable-pip-version-check pyserial
    fi
fi
if [[ $# -gt 0 && "$1" == /dev/* ]]; then
    PORT="$1"
    shift
    exec "$PYTHON" "$ROOT/tools/bench_console.py" --port "$PORT" "$@"
fi
exec "$PYTHON" "$ROOT/tools/bench_console.py" "$@"
