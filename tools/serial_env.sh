# Sourced by start.sh and test_complex_cmds.sh: the venv with pyserial and the USB-UART port autodetection.
# Sets ROOT, PYTHON; find_port sets PORT or exits with the list of ports.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="$ROOT/.venv"
PYTHON="$VENV/bin/python3"

if [[ ! -x "$PYTHON" ]]; then
    echo "Создаю venv в $VENV"
    python3 -m venv "$VENV"
fi

if ! "$PYTHON" -c 'import serial' 2>/dev/null; then
    echo "Устанавливаю pyserial"
    "$PYTHON" -m pip install --quiet --disable-pip-version-check pyserial
fi

find_port() {
    local ports=() candidate
    # On Linux /dev/serial/by-id names the same adapter as ttyUSB*, so prefer it to avoid duplicates.
    for candidate in /dev/serial/by-id/*; do
        [[ -e "$candidate" ]] && ports+=("$candidate")
    done
    if [[ ${#ports[@]} -eq 0 ]]; then
        # USB-UART adapters show up as usbserial/usbmodem/wchusbserial (macOS) or ttyUSB/ttyACM (Linux)
        for candidate in /dev/cu.usbserial* /dev/cu.usbmodem* /dev/cu.wchusbserial* /dev/cu.SLAB_USBtoUART* /dev/ttyUSB* /dev/ttyACM*; do
            [[ -e "$candidate" ]] && ports+=("$candidate")
        done
    fi
    if [[ ${#ports[@]} -eq 0 ]]; then
        echo "USB-UART адаптер не найден. Доступные порты:" >&2
        "$PYTHON" -m serial.tools.list_ports -v >&2 || true
        echo "Укажите порт явно: $0 /dev/PORT" >&2
        exit 1
    fi
    if [[ ${#ports[@]} -gt 1 ]]; then
        echo "Найдено несколько портов: ${ports[*]}" >&2
        echo "Укажите порт явно: $0 /dev/PORT" >&2
        exit 1
    fi
    PORT="${ports[0]}"
    echo "Порт: $PORT"
}
