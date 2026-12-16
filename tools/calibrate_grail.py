#!/usr/bin/env python3
"""Grail servo calibration from the keyboard over USART1 (BOARD_GRAIL_SERVO_SET_ANGLE).

Pick a servo (1 pick, 2 table, 3 servo lift), turn it with a/d (A/D - a big step) and note the angles of its
positions; the servo lift turns here without its limits. At the exit the last angles of the three servos are
printed. The angles go into Core/OS_Tasks/grail_gripper_task.c: GRAIL_PICK_CLOSED / OPEN_ANGLE,
GRAIL_TABLE_AWAY / UNDER_ANGLE, SERVO_LIFT_BOTTOM / TOP_ANGLE.

Usage: tools/calibrate_grail.py --port /dev/PORT [--jog 2] [--big-jog 10] [--scan]
--scan only checks the PCA9685 expansion board on its I2C bus (BOARD_PCA9685_SCAN) and exits.
"""
import argparse
import select
import struct
import sys
import termios
import tty

from teleop import Robot

BOARD_GRAIL_SERVO_SET_ANGLE = 0x30
BOARD_PCA9685_SCAN = 0x31
PCA9685_ADDR = 0x40        # GRAIL_PCA9685_ADDR in robot_gpio_defines.h
I2C_ERRORS = {0: 'ok', -1: 'неверный параметр', -2: 'таймаут', -3: 'нет ответа (NACK)', -4: 'ошибка шины',
              -5: 'потеря арбитража', -6: 'переполнение'}
SERVO_MAX_ANGLE = 255        # one byte; the firmware takes any angle, the pulse grows past 180 deg
SERVO_TIMEOUT = 3.0         # the firmware answers 0.5 s after the angle is sent
SERVOS = ('pick (захват)', 'table (столик)', 'servo lift (подъём)')

KEYS = '''Клавиши:
  1 / 2 / 3  выбрать серву: pick / table / servo lift
  a / d      угол − / + малый шаг            A / D   большой шаг
  g          ввести угол и Enter: например g 90 Enter
  s          углы всех серв                   ?       подсказка
  x, q, Esc  выход'''


class GrailServos:
    def __init__(self, robot):
        self.robot = robot

    def request(self, payload=b''):
        saved, self.robot.timeout = self.robot.timeout, SERVO_TIMEOUT
        try:
            data = self.robot.request(BOARD_GRAIL_SERVO_SET_ANGLE, payload)
        finally:
            self.robot.timeout = saved
        if len(data) != 4:
            raise RuntimeError(f'длина ответа {len(data)} вместо 4 (старая прошивка?)')
        return data[0], list(data[1:4])

    def angles(self):
        return self.request()[1]

    def set(self, servo, angle):
        status, angles = self.request(bytes([servo, angle]))
        if not status:
            raise RuntimeError('серва не повернулась (занят PLACE_GRAIL?)')
        return angles


def scan(robot):
    """BOARD_PCA9685_SCAN: the PCA9685 init status and the addresses that answer on its bus."""
    saved, robot.timeout = robot.timeout, SERVO_TIMEOUT
    try:
        data = robot.request(BOARD_PCA9685_SCAN)
    finally:
        robot.timeout = saved
    if len(data) < 2 or len(data) != 2 + data[1]:
        raise RuntimeError(f'ответ на сканирование I2C длиной {len(data)} (старая прошивка?)')
    status = struct.unpack('<b', data[:1])[0]
    found = list(data[2:])
    print('I2C (сейчас I2C1): ' + (', '.join(f'0x{a:02X}' for a in found) if found else 'никто не ответил'), flush=True)
    text = I2C_ERRORS.get(status, '?')
    if status == 0:
        print(f'PCA9685 0x{PCA9685_ADDR:02X}: инициализирована, 50 Гц', flush=True)
    else:
        print(f'PCA9685 0x{PCA9685_ADDR:02X}: НЕ ОТВЕЧАЕТ, код {status} ({text}). Проверь питание VCC платы '
              f'расширения, SCL - PB8, SDA - PB9 (I2C1; на I2C2 - PB10 / PB11), общую землю и адрес (перемычки A0..A5)', flush=True)
    return status == 0


def describe(selected, angles):
    return '   '.join(f'{"[" if i == selected else " "}{name} {angles[i]:3d}°{"]" if i == selected else " "}'
                       for i, name in enumerate(SERVOS))


def read_angle():
    """g, then the digits and Enter: the terminal stays in cbreak, the digits are echoed here."""
    text = ''
    print('угол: ', end='', flush=True)
    while True:
        key = sys.stdin.read(1)
        if key in ('\n', '\r'):
            print(flush=True)
            return int(text) if text else None
        if key.isdigit() and len(text) < 3:
            text += key
            print(key, end='', flush=True)
        elif key in ('\x7f', '\b') and text:
            text = text[:-1]
            print('\b \b', end='', flush=True)
        elif key == '\x1b':
            print(flush=True)
            return None


def run(servos, args):
    scan(servos.robot)
    print(KEYS, flush=True)
    selected = 0
    angles = servos.angles()
    print(describe(selected, angles), flush=True)
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            key = sys.stdin.read(1)
            try:
                if key in ('x', 'q', '\x1b'):
                    break
                elif key in '123':
                    selected = int(key) - 1
                    angles = servos.angles()
                elif key in 'aAdD':
                    step = args.big_jog if key in 'AD' else args.jog
                    angle = min(max(angles[selected] + (-step if key in 'aA' else step), 0), SERVO_MAX_ANGLE)
                    angles = servos.set(selected, angle)
                elif key in 'gG':
                    angle = read_angle()
                    if angle is None:
                        continue
                    if angle > SERVO_MAX_ANGLE:
                        raise RuntimeError(f'угол 0..{SERVO_MAX_ANGLE}')
                    angles = servos.set(selected, angle)
                elif key in 'sS':
                    angles = servos.angles()
                elif key == '?':
                    print(KEYS, flush=True)
                    continue
                else:
                    continue
                print(describe(selected, angles), flush=True)
            except RuntimeError as error:
                print(f'ОШИБКА: {error}', flush=True)
                servos.robot.port.reset_input_buffer()
            # The board answers after the move: keys pressed meanwhile are dropped
            while select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.read(1)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
    angles = servos.angles()
    print('\nПоследние углы: ' + ', '.join(f'{name} {angles[i]}°' for i, name in enumerate(SERVOS)))
    print('Найденные положения впиши в Core/OS_Tasks/grail_gripper_task.c: GRAIL_PICK_CLOSED / OPEN_ANGLE, '
          'GRAIL_TABLE_AWAY / UNDER_ANGLE, SERVO_LIFT_BOTTOM / TOP_ANGLE.')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', required=True)
    parser.add_argument('--baudrate', type=int, default=921600)
    parser.add_argument('--jog', type=int, default=2, help='малый шаг, градусы')
    parser.add_argument('--big-jog', type=int, default=10, help='большой шаг, градусы')
    parser.add_argument('--scan', action='store_true', help='только проверить PCA9685 на шине I2C и выйти')
    args = parser.parse_args()
    if not 0 < args.jog <= SERVO_MAX_ANGLE or not 0 < args.big_jog <= SERVO_MAX_ANGLE:
        parser.error(f'шаги 1..{SERVO_MAX_ANGLE} градусов')
    if not args.scan and not sys.stdin.isatty():
        raise RuntimeError('нужен терминал: клавиши читаются без Enter')
    import serial

    with serial.Serial(args.port, args.baudrate, bytesize=8, parity='N', stopbits=1,
                       timeout=0.01, write_timeout=1, xonxoff=False, rtscts=False, dsrdtr=False) as port:
        port.reset_input_buffer()
        if args.scan:
            sys.exit(0 if scan(Robot(port, 0.3)) else 1)
        run(GrailServos(Robot(port, 0.3)), args)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as error:
        print('FAIL: ' + str(error), file=sys.stderr)
        sys.exit(1)
