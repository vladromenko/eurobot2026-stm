#!/usr/bin/env python3
"""Send the main API commands of terminal_cmd_table.h one by one and print the answers.

Usage: tools/complex_cmds.py --port /dev/PORT COMMAND [ARG] [COMMAND [ARG] ...]
Commands run in the given order; the chain stops at the first failed one.
Without commands - keyboard mode: one key runs one command (see KEYS), --list - the list of commands.
Example: tools/complex_cmds.py --port /dev/ttyUSB0 state pumps-on 7 wait 2 pumps-off 7
"""
import argparse
import struct
import select
import sys
import termios
import time
import tty

from teleop import BOARD_GET_COORD, SEQUENCES, Robot

BOARD_BOX_GRIPPER_TURN_ON_PUMPS = 0x0C
BOARD_BOX_GRIPPER_TURN_OFF_PUMPS = 0x0D
BOARD_BOX_GRIPPER_ROTATE = 0x0E
BOARD_BOX_GRIPPER_UP = 0x10
BOARD_BOX_GRIPPER_DOWN = 0x11
BOARD_WALL_GRIPPER_GET_WALL = 0x15
BOARD_WALL_GRIPPER_PUT_WALL = 0x16


def status(robot, command, payload=b'', timeout=None):
    """1-byte answer of a command that moves something: 1 done, 0 refused / failed / timeout / busy."""
    saved = robot.timeout
    if timeout:
        robot.timeout = timeout
    try:
        data = robot.request(command, payload)
    finally:
        robot.timeout = saved
    if data != b'\x01':
        raise RuntimeError(f'не выполнено, ответ {data.hex(" ") or "пустой"} '
                           '(неверные данные, шаг не удался, таймаут или механизм занят)')
    return 'выполнено'


def stub(robot, command):
    """Not implemented sequences answer 0 and move nothing: only the link is checked."""
    data = robot.request(command)
    if len(data) != 1:
        raise RuntimeError(f'длина ответа {len(data)} вместо 1')
    return f'ответ {data[0]} (заглушка: сценарий ещё не реализован)' if data[0] == 0 else f'ответ {data[0]}'


def mask(value):
    number = int(value, 0)
    if not 0 <= number <= 7:
        raise ValueError('маска насосов 0..7: бит 0 - левый, 1 - средний, 2 - правый')
    return number


def position(value):
    if value not in ('0', '1'):
        raise ValueError('положение: 0 - вертикально, 1 - горизонтально')
    return int(value)


def seconds(value):
    number = float(value)
    if not 0 <= number <= 600:
        raise ValueError('пауза 0..600 с')
    return number


def sequence(robot, name):
    """Sequences answer after they finish: the code and the answer timeout are in teleop.SEQUENCES"""
    command, timeout = SEQUENCES[name]
    return status(robot, command, timeout=timeout)


def coord(robot):
    x, y, phi = struct.unpack('<fff', robot.request(BOARD_GET_COORD))
    return f'x {x:+.3f} м, y {y:+.3f} м, phi {phi:+.3f} рад'


def wait(_robot, duration):
    time.sleep(duration)
    return f'пауза {duration:g} с'


# name: (argument parser or None, action(robot[, argument]), description)
COMMANDS = {
    'ping': (None, lambda r: f'ответ за {r.ping():.1f} мс', '0x00 проверка связи'),
    'stop': (None, lambda r: r.emergency_stop(), '0x01 экстренная остановка всех механизмов'),
    'coord': (None, coord, '0x07 координаты одометрии'),
    'get-wall': (None, lambda r: sequence(r, 'get-wall'), '0x0A гриппер коробок: взять стенку (до ~15 с)'),
    'put-wall': (None, lambda r: sequence(r, 'put-wall'), '0x0B гриппер коробок: поставить стенку (до ~15 с)'),
    'pumps-on': (mask, lambda r, m: status(r, BOARD_BOX_GRIPPER_TURN_ON_PUMPS, bytes([m])),
                 '0x0C MASK  насосы вкл: клапаны закрыть, насосы включить; маска 0..7'),
    'pumps-off': (mask, lambda r, m: status(r, BOARD_BOX_GRIPPER_TURN_OFF_PUMPS, bytes([m]), 1.0),
                  '0x0D MASK  насосы выкл, клапаны открыть на 300 мс'),
    'rotate': (position, lambda r, p: r.cursor_move(BOARD_BOX_GRIPPER_ROTATE, p == 1),
               '0x0E POS   поворот гриппера: 0 вертикально, 1 горизонтально; печатает угол после'),
    'switches': (None, lambda r: '\n' + r.limit_switches(), '0x2C все концевики (читаются, даже если отключены)'),
    'cursor': (None, lambda r: f'{r.cursor_angle()}°', '0x02 угол курсора гриппера коробок (Dynamixel ID 13)'),
    'build-door': (None, lambda r: sequence(r, 'build-door'), '0x0F построить дверь (до ~60 с)'),
    'up': (None, lambda r: status(r, BOARD_BOX_GRIPPER_UP, timeout=8.0), '0x10 гриппер коробок вверх'),
    'down': (None, lambda r: status(r, BOARD_BOX_GRIPPER_DOWN, timeout=8.0), '0x11 гриппер коробок вниз'),
    'gun-fire': (None, lambda r: sequence(r, 'gun-fire'), '0x12 стрельба до конца матча / stop'),
    'place-grail': (None, lambda r: sequence(r, 'place-grail'),
                    '0x13 грааль: схватить, поднять до концевиков, поставить на столик (до ~60 с)'),
    'imu': (None, lambda r: r.get_imu(), '0x14 IMU: ускорения, скорости, температура'),
    'wall-get': (None, lambda r: status(r, BOARD_WALL_GRIPPER_GET_WALL, timeout=11.0),
                 '0x15 гриппер стен: открыть PWM1/2, 2 см вперёд, закрыть'),
    'wall-put': (None, lambda r: stub(r, BOARD_WALL_GRIPPER_PUT_WALL), '0x16 гриппер стен: поставить стену (заглушка)'),
    'home': (None, lambda r: sequence(r, 'home'), '0x2A калибровка высоты по верхнему концевику (до ~30 с)'),
    'state': (None, lambda r: r.box_gripper_state(), '0x2B концевик, калибровка, высота гриппера коробок'),
    'wait': (seconds, wait, 'SEC   пауза между командами, на плату ничего не шлёт'),
}


# Keyboard mode: key: (command, argument)
KEYS = {
    '1': ('get-wall', None),
    '2': ('put-wall', None),
    '3': ('build-door', None),
    '4': ('pumps-on', 7),
    '5': ('pumps-off', 7),
    '6': ('rotate', 0),
    '7': ('rotate', 1),
    '8': ('up', None),
    '9': ('down', None),
    '0': ('stop', None),
    'h': ('home', None),
    's': ('state', None),
    'g': ('gun-fire', None),
    'w': ('wall-get', None),
    'e': ('wall-put', None),
    'p': ('place-grail', None),
    'i': ('imu', None),
    'c': ('coord', None),
    'a': ('cursor', None),
    'l': ('switches', None),
    'n': ('ping', None),
}


def title_of(name, argument):
    return name if argument is None else f'{name} {argument}'


def run(robot, name, argument):
    """Runs one command and prints the answer; returns False if it failed."""
    action = COMMANDS[name][1]
    begin = time.monotonic()
    try:
        result = action(robot) if argument is None else action(robot, argument)
    except RuntimeError as error:
        print(f'FAIL {title_of(name, argument)}: {error} [{time.monotonic() - begin:.1f} с]', flush=True)
        robot.port.reset_input_buffer()
        return False
    print(f'OK   {title_of(name, argument)}: {result} [{time.monotonic() - begin:.1f} с]', flush=True)
    return True


def keys_help():
    lines = ['Клавиши (команда выполняется до ответа платы, нажатия во время неё пропускаются):']
    lines += [f'  {key}  {title_of(name, argument):<13}{COMMANDS[name][2]}' for key, (name, argument) in KEYS.items()]
    lines += ['  ?  эта подсказка', '  x, q, Esc, Ctrl+C  выход']
    return '\n'.join(lines)


def keyboard(robot):
    """One key - one command. The terminal is in cbreak mode: keys are read without Enter."""
    if not sys.stdin.isatty():
        raise RuntimeError('режим клавиатуры нужен терминал; команды можно передать аргументами, см. --list')
    print(keys_help(), flush=True)
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            key = sys.stdin.read(1).lower()
            if key in ('x', 'q', '\x1b'):
                return
            if key == '?':
                print(keys_help(), flush=True)
            elif key in KEYS:
                run(robot, *KEYS[key])
                # The terminal task answers only after the sequence: keys pressed meanwhile are dropped
                while select.select([sys.stdin], [], [], 0)[0]:
                    sys.stdin.read(1)
            elif key.strip():
                print(f'клавиша {key!r} не назначена, ? - подсказка', flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)


def usage():
    lines = [__doc__.strip(), '', 'Команды:']
    lines += [f'  {name:<13}{description}' for name, (_, _, description) in COMMANDS.items()]
    return '\n'.join(lines)


def parse_chain(words):
    """['pumps-on', '7', 'up'] -> [('pumps-on', 7), ('up', None)]"""
    chain = []
    index = 0
    while index < len(words):
        name = words[index]
        if name not in COMMANDS:
            raise ValueError(f'неизвестная команда {name!r}')
        parser = COMMANDS[name][0]
        argument = None
        if parser:
            if index + 1 >= len(words):
                raise ValueError(f'{name}: нужен аргумент')
            index += 1
            try:
                argument = parser(words[index])
            except ValueError as error:
                raise ValueError(f'{name} {words[index]}: {error}')
        chain.append((name, argument))
        index += 1
    return chain


def main():
    parser = argparse.ArgumentParser(usage='%(prog)s --port PORT COMMAND [ARG] ...', add_help=False)
    parser.add_argument('--port')
    parser.add_argument('--baudrate', type=int, default=921600)
    parser.add_argument('--timeout', type=float, default=0.3, help='ожидание ответа быстрых команд, с')
    parser.add_argument('-h', '--help', '--list', dest='help', action='store_true')
    args, words = parser.parse_known_args()
    if args.help:
        print(usage() + '\n\n' + keys_help())
        return
    try:
        chain = parse_chain(words)
    except ValueError as error:
        parser.error(str(error))
    if not args.port:
        parser.error('укажите --port')
    import serial

    with serial.Serial(args.port, args.baudrate, bytesize=8, parity='N', stopbits=1,
                       timeout=0.01, write_timeout=1, xonxoff=False, rtscts=False, dsrdtr=False) as port:
        port.reset_input_buffer()
        robot = Robot(port, args.timeout)
        if not chain:
            keyboard(robot)
            return
        for name, argument in chain:
            if not run(robot, name, argument):
                sys.exit(1)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as error:
        print('FAIL: ' + str(error), file=sys.stderr)
        sys.exit(1)
