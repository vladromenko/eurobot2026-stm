#!/usr/bin/env python3
"""Slider (box gripper rack) calibration from the keyboard over USART1.

Bring the slider slowly to its left end and press L, then to its right end and press R: the Dynamixel angles
there are the rack ends, the middle between them is the slider position 0 (M goes there). The board keeps them
until a reset; at the exit the two angles are printed for RACK_LEFT_ANGLE / RACK_RIGHT_ANGLE in box_gripper_task.c.

Usage: tools/calibrate_slider.py --port /dev/PORT [--jog 4] [--big-jog 20]
"""
import argparse
import select
import struct
import sys
import termios
import time
import tty

from teleop import BOARD_GRIPPER_SLIDE, GRIPPER_TIMEOUT, Robot

BOARD_RACK_JOG = 0x2D
BOARD_RACK_GET = 0x2E
BOARD_RACK_SET_LIMIT = 0x2F
RACK_LENGTH_MM = 150        # as in box_gripper_task.c
RACK_TIMEOUT = 7.0          # the firmware gives up a rack move after 5 s

KEYS = '''Клавиши:
  a / d   влево / вправо на малый шаг        A / D   на большой шаг
  l       здесь левый конец                  r       здесь правый конец
  m       в середину между концами           s       состояние
  ?       подсказка                          x, q, Esc  выход'''


class Slider:
    def __init__(self, robot):
        self.robot = robot

    def request(self, command, payload=b''):
        saved, self.robot.timeout = self.robot.timeout, RACK_TIMEOUT
        try:
            data = self.robot.request(command, payload)
        finally:
            self.robot.timeout = saved
        if len(data) != 15:
            raise RuntimeError(f'длина ответа {len(data)} вместо 15 (старая прошивка?)')
        status = data[0]
        position, left, right = struct.unpack('<iii', data[1:13])
        raw = struct.unpack('<H', data[13:15])[0]
        return status, position, left, right, raw

    def jog(self, deg):
        return self.request(BOARD_RACK_JOG, struct.pack('<h', deg))

    def state(self):
        return self.request(BOARD_RACK_GET)

    def set_limit(self, right):
        return self.request(BOARD_RACK_SET_LIMIT, bytes([1 if right else 0]))

    def middle(self):
        saved, self.robot.timeout = self.robot.timeout, GRIPPER_TIMEOUT
        try:
            data = self.robot.request(BOARD_GRIPPER_SLIDE, struct.pack('<i', 0))
        finally:
            self.robot.timeout = saved
        if data != b'\x01':
            raise RuntimeError('в середину не доехал')
        return self.state()


def describe(answer):
    """The slider in mm from the middle comes from the angle between the two end angles and the rack length."""
    status, angle, left, right, _ = answer
    text = f'{"ok  " if status else "НЕТ "} угол сервы {angle:3d}°   концы: левый {left:3d}°, правый {right:3d}°'
    if left != right:
        position = (angle - (left + right) / 2) * RACK_LENGTH_MM / (right - left)
        text += f'   положение {position:+6.1f} мм от середины ({RACK_LENGTH_MM / abs(right - left):.2f} мм/°)'
    return text


def run(slider, args):
    print(KEYS, flush=True)
    print(describe(slider.state()), flush=True)
    left_set = right_set = False
    saved = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            key = sys.stdin.read(1)
            try:
                if key in ('x', 'q', '\x1b'):
                    break
                elif key in 'aAdD':
                    step = args.big_jog if key in 'AD' else args.jog
                    print(describe(slider.jog(-step if key in 'aA' else step)), flush=True)
                elif key in 'lL':
                    answer = slider.set_limit(False)
                    left_set = True
                    print('левый конец: ' + describe(answer), flush=True)
                elif key in 'rR':
                    answer = slider.set_limit(True)
                    right_set = True
                    print('правый конец: ' + describe(answer), flush=True)
                    if not answer[0]:
                        print('правый конец совпал с левым: подведи slider и задай концы заново', flush=True)
                elif key in 'mM':
                    print('середина: ' + describe(slider.middle()), flush=True)
                elif key in 'sS':
                    print(describe(slider.state()), flush=True)
                elif key == '?':
                    print(KEYS, flush=True)
            except RuntimeError as error:
                print(f'ОШИБКА: {error}', flush=True)
                slider.robot.port.reset_input_buffer()
            # The board answers after the move: keys pressed meanwhile are dropped
            while select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.read(1)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
    if left_set and right_set:
        _, _, left, right, _ = slider.state()
        print(f'\nКонцы рейки: левый {left}°, правый {right}° ({abs(right - left)}° на {RACK_LENGTH_MM} мм).')
        print('Плата хранит их до перезагрузки. Чтобы они были такими и после неё, впиши в '
              'Core/OS_Tasks/box_gripper_task.c:')
        print(f'#define RACK_LEFT_ANGLE             {left}')
        print(f'#define RACK_RIGHT_ANGLE            {right}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', required=True)
    parser.add_argument('--baudrate', type=int, default=921600)
    parser.add_argument('--jog', type=int, default=4, help='малый шаг, градусы сервы')
    parser.add_argument('--big-jog', type=int, default=20, help='большой шаг, градусы сервы')
    args = parser.parse_args()
    if not 0 < args.jog <= 200 or not 0 < args.big_jog <= 200:
        parser.error('шаги 1..200 градусов')
    if not sys.stdin.isatty():
        raise RuntimeError('нужен терминал: клавиши читаются без Enter')
    import serial

    with serial.Serial(args.port, args.baudrate, bytesize=8, parity='N', stopbits=1,
                       timeout=0.01, write_timeout=1, xonxoff=False, rtscts=False, dsrdtr=False) as port:
        port.reset_input_buffer()
        run(Slider(Robot(port, 0.3)), args)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as error:
        print('FAIL: ' + str(error), file=sys.stderr)
        sys.exit(1)
