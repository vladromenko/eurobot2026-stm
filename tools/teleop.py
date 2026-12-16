#!/usr/bin/env python3
"""Keyboard teleoperation over USART1 using the terminal commands from terminal_cmd_table.h."""
import argparse
import curses
import math
import struct
import sys
import time

BOARD_PING = 0x00
BOARD_EMERGENCY_STOP = 0x01
BOARD_SET_SPEED = 0x04
BOARD_GET_SPEED = 0x05
BOARD_SET_COORD = 0x06
BOARD_GET_COORD = 0x07
BOARD_GET_BATTERY_STATE = 0x08
BOARD_GET_IMU = 0x14
BOARD_AX_GET_ANGLE = 0x02
BOARD_AX_SET_ANGLE = 0x03
BOARD_BOX_GRIPPER_ROTATE = 0x0E
CURSOR_ID = 13  # box gripper rotation, Dynamixel AX on USART3
# Sequences (one command runs several mechanisms), started once from the command line
SEQUENCES = {'get-wall': (0x0A, 16.0), 'put-wall': (0x0B, 16.0), 'build-door': (0x0F, 62.0), 'gun-fire': (0x12, 1.0),
             'place-grail': (0x13, 62.0), 'home': (0x2A, 32.0)}  # name: (code, answer timeout s)
# PLACE_GRAIL steps (grail_gripper_task.c PlaceGrail()) for its second answer byte
GRAIL_STEPS = {1: 'pick открыть', 2: 'столик поднять', 3: 'оба лифта вниз: шаговик не доехал', 4: 'pick закрыть',
               5: 'столик опустить, лифты вверх на 10 см: шаговик не доехал', 6: 'pick открыть: отпустить'}
# Debug commands at the end of terminal_cmd_table.h: the mechanisms one by one
BOARD_TOGGLE_GRIPPER = 0x17
BOARD_POWER_ON_PUMPS = 0x18
BOARD_POWER_OFF_PUMPS = 0x19
BOARD_IMPELLER_ON = 0x1A
BOARD_IMPELLER_OFF = 0x1B
BOARD_IMPELLER_GET_STATE = 0x1C
BOARD_IMPELLER_SET_DUTY = 0x1D
BOARD_TOGGLE_GRAIL_PICK_GRIPPER = 0x1E
BOARD_TOGGLE_GRAIL_SHELF_GRIPPER = 0x1F
BOARD_GRAIL_LIFT_UP = 0x20
BOARD_GRAIL_LIFT_DOWN = 0x21
BOARD_GRIPPER_VERTICAL = 0x22
BOARD_TOGGLE_CURSOR = 0x23
BOARD_GRIPPER_SLIDE = 0x24
BOARD_POWER_ON_VALVES = 0x25
BOARD_POWER_OFF_VALVES = 0x26
BOARD_MAGAZINE_SET_ANGLE = 0x27
BOARD_MAGAZINE_GET_ANGLE = 0x28
BOARD_MAGAZINE_RELEASE = 0x29
BOARD_BOX_GRIPPER_GET_STATE = 0x2B
BOARD_GET_LIMIT_SWITCHES = 0x2C

# The firmware answers the grail lift command after the move, it gives up after 10 s.
GRAIL_LIFT_TIMEOUT = 12.0
# The firmware answers after the move: vertical gives up after 4 s, cursor and rack after 1.5 s.
GRIPPER_TIMEOUT = 8.0
# Box gripper height above the floor: BOX_GRIPPER_DOWN_MM .. BOX_GRIPPER_TOP_MM in os_tasks.h
GRIPPER_MIN_MM = 210
GRIPPER_MAX_MM = 330
# Magazine RC servo (PWM4): the firmware answers 0.5 s after the angle is sent, there is no feedback.
MAGAZINE_TIMEOUT = 5.0
MAGAZINE_MAX_ANGLE = 180
# Pinion range 0..300 deg from 148 deg at 3.979 deg/mm
# The rack (slider) is 150 mm, positions from its middle (RACK_LENGTH_MM in box_gripper_task.c)
RACK_MIN_MM, RACK_MAX_MM = -75, 75

# enum impeller_state_e in impeller.h
IMPELLER_STATES = {0: 'выкл', 2: 'ВКЛ'}
IMPELLER_DUTY_STEP = 5
IMPELLER_DEFAULT_DUTY = 75  # IMPELLER_DEFAULT_DUTY_PCT, used if the board does not answer

# key -> (dx, dy, dphi) direction; x forward, y left, phi counter-clockwise
MOTION_KEYS = {
    ord('w'): (1, 0, 0), curses.KEY_UP: (1, 0, 0),
    ord('s'): (-1, 0, 0), curses.KEY_DOWN: (-1, 0, 0),
    ord('a'): (0, 1, 0), curses.KEY_LEFT: (0, 1, 0),
    ord('d'): (0, -1, 0), curses.KEY_RIGHT: (0, -1, 0),
    ord('q'): (0, 0, 1),
    ord('e'): (0, 0, -1),
}

HELP = [
    'W/S, ↑/↓   вперёд / назад          A/D, ←/→  влево / вправо (боком)',
    'Q/E        поворот влево / вправо  Пробел    стоп',
    'M          моторы вкл/выкл (арм)   +/-       линейная скорость, [ ]  угловая',
    'P / O      насосы вкл / выкл       G / F     захват: цикл / закрыть (0)',
    'N / Z      клапаны 1–3: выход вкл (закрыты) / выкл (открыты)',
    'I          пинг                    B         батарея',
    'V          скорость с энкодеров    C / R     координаты / сброс в 0',
    'U / J      гриппер вверх / вниз    H         курсор горизонт. / вертик.',
    'K / L      гриппер по рейке - / +  5         IMU: ускорения, скорости, температура',
    'T / Y      импеллер вкл / выкл     < / >     скважность импеллера -/+ 5 %',
    '/          состояние импеллера',
    '1 / 2      pick / столик грааля    3 / 4      лифт грааля вверх / вниз',
    '6 / 7      магазин -/+ шаг         8 / 9      магазин: угол / снять ШИМ',
    '0          ЭКСТРЕННАЯ ОСТАНОВКА всех механизмов',
    'X, Esc     выход (нулевая скорость; импеллер выключается, если включён)',
]


I2C_ERRORS = {-1: 'неверные параметры', -2: 'таймаут, шина занята или SCL прижата',
              -3: 'NACK, по адресу никто не отвечает', -4: 'ошибка шины', -5: 'потерян арбитраж',
              -6: 'переполнение'}


def imu_diag(data):
    """Error code and address from the 31-byte GET_IMU answer; older firmware sends 29 bytes."""
    if len(data) < 31:
        return ''
    error = struct.unpack('<b', data[29:30])[0]
    text = f': I2C {error} ({I2C_ERRORS.get(error, "?")})' if error else ''
    return text + (f', адрес 0x{data[30]:02X}' if data[30] else ', ни 0x69, ни 0x68 не ответили')


def frame(command, payload=b''):
    body = bytes([len(payload) + 2, command]) + payload
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xff])


class Robot:
    def __init__(self, port, timeout):
        self.port = port
        self.timeout = timeout

    def read_exact(self, length, deadline):
        result = b''
        while len(result) < length and time.monotonic() < deadline:
            result += self.port.read(length - len(result))
        if len(result) != length:
            raise RuntimeError(f'таймаут: получено {len(result)} из {length} байт')
        return result

    def request(self, command, payload=b''):
        # Firmware splits frames by line idle time, so send one frame and wait for its answer.
        self.port.write(frame(command, payload))
        self.port.flush()
        deadline = time.monotonic() + self.timeout
        previous = b''
        while time.monotonic() < deadline:
            current = self.port.read(1)
            if previous == b'\xff' and current == b'\xff':
                length_byte = self.read_exact(1, deadline)
                if length_byte[0] < 2:
                    previous = b''
                    continue
                rest = self.read_exact(length_byte[0], deadline)
                if (length_byte[0] + sum(rest)) & 0xff != 0xff:
                    raise RuntimeError('неверная контрольная сумма ответа')
                if rest[0] == command:
                    return rest[1:-1]
                previous = b''
                continue
            if current:
                previous = current
        raise RuntimeError(f'нет ответа на команду 0x{command:02X}')

    def ping(self):
        begin = time.monotonic()
        self.request(BOARD_PING)
        return (time.monotonic() - begin) * 1000

    def set_speed(self, dx, dy, dphi):
        self.request(BOARD_SET_SPEED, struct.pack('<fff', dx, dy, dphi))

    def get_speed(self):
        return struct.unpack('<fff', self.request(BOARD_GET_SPEED))

    def set_coord(self, x, y, phi):
        self.request(BOARD_SET_COORD, struct.pack('<fff', x, y, phi))

    def get_coord(self):
        return struct.unpack('<fff', self.request(BOARD_GET_COORD))

    def get_battery(self):
        data = self.request(BOARD_GET_BATTERY_STATE)
        if len(data) != 18:
            raise RuntimeError(f'длина данных батареи {len(data)} вместо 18')
        power, c1, c2, c3, c4, voltage, current, soc, cells = struct.unpack('<I4HHHBB', data)
        return power, (c1, c2, c3, c4)[:cells], voltage, current, soc

    def emergency_stop(self):
        if self.request(BOARD_EMERGENCY_STOP) != b'\x01':
            raise RuntimeError('экстренная остановка не подтверждена')
        return 'всё остановлено'

    def sequence(self, name):
        command, timeout = SEQUENCES[name]
        saved, self.timeout = self.timeout, timeout
        try:
            data = self.request(command)
        finally:
            self.timeout = saved
        if name == 'place-grail' and len(data) == 2:
            # [status, the last step started]: where PLACE_GRAIL stopped
            step = {0: 'лифты не откалиброваны', 0xFF: 'Stepper 2 занят гриппером коробок'}.get(data[1], f'шаг {data[1]}')
            if data[0] != 1:
                raise RuntimeError(f'{name}: не выполнено, остановился: {step} ({GRAIL_STEPS.get(data[1], "?")})')
            return f'{name}: выполнено'
        if data != b'\x01':
            raise RuntimeError(f'{name}: не выполнено (шаг не удался, таймаут или механизм занят)')
        return f'{name}: выполнено'

    def box_gripper_state(self):
        data = self.request(BOARD_BOX_GRIPPER_GET_STATE)
        if len(data) not in (4, 6):
            raise RuntimeError(f'длина ответа {len(data)} вместо 6')
        height = struct.unpack('<h', data[2:4])[0]
        text = (f'верхний концевик {"НАЖАТ" if data[0] else "отпущен"}, '
                f'{"откалиброван" if data[1] else "НЕ откалиброван"}, высота {height} мм от пола')
        if len(data) == 6:   # older firmware sends 4 bytes, without the rack
            text += (f'; концевик рейки {"НАЖАТ" if data[4] else "отпущен"}, '
                     f'рейка {"откалибрована" if data[5] else "НЕ откалибрована"}')
        return text

    def limit_switches(self):
        """All four switch inputs as they are, enabled in the firmware or not; nothing moves."""
        data = self.request(BOARD_GET_LIMIT_SWITCHES)
        if len(data) != 9:
            raise RuntimeError(f'длина ответа {len(data)} вместо 9')
        names = ('высота коробок (GPIO28/PC14)', 'рейка (GPIO7/PD1)', 'stepper lift грааля (GPIO8/PD0)',
                 'servo lift грааля (GPIO6/PC11)')
        # Enabled mask: bit 0 box gripper top, bit 1 rack, bit 2 grail stepper lift, bit 3 grail servo lift
        enabled = (data[0] & 1, data[0] & 2, data[0] & 4, data[0] & 8)
        lines = ['концевики (читаются всегда; «выкл» - прошивка к нему не едет):']
        for name, on, pressed, homed in zip(names, enabled, data[1:5], data[5:9]):
            lines.append(f'  {name:<33}{"вкл " if on else "выкл"}  {"НАЖАТ  " if pressed else "отпущен"}  '
                         f'{"откалиброван" if homed else "не откалиброван"}')
        return '\n'.join(lines)

    def gripper(self, state):
        self.request(BOARD_TOGGLE_GRIPPER, bytes([state]))

    def pump(self, on):
        self.vacuum(BOARD_POWER_ON_PUMPS if on else BOARD_POWER_OFF_PUMPS)

    def valves(self, on):
        self.vacuum(BOARD_POWER_ON_VALVES if on else BOARD_POWER_OFF_VALVES)

    def vacuum(self, command, mask=None):
        """ON/OFF of pumps or valves; mask bits 0..3 = outputs 1..4 of the group, None - firmware default."""
        data = self.request(command, b'' if mask is None else bytes([mask]))
        if data != b'\x01':
            raise RuntimeError('насосы/клапаны: команда отклонена')

    def vacuum_mask(self, on_command, off_command, mask):
        """Leave exactly the mask outputs of the group on."""
        self.vacuum(off_command, 0x0F & ~mask)
        self.vacuum(on_command, mask)

    def gripper_move(self, command, payload, title):
        timeout, self.timeout = self.timeout, GRIPPER_TIMEOUT
        try:
            data = self.request(command, payload)
        finally:
            self.timeout = timeout
        if data != b'\x01':
            raise RuntimeError(f'{title}: не дошёл (таймаут, ошибка шины, занят или едет другой шаговик)')
        return 'ок'

    def get_imu(self):
        data = self.request(BOARD_GET_IMU)
        if len(data) not in (29, 31):
            raise RuntimeError(f'длина данных IMU {len(data)} вместо 31')
        if not data[0]:
            raise RuntimeError('датчик не отвечает' + imu_diag(data))
        ax, ay, az, gx, gy, gz, temp = struct.unpack('<7f', data[1:29])
        return (f'a=({ax:+.2f} {ay:+.2f} {az:+.2f}) g  '
                f'w=({gx:+.1f} {gy:+.1f} {gz:+.1f}) °/с  {temp:.1f} °C')

    def cursor_move(self, command, horizontal):
        """Rotation of the box gripper; the firmware answers [status, bus error, angle] after the move."""
        timeout, self.timeout = self.timeout, GRIPPER_TIMEOUT
        try:
            data = self.request(command, bytes([1 if horizontal else 0]))
        finally:
            self.timeout = timeout
        position = 'горизонтально' if horizontal else 'вертикально'
        if len(data) == 4:
            angle = f'{struct.unpack("<H", data[2:4])[0]}°' if data[1] == 0 else 'угол не прочитан'
            if data[0] != 1:
                raise RuntimeError(f'{position}: не дошёл, сейчас {angle}')
            return f'{position}, {angle}'
        if data != b'\x01':   # older firmware: 1 byte
            raise RuntimeError(f'{position}: не дошёл (таймаут, ошибка шины или занят)')
        return position

    def cursor_angle(self):
        data = self.request(BOARD_AX_GET_ANGLE, bytes([CURSOR_ID]))
        if len(data) != 3 or data[0]:
            raise RuntimeError('курсор (ID 13) не отвечает')
        return struct.unpack('<H', data[1:3])[0]

    def cursor_set(self, angle):
        self.request(BOARD_AX_SET_ANGLE, bytes([CURSOR_ID]) + struct.pack('<H', angle))
        time.sleep(1.0)
        return self.cursor_angle()

    def magazine_angle(self):
        data = self.request(BOARD_MAGAZINE_GET_ANGLE)
        if len(data) != 3 or data[0]:
            raise RuntimeError('магазин не отвечает')
        return struct.unpack('<H', data[1:3])[0]

    def magazine_set(self, angle):
        timeout, self.timeout = self.timeout, MAGAZINE_TIMEOUT
        try:
            data = self.request(BOARD_MAGAZINE_SET_ANGLE, struct.pack('<H', angle))
        finally:
            self.timeout = timeout
        if data != b'\x01':
            raise RuntimeError(f'магазин: {angle}° не принят (занят стрельбой)')
        return f'{angle}°'

    def magazine_release(self):
        if self.request(BOARD_MAGAZINE_RELEASE) != b'\x01':
            raise RuntimeError('магазин: ШИМ не снят')
        return 'ШИМ снят, серва не держит'

    def magazine_step(self, step):
        """Relative move from the last angle sent, clamped to 0..180 deg."""
        angle = min(max(self.magazine_angle() + step, 0), MAGAZINE_MAX_ANGLE)
        return self.magazine_set(angle)

    def grail_toggle(self, command):
        data = self.request(command)
        if data != b'\x01':
            raise RuntimeError(f'ответ {data.hex()} вместо 01')
        return 'ок'

    def grail_lift(self, up, step_mm):
        timeout, self.timeout = self.timeout, GRAIL_LIFT_TIMEOUT
        try:
            data = self.request(BOARD_GRAIL_LIFT_UP if up else BOARD_GRAIL_LIFT_DOWN, bytes([step_mm]))
        finally:
            self.timeout = timeout
        if data != b'\x01':
            raise RuntimeError('не дошёл: таймаут, лифт занят или едет гриппер')
        return 'ок'

    def impeller_answer(self, command, payload, title):
        """Returns (state, duty on the pin %, set duty %); the requested PWM is applied on the next task cycle."""
        data = self.request(command, payload)
        if len(data) != 4:
            raise RuntimeError(f'длина ответа импеллера {len(data)} вместо 4')
        if not data[0]:
            raise RuntimeError(f'{title} отклонено (неверный параметр)')
        return data[1], data[2], data[3]

    def impeller(self, on, duty=None):
        """duty None: turn on with the duty already set in the firmware."""
        if on:
            return self.impeller_answer(BOARD_IMPELLER_ON, b'' if duty is None else bytes([duty]), 'включение')
        return self.impeller_answer(BOARD_IMPELLER_OFF, b'', 'выключение')

    def impeller_status(self):
        return self.impeller_answer(BOARD_IMPELLER_GET_STATE, b'', 'чтение')

    def impeller_set_duty(self, duty):
        """Duty only, the impeller is not turned on or off."""
        return self.impeller_answer(BOARD_IMPELLER_SET_DUTY, bytes([duty]), 'скважность')



class Teleop:
    def __init__(self, robot, args):
        self.robot = robot
        self.args = args
        self.linear = args.linear
        self.angular = args.angular
        self.armed = False
        self.pump = None
        self.gripper_height = 0  # mm above the floor, read from the board at start
        self.cursor_horizontal = False  # vertical after start
        self.rack_mm = 0
        self.impeller_duty = args.impeller_duty  # None: read from the board at start
        self.impeller_state = None
        self.impeller_current = None
        self.held_key = None
        self.held_deadline = 0.0
        self.sent_speed = None
        self.sent_time = 0.0
        self.log = []

    def message(self, text):
        self.log = (self.log + [time.strftime('%H:%M:%S ') + text])[-8:]

    def call(self, title, action):
        try:
            result = action()
            if result is not None:
                self.message(f'{title}: {result}')
            return True
        except (OSError, RuntimeError, ValueError) as error:
            self.message(f'{title}: ОШИБКА {error}')
            return False

    def impeller(self, on):
        def action():
            self.impeller_state, self.impeller_current, self.impeller_duty = self.robot.impeller(on, self.impeller_duty)
            return f'{IMPELLER_STATES.get(self.impeller_state, self.impeller_state)}, на выходе {self.impeller_current}%'
        self.call(f'импеллер вкл {self.impeller_duty}%' if on else 'импеллер выкл', action)

    def read_impeller(self):
        def action():
            self.impeller_state, self.impeller_current, duty = self.robot.impeller_status()
            if self.impeller_duty is None:
                self.impeller_duty = duty
            return (f'{IMPELLER_STATES.get(self.impeller_state, self.impeller_state)}, на выходе {self.impeller_current}%, '
                    f'задано в прошивке {duty}%')
        self.call('импеллер', action)

    def set_impeller_duty(self):
        def action():
            self.impeller_state, self.impeller_current, self.impeller_duty = self.robot.impeller_set_duty(self.impeller_duty)
            return f'{IMPELLER_STATES.get(self.impeller_state, self.impeller_state)}, на выходе {self.impeller_current}%'
        self.call(f'скважность импеллера {self.impeller_duty}%', action)

    def read_gripper_height(self):
        """U / J step from the present height, not from 0: the gripper starts at the upper limit switch."""
        def action():
            data = self.robot.request(BOARD_BOX_GRIPPER_GET_STATE)
            if len(data) != 4:
                raise RuntimeError(f'длина ответа {len(data)} вместо 4')
            self.gripper_height = min(max(struct.unpack('<h', data[2:4])[0], GRIPPER_MIN_MM), GRIPPER_MAX_MM)
            return f'{self.gripper_height} мм от пола' + ('' if data[1] else ' (не откалиброван)')
        self.call('высота гриппера', action)

    def target_speed(self, now):
        if not self.armed or self.held_key is None or now > self.held_deadline:
            self.held_key = None
            return (0.0, 0.0, 0.0)
        dx, dy, dphi = MOTION_KEYS[self.held_key]
        return (dx * self.linear, dy * self.linear, dphi * self.angular)

    def update_speed(self, now):
        speed = self.target_speed(now)
        if speed == self.sent_speed and now - self.sent_time < self.args.resend:
            return
        # Motors keep the last setpoint, so zero is resent until acknowledged.
        if self.call('скорость', lambda: self.robot.set_speed(*speed)):
            if speed != self.sent_speed and speed == (0.0, 0.0, 0.0):
                self.message('стоп')
            self.sent_speed = speed
        self.sent_time = now

    def press_motion(self, key, now):
        if not self.armed:
            self.message('моторы выключены: нажмите M')
            return
        if self.args.latch:
            self.held_key, self.held_deadline = key, math.inf
        elif key == self.held_key and now <= self.held_deadline:
            self.held_deadline = now + self.args.repeat_timeout
        else:
            # First press waits for the OS key-repeat delay, later repeats keep it alive.
            self.held_key, self.held_deadline = key, now + self.args.first_timeout

    def handle(self, key, now):
        if key in MOTION_KEYS:
            self.press_motion(key, now)
            return True
        if key in (ord('x'), 27):
            return False
        char = chr(key).lower() if 0 <= key < 256 else ''
        if char == ' ':
            self.held_key = None
        elif char == '0':
            self.held_key = None
            if self.call('ЭКСТРЕННАЯ ОСТАНОВКА', self.robot.emergency_stop):
                self.pump = False
                self.impeller_state = 0
        elif char == 'm':
            self.armed = not self.armed
            self.held_key = None
            self.message('моторы ВКЛЮЧЕНЫ' if self.armed else 'моторы выключены')
        elif char in '+=':
            self.linear = min(self.linear + self.args.linear_step, self.args.max_linear)
        elif char in '-_':
            self.linear = max(self.linear - self.args.linear_step, self.args.linear_step)
        elif char == ']':
            self.angular = min(self.angular + self.args.angular_step, self.args.max_angular)
        elif char == '[':
            self.angular = max(self.angular - self.args.angular_step, self.args.angular_step)
        elif char == 'p':
            if self.call('насосы вкл', lambda: self.robot.pump(True)):
                self.pump = True
        elif char == 'o':
            if self.call('насосы выкл', lambda: self.robot.pump(False)):
                self.pump = False
        elif char == 'n':
            self.call('клапаны вкл (закрыты)', lambda: self.robot.valves(True))
        elif char == 'z':
            self.call('клапаны выкл (открыты)', lambda: self.robot.valves(False))
        elif char == 'g':
            self.call('захват цикл', lambda: self.robot.gripper(1))
        elif char == 'f':
            self.call('захват 0', lambda: self.robot.gripper(0))
        elif char == 'i':
            self.call('пинг', lambda: f'{self.robot.ping():.1f} мс')
        elif char == 'b':
            self.call('батарея', lambda: '{} мВт, ячейки {} мВ, {} мВ, {} мА, {}%'.format(*self.robot.get_battery()))
        elif char == 'v':
            self.call('скорость', lambda: 'dx={:.3f} dy={:.3f} dphi={:.3f}'.format(*self.robot.get_speed()))
        elif char == 'c':
            self.call('координаты', lambda: 'x={:.3f} y={:.3f} phi={:.3f}'.format(*self.robot.get_coord()))
        elif char == 'r':
            self.call('сброс координат', lambda: self.robot.set_coord(0.0, 0.0, 0.0))
        elif char == 't':
            self.impeller(True)
        elif char == 'y':
            self.impeller(False)
        elif char in ',<.>':
            step = IMPELLER_DUTY_STEP if char in '.>' else -IMPELLER_DUTY_STEP
            self.impeller_duty = min(max(self.impeller_duty + step, 0), 100)
            self.set_impeller_duty()
        elif char in '/?':
            self.read_impeller()
        elif char == '5':
            self.call('IMU', self.robot.get_imu)
        elif char == '1':
            self.call('pick грааля', lambda: self.robot.grail_toggle(BOARD_TOGGLE_GRAIL_PICK_GRIPPER))
        elif char == '2':
            self.call('столик грааля', lambda: self.robot.grail_toggle(BOARD_TOGGLE_GRAIL_SHELF_GRIPPER))
        elif char in '34':
            up = char == '3'
            self.call(f'лифт грааля {"вверх" if up else "вниз"} {self.args.grail_step} мм',
                      lambda: self.robot.grail_lift(up, self.args.grail_step))
        elif char in 'uj':
            height = min(max(self.gripper_height + (self.args.gripper_step if char == 'u' else -self.args.gripper_step), GRIPPER_MIN_MM), GRIPPER_MAX_MM)
            if self.call(f'гриппер на {height} мм',
                         lambda: self.robot.gripper_move(BOARD_GRIPPER_VERTICAL, struct.pack('<H', height), 'гриппер')):
                self.gripper_height = height
        elif char == 'h':
            horizontal = not self.cursor_horizontal
            if self.call('курсор', lambda: self.robot.cursor_move(BOARD_TOGGLE_CURSOR, horizontal)):
                self.cursor_horizontal = horizontal
        elif char in '67':
            step = self.args.magazine_step if char == '7' else -self.args.magazine_step
            self.call(f'магазин {step:+d}°', lambda: self.robot.magazine_step(step))
        elif char == '8':
            self.call('магазин', lambda: f'{self.robot.magazine_angle()}°')
        elif char == '9':
            self.call('магазин', self.robot.magazine_release)
        elif char in 'kl':
            rack = min(max(self.rack_mm + (self.args.rack_step if char == 'l' else -self.args.rack_step), RACK_MIN_MM), RACK_MAX_MM)
            if self.call(f'рейка {rack:+d} мм',
                         lambda: self.robot.gripper_move(BOARD_GRIPPER_SLIDE, struct.pack('<i', rack), 'рейка')):
                self.rack_mm = rack
        return True

    def draw(self, screen):
        screen.erase()
        height, width = screen.getmaxyx()
        speed = self.sent_speed or (0.0, 0.0, 0.0)
        pump = {None: '?', True: 'ВКЛ', False: 'выкл'}[self.pump]
        impeller = IMPELLER_STATES.get(self.impeller_state, 'нет ответа')
        lines = [f'Eurobot teleop  {self.args.port}  ' + ('режим фиксации' if self.args.latch else 'режим удержания'), '']
        lines += HELP + ['']
        lines.append(f'Моторы: {"ВКЛЮЧЕНЫ" if self.armed else "выключены"}   Насосы: {pump}')
        lines.append(f'Гриппер: {self.gripper_height} мм, курсор {"горизонт." if self.cursor_horizontal else "вертик."}, рейка {self.rack_mm:+d} мм')
        lines.append(f'Импеллер: {impeller}, скважность {self.impeller_duty}% (1 кГц, уровень 3,3 В)')
        lines.append(f'Лимиты: {self.linear:.2f} м/с, {self.angular:.2f} рад/с')
        lines.append(f'Отправлено: dx={speed[0]:+.2f} dy={speed[1]:+.2f} dphi={speed[2]:+.2f}')
        lines += [''] + self.log
        for row, text in enumerate(lines[:height]):
            screen.addnstr(row, 0, text, max(width - 1, 0))
        screen.refresh()

    def run(self, screen):
        curses.curs_set(0)
        screen.keypad(True)
        screen.timeout(20)
        self.call('пинг', lambda: f'{self.robot.ping():.1f} мс')
        self.read_gripper_height()
        self.read_impeller()
        if self.impeller_duty is None:
            self.impeller_duty = IMPELLER_DEFAULT_DUTY
        try:
            while True:
                now = time.monotonic()
                key = screen.getch()
                while key != -1:
                    if not self.handle(key, now):
                        return
                    key = screen.getch()
                self.update_speed(time.monotonic())
                self.draw(screen)
        finally:
            self.stop()

    def stop(self):
        actions = [('нулевая скорость', lambda: self.robot.set_speed(0.0, 0.0, 0.0))]
        if self.impeller_state in (1, 2):
            actions.append(('выключение импеллера', lambda: self.robot.impeller(False)))
        for title, action in actions:
            for _ in range(5):
                try:
                    action()
                    break
                except (OSError, RuntimeError):
                    time.sleep(0.05)
            else:
                print(f'ВНИМАНИЕ: {title} не подтверждено, остановите робота вручную', file=sys.stderr)


def impeller_once(robot, args):
    """One impeller command without the keyboard UI, e.g. over ssh."""
    if args.impeller == 'status':
        state, current, duty = robot.impeller_status()
        print(f'OK: состояние {IMPELLER_STATES.get(state, state)}, на выходе {current}%, задано в прошивке {duty}%')
        return
    if args.impeller is None:
        state, current, duty = robot.impeller_set_duty(args.impeller_duty)
        print(f'OK: скважность {duty}%; состояние {IMPELLER_STATES.get(state, state)}, на выходе {current}%')
        return
    on = args.impeller == 'on'
    state, current, duty = robot.impeller(on, args.impeller_duty)
    print(f'OK: импеллер {"вкл " + str(duty) + "%" if on else "выкл"}; '
          f'состояние {IMPELLER_STATES.get(state, state)}, на выходе {current}%')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pump-mask', type=lambda value: int(value, 0), help='маска насосов 0..15: биты 0..3 = PO1/3/5/7')
    parser.add_argument('--valve-mask', type=lambda value: int(value, 0), help='маска клапанов 0..15: биты 0..3 = PO2/4/6/8; включённый выход закрывает клапан (нормально открытые)')
    parser.add_argument('--emergency-stop', action='store_true', help='экстренная остановка всех механизмов и выход')
    parser.add_argument('--sequence', choices=sorted(SEQUENCES), help='выполнить сценарий и выйти, например get-wall')
    parser.add_argument('--box-state', action='store_true', help='прочитать верхний концевик и высоту гриппера коробок и выйти')
    parser.add_argument('--list', action='store_true', help='показать последовательные порты')
    parser.add_argument('--port')
    parser.add_argument('--baudrate', type=int, default=921600)
    parser.add_argument('--timeout', type=float, default=0.3, help='ожидание ответа, с')
    parser.add_argument('--linear', type=float, default=0.2, help='начальная линейная скорость, м/с')
    parser.add_argument('--angular', type=float, default=1.0, help='начальная угловая скорость, рад/с')
    parser.add_argument('--linear-step', type=float, default=0.05)
    parser.add_argument('--angular-step', type=float, default=0.25)
    parser.add_argument('--max-linear', type=float, default=0.8)
    parser.add_argument('--max-angular', type=float, default=4.0)
    parser.add_argument('--first-timeout', type=float, default=0.6,
                        help='сколько ждать автоповтора клавиши после первого нажатия, с')
    parser.add_argument('--repeat-timeout', type=float, default=0.2,
                        help='остановка, если автоповтор не пришёл за это время, с')
    parser.add_argument('--resend', type=float, default=0.2, help='период повторной отправки скорости, с')
    parser.add_argument('--latch', action='store_true',
                        help='клавиша движения задаёт скорость до пробела (без удержания)')
    parser.add_argument('--gripper-step', type=int, default=10, help='ход гриппера на клавишу U/J, мм (1..255)')
    parser.add_argument('--rack-step', type=int, default=5, help='ход по рейке на клавишу K/L, мм')
    parser.add_argument('--grail-step', type=int, default=10, help='ход лифта грааля на клавишу 3/4, мм (1..255)')
    parser.add_argument('--magazine-step', type=int, default=10, help='поворот магазина на клавишу 6/7, градусы (1..180)')
    parser.add_argument('--rotate', choices=('0', '1'),
                        help='поворот гриппера коробок (BOARD_BOX_GRIPPER_ROTATE): 0 вертикально, 1 горизонтально; '
                             'печатает угол курсора после поворота')
    parser.add_argument('--cursor', metavar='status|watch|0..300',
                        help='курсор гриппера коробок (Dynamixel ID 13): status - угол, watch - угол 5 раз в секунду '
                             'до Ctrl+C (повернуть рукой после --emergency-stop), число - встать на этот угол')
    parser.add_argument('--switches', nargs='?', const='status', choices=('status', 'watch'),
                        help='состояние всех концевиков (читаются, даже если отключены в прошивке); '
                             'watch - 5 раз в секунду до Ctrl+C, нажимать рукой')
    parser.add_argument('--magazine', metavar='0..180|status|release',
                        help='одна команда серве магазина (PWM4) и выход: угол в градусах, status — последний '
                             'отправленный угол, release — снять ШИМ')
    parser.add_argument('--impeller', choices=('on', 'off', 'status'),
                        help='отправить одну команду импеллеру и выйти, без клавиатурного управления')
    parser.add_argument('--impeller-duty', '--impeller-speed', dest='impeller_duty', type=int,
                        help='заполнение PWM 1 кГц, %% (0..100), уровень 3,3 В; '
                             'по умолчанию — заданная в прошивке (после сброса 75); '
                             'без --impeller — только задать скважность, не включая и не выключая')
    args = parser.parse_args()
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        raise RuntimeError('Требуется PySerial. Установите в отдельном venv: python -m pip install pyserial')
    if args.list:
        ports = list(list_ports.comports())
        for port in ports:
            print(port.device, port.description)
        if not ports:
            print('Последовательные порты не найдены.')
        return
    if not args.port:
        parser.error('укажите --port из списка --list')
    for mask in (args.pump_mask, args.valve_mask):
        if mask is not None and not 0 <= mask <= 15:
            parser.error('маска насосов/клапанов должна быть 0..15')
    if (args.pump_mask is not None or args.valve_mask is not None) and (args.impeller is not None or args.impeller_duty is not None):
        parser.error('команды насосов/клапанов и импеллера запускайте отдельно')
    if args.impeller_duty is not None and not 0 <= args.impeller_duty <= 100:
        parser.error('--impeller-duty должна быть 0..100')
    if not 0 < args.gripper_step <= 255 or args.rack_step <= 0:
        parser.error('--gripper-step должен быть 1..255 мм, --rack-step > 0')
    if not 0 < args.magazine_step <= MAGAZINE_MAX_ANGLE:
        parser.error('--magazine-step должен быть 1..180 градусов')
    if args.cursor is not None and args.cursor not in ('status', 'watch'):
        if not args.cursor.isdigit() or int(args.cursor) > 300:
            parser.error('--cursor: status, watch или угол 0..300 градусов')
    if args.magazine is not None and args.magazine not in ('status', 'release'):
        if not args.magazine.isdigit() or int(args.magazine) > MAGAZINE_MAX_ANGLE:
            parser.error('--magazine: угол 0..180 градусов, status или release')
    if not 0 < args.grail_step <= 255:
        parser.error('--grail-step должен быть 1..255 мм')
    if min(args.linear, args.angular, args.linear_step, args.angular_step, args.timeout) <= 0:
        parser.error('скорости, шаги и таймаут должны быть > 0')
    args.linear = min(args.linear, args.max_linear)
    args.angular = min(args.angular, args.max_angular)
    with serial.Serial(args.port, args.baudrate, bytesize=8, parity='N', stopbits=1,
                       timeout=0.01, write_timeout=1, xonxoff=False, rtscts=False, dsrdtr=False) as port:
        port.reset_input_buffer()
        if args.emergency_stop:
            print('OK: ' + Robot(port, args.timeout).emergency_stop())
            return
        if args.box_state:
            print('OK: ' + Robot(port, args.timeout).box_gripper_state())
            return
        if args.sequence:
            print('OK: ' + Robot(port, args.timeout).sequence(args.sequence))
            return
        if args.pump_mask is not None or args.valve_mask is not None:
            robot = Robot(port, args.timeout)
            for title, on_cmd, off_cmd, mask in (('насосы', BOARD_POWER_ON_PUMPS, BOARD_POWER_OFF_PUMPS, args.pump_mask),
                                                 ('клапаны', BOARD_POWER_ON_VALVES, BOARD_POWER_OFF_VALVES, args.valve_mask)):
                if mask is not None:
                    robot.vacuum_mask(on_cmd, off_cmd, mask)
                    print(f'OK: {title}, маска {mask:#x}')
            return
        if args.switches is not None:
            robot = Robot(port, args.timeout)
            if args.switches == 'status':
                print('OK: ' + robot.limit_switches())
                return
            print('Концевики, Ctrl+C - выход')
            while True:
                try:
                    text = robot.limit_switches()
                except RuntimeError as error:
                    text = str(error)
                    port.reset_input_buffer()
                # Redraw the same 5 lines in place
                print(text + '\n', end='\x1b[5A' if text.count('\n') == 4 else '\n', flush=True)
                time.sleep(0.2)
        if args.rotate is not None:
            print('OK: гриппер ' + Robot(port, args.timeout).cursor_move(BOARD_BOX_GRIPPER_ROTATE, args.rotate == '1'))
            return
        if args.cursor is not None:
            robot = Robot(port, args.timeout)
            if args.cursor == 'status':
                print(f'OK: курсор {robot.cursor_angle()}°')
            elif args.cursor == 'watch':
                print('Угол курсора, Ctrl+C - выход. Повернуть рукой можно после --emergency-stop (момент снят).')
                while True:
                    try:
                        text = f'{robot.cursor_angle():3d}°'
                    except RuntimeError as error:
                        text = str(error)
                        port.reset_input_buffer()
                    print(f'\rкурсор {text}    ', end='', flush=True)
                    time.sleep(0.2)
            else:
                print(f'OK: курсор поставлен на {args.cursor}°, сейчас {robot.cursor_set(int(args.cursor))}°')
            return
        if args.magazine is not None:
            robot = Robot(port, args.timeout)
            if args.magazine == 'status':
                print(f'OK: магазин {robot.magazine_angle()}°')
            elif args.magazine == 'release':
                print('OK: магазин ' + robot.magazine_release())
            else:
                print('OK: магазин ' + robot.magazine_set(int(args.magazine)))
            return
        if args.impeller or args.impeller_duty is not None:
            impeller_once(Robot(port, args.timeout), args)
            return
        curses.wrapper(Teleop(Robot(port, args.timeout), args).run)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, RuntimeError) as error:
        print('FAIL: ' + str(error), file=sys.stderr)
        sys.exit(1)
