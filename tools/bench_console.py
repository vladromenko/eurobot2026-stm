#!/usr/bin/env python3
"""Eurobot SSH keyboard control; --bench opens single-device tests and diagnostics."""
import argparse
import curses
from dataclasses import dataclass
import math
import signal
import struct
import sys
import threading
import time

from bench_settings import bounds

STATUS, RUN, HEARTBEAT, STOP, READ, JOG, PROBE, OUTPUTS = range(0x70, 0x78)
RESULTS = {0: 'неверные параметры', 1: 'OK', 2: 'занято', 3: 'плата ещё не готова',
           4: 'нет ответа устройства / ошибка шины', 5: 'таймаут движения',
           6: 'потеря связи с пультом', 7: 'остановлено пользователем'}
PHASES = ['ожидание', 'в очереди', 'работает', 'завершено', 'остановлено', 'ошибка', 'останавливается']
# ID: command name, connection, value units, valid min/max.
DEVICES = {
    1: ('maxon1', 'USART6, ID 0x22', 'скорость TPM, знак = направление', -200000, 200000),
    2: ('maxon2', 'USART6, ID 0x21', 'скорость TPM, знак = направление', -200000, 200000),
    3: ('maxon3', 'USART6, ID 0x23', 'скорость TPM, знак = направление', -200000, 200000),
    4: ('pump1', 'Power Output 1', '1 = включить', 1, 1),
    5: ('pump2', 'Power Output 3', '1 = включить', 1, 1),
    6: ('pump3', 'Power Output 5', '1 = включить', 1, 1),
    7: ('valve1', 'Power Output 2', '1 = включить катушку', 1, 1),
    8: ('valve2', 'Power Output 4', '1 = включить катушку', 1, 1),
    9: ('valve3', 'Power Output 6', '1 = включить катушку', 1, 1),
    10: ('blower', 'PWM8, 1 кГц', 'заполнение PWM, %', 1, 100),
    11: ('cup_pick', 'PWM6', 'импульс RC-серво, мкс', *bounds(11)),
    12: ('cup_shelf', 'PWM5', 'импульс RC-серво, мкс', *bounds(12)),
    13: ('pump_lift', 'Stepper Output 1', 'относительные полные шаги; + вверх, − вниз; 25/мм', -40000, 40000),
    14: ('cup_lift', 'Stepper Output 2', 'относительные микрошаги; + вверх, − вниз; ~400/мм', -40000, 40000),
    15: ('cursor', 'USART3, ID 13', 'абсолютный угол, градусы', 0, 300),
    16: ('rack', 'USART3, ID 106', 'абсолютный угол, градусы', 0, 300),
    17: ('base', 'три Maxon / USART6', 'вперёд/назад, мм/с', -200, 200),
    18: ('base_side', 'три Maxon / USART6', 'влево/вправо, мм/с', -200, 200),
    19: ('base_turn', 'три Maxon / USART6', 'поворот, мрад/с', -500, 500),
    20: ('magazine', 'USART3, ID 8', 'абсолютный угол, градусы', 0, 300),
}


def frame(command, payload=b''):
    body = bytes([len(payload) + 2, command]) + payload
    return b'\xff\xff' + body + bytes([(~sum(body)) & 0xff])


class Transport:
    def __init__(self, serial_port, timeout=0.3):
        self.port, self.timeout = serial_port, timeout
        self.lock = threading.Lock()

    def request(self, command, payload=b''):
        with self.lock:
            self.port.write(frame(command, payload))
            self.port.flush()
            deadline, buffer = time.monotonic() + self.timeout, bytearray()
            while time.monotonic() < deadline:
                buffer.extend(self.port.read(64))
                while len(buffer) >= 3:
                    start = buffer.find(b'\xff\xff')
                    if start < 0:
                        buffer[:] = buffer[-1:] if buffer[-1:] == b'\xff' else b''
                        break
                    del buffer[:start]
                    if len(buffer) < 3:
                        break
                    length = buffer[2]
                    if not 2 <= length <= 34:
                        del buffer[0]
                        continue
                    if len(buffer) < length + 3:
                        break
                    packet = bytes(buffer[2:length + 3])
                    del buffer[:length + 3]
                    if sum(packet) & 255 != 255:
                        raise RuntimeError('неверная контрольная сумма ответа')
                    if packet[1] == command:
                        return packet[2:-1]
            raise RuntimeError(f'нет ответа на команду 0x{command:02X}')


@dataclass
class State:
    ready: int
    device: int
    phase: int
    result: int
    value: int
    sequence: int


def decode_state(data):
    if len(data) != 15 or data[:5] != b'EBT1\x04':
        raise RuntimeError('несовместимая прошивка: нужен демо-релиз с EBT1 v4; команды запуска не отправлены')
    state = State(*struct.unpack('<BBBBiH', data[5:]))
    if state.ready not in (0, 1) or (state.device != 0 and state.device not in DEVICES) or state.phase not in range(len(PHASES)) or state.result not in RESULTS:
        raise RuntimeError('несовместимое состояние прошивки')
    return state


def validate(device, value, seconds):
    low, high = DEVICES[device][3:]
    if type(value) is not int or not low <= value <= high or (device in (1, 2, 3, 13, 14, 17, 18, 19) and value == 0):
        raise ValueError(f'значение: {low}..{high}; нулевое движение двигателя не запускается')
    if not math.isfinite(seconds) or not (seconds == 0 or 0.1 <= seconds <= 60):
        raise ValueError('длительность: 0 (до STOP) или 0.1..60 секунд')


class Simulator:
    """Local UI demonstration; never opens a serial port or reports real hardware readings."""
    def __init__(self):
        self.state = State(1, 0, 0, 0, 0, 0)
        self.until = self.feed = 0.0
        self.jog = False
        self.outputs = [1,3,5,2,4,6]
        # Simulated measured positions, never startup targets sent to hardware.
        self.values = {11: 1500, 12: 1500, 15: 80, 16: 148, 20: 150}
        self.lock = threading.Lock()

    def request(self, command, payload=b''):
        with self.lock:
            now = time.monotonic()
            if self.state.phase in (1, 2):
                if not self.jog and now - self.feed >= 1:
                    self.state.phase, self.state.result = 4, 6
                elif now >= self.until:
                    self.state.phase, self.state.result = 3, 1
            if command == STATUS:
                s = self.state
                return b'EBT1\x04' + struct.pack('<BBBBiH', s.ready, s.device, s.phase, s.result, s.value, s.sequence)
            if command in (RUN, JOG):
                device, value, duration = (struct.unpack('<Bi', payload) + (180,)) if command == JOG else struct.unpack('<BiH', payload)
                try:
                    validate(device, value, duration / 1000)
                except (ValueError, KeyError):
                    return b'\x00'
                if self.state.phase in (1, 2) and not (command == JOG and self.jog):
                    return b'\x02'
                self.state = State(1, device, 2, 0, value, (self.state.sequence + 1) & 65535)
                self.jog = command == JOG
                if device in self.values:
                    self.values[device] = value
                self.feed, self.until = now, now + duration / 1000 if duration else float('inf')
                return b'\x01'
            if command == HEARTBEAT:
                self.feed = now
                return b'\x01'
            if command == STOP:
                self.state.phase, self.state.result = 4, 7
                return b'\x01'
            if command == OUTPUTS:
                if len(payload) != 6 or any(not 1 <= p <= 20 for p in payload) or len(set(payload)) != 6:
                    return b'\x00'
                if self.state.phase in (1,2):
                    return b'\x02'
                self.outputs = list(payload)
                return b'\x01'
            if command == PROBE:
                known = payload[1] in ((0x21,0x22,0x23) if payload[0] == 1 else (8,13,106))
                return bytes([1 if known else 4, 0 if known else 1])
            if command == READ:
                if payload[0] == 10:
                    active = self.state.device == 10 and self.state.phase == 2
                    return struct.pack('<Bii', 1, self.state.value if active else 0, 2 if active else 0)
                return struct.pack('<Bii', 1, self.values.get(payload[0], 0), self.outputs[payload[0]-4] if 4 <= payload[0] <= 9 else 0)
            raise RuntimeError('unknown simulated command')


class Console:
    def __init__(self, transport, simulated=False):
        self.transport, self.simulated = transport, simulated
        self.selected = None
        self.active = False
        self.connected = False
        self.closed = threading.Event()
        self.worker = None
        self.io_lock = threading.RLock()

    def state(self):
        return decode_state(self.transport.request(STATUS))

    def connect(self, start_monitor=True):
        # Only a read-only command in a range unused by the previous firmware.
        deadline = time.monotonic() + 3
        while True:
            s = self.state()
            if s.ready:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('прошивка отвечает, но не готова к тестам')
            time.sleep(0.1)
        self.connected = True
        self.active = s.phase in (1, 2, 6)
        if self.active:
            # Do not adopt an old session: stop it explicitly, without enabling anything.
            self.stop()
        if start_monitor:
            self.worker = threading.Thread(target=self.monitor, daemon=True)
            self.worker.start()

    def checked(self, command, payload=b''):
        data = self.transport.request(command, payload)
        if len(data) != 1 or data[0] != 1:
            reason = RESULTS.get(data[0], 'неизвестный ответ') if data else 'пустой ответ'
            raise RuntimeError(reason)

    def stop(self):
        with self.io_lock:
            if not self.connected:
                return
            self.checked(STOP)
            deadline = time.monotonic() + 1
            while self.state().phase != 4:
                if time.monotonic() >= deadline:
                    raise RuntimeError('остановка не подтверждена; проверь питание механизмов')
                time.sleep(0.02)
            self.active = False

    def monitor(self):
        while not self.closed.wait(0.2):
            with self.io_lock:
                if not self.active:
                    continue
                try:
                    self.checked(HEARTBEAT)
                    s = self.state()
                    if s.phase not in (1, 2):
                        self.active = False
                        print(f'\nТест {DEVICES.get(s.device, ("?",))[0]}: {PHASES[s.phase]}, {RESULTS.get(s.result, s.result)}. Выходы отключены.', flush=True)
                except (OSError, RuntimeError) as error:
                    self.active = False
                    print(f'\nСвязь потеряна: {error}. Плата остановит тест по таймауту связи.', flush=True)

    def execute(self, line):
        words = line.strip().split()
        if not words:
            return True
        command, *args = words
        if command in ('quit', 'exit', 'q'):
            return False
        if command in ('help', '?'):
            print('list | select NAME/NUMBER | run VALUE [SECONDS] | read | status | stop | quit')
            print('Пример: select pump1 → run 1 1. Каждый тест сам выключается; stop отключает всё.')
            print('Maxon: TPM; PWM5/6: микросекунды; шаговики: относительные шаги; Dynamixel: абсолютные градусы.')
        elif command == 'list':
            for number, (name, connection, units, low, high) in DEVICES.items():
                print(f'{number:2}  {name:11} {connection:26} {units}; {low}..{high}')
            print('DIO для USART3 принимаем вторым сверху на вашей картинке; электрически не подтверждено.')
        elif command == 'select':
            if len(args) != 1:
                raise ValueError('select NAME или select NUMBER')
            with self.io_lock:
                if self.active:
                    raise RuntimeError('сначала stop или дождись завершения теста')
                candidate = int(args[0]) if args[0].isdigit() else next((n for n, d in DEVICES.items() if d[0] == args[0]), 0)
                if candidate not in DEVICES:
                    raise ValueError('нет такого устройства; list — список')
                self.selected = candidate
            name, connection, units, low, high = DEVICES[self.selected]
            print(f'{name}: {connection}; {units}. Ничего не включено.')
        elif command == 'status':
            s = self.state()
            result = 'тестов ещё не было' if s.phase == 0 else 'ещё выполняется' if s.phase in (1, 2) else RESULTS.get(s.result, s.result)
            print(f'готов={s.ready}, устройство={DEVICES.get(s.device, ("нет",))[0]}, состояние={PHASES[s.phase]}, результат={result}, значение={s.value}')
        elif command == 'stop':
            self.stop()
            print('Остановка подтверждена прошивкой; все управляемые выходы отключены.')
        elif command == 'read':
            if self.selected is None:
                raise ValueError('сначала select NAME')
            data = self.transport.request(READ, bytes([self.selected]))
            if len(data) != 9:
                raise RuntimeError('неверная длина ответа чтения')
            result, value, extra = struct.unpack('<Bii', data)
            if result != 1:
                raise RuntimeError(RESULTS.get(result, str(result)))
            units = 'TPM, ticks' if self.selected <= 3 else 'угол, нагрузка' if self.selected in (15, 16, 20) else 'счётчик выданных шагов' if self.selected in (13, 14) else 'командное состояние выхода'
            print(f'{"СИМУЛЯЦИЯ: " if self.simulated else ""}{units}: {value}, {extra}')
        elif command == 'run':
            if self.selected is None:
                raise ValueError('сначала select NAME')
            if len(args) not in (1, 2):
                raise ValueError('run VALUE [SECONDS], например run 1 1')
            value, seconds = int(args[0]), float(args[1]) if len(args) == 2 else 1.0
            validate(self.selected, value, seconds)
            with self.io_lock:
                if self.active:
                    raise RuntimeError('уже идёт тест; сначала stop')
                self.checked(RUN, struct.pack('<BiH', self.selected, value, round(seconds * 1000)))
                self.active = True
            print(f'Тест {DEVICES[self.selected][0]}: значение {value}, максимум {seconds:g} с. stop — остановить.')
        else:
            raise ValueError('неизвестная команда; help — справка')
        return True

    def close(self):
        self.closed.set()
        if self.worker:
            self.worker.join(timeout=1)
        self.stop()

    def loop(self):
        self.execute('help')
        while True:
            name = DEVICES[self.selected][0] if self.selected else 'select'
            try:
                if not self.execute(input(f'bench[{name}]> ')):
                    break
            except KeyboardInterrupt:
                print('\nSTOP')
                self.stop()
            except EOFError:
                break
            except (ValueError, RuntimeError, OSError) as error:
                print(f'Ошибка: {error}')


class KeyboardPanel:
    """Only real keyboard events renew motion. No background motion resending."""
    RELEASE_SECONDS = 0.16
    ORDER = [17] + list(range(1, 17)) + [20]
    GROUPS = {ord('1'): [17], ord('2'): [1, 2, 3], ord('3'): [4, 5, 6],
              ord('4'): [7, 8, 9], ord('5'): [10], ord('6'): [11, 12],
              ord('7'): [13, 14], ord('8'): [15, 16, 20]}

    def __init__(self, console, clock=time.monotonic):
        self.console, self.clock = console, clock
        self.selected = 17
        self.amount = {1: 10000, 2: 10000, 3: 10000, 10: 10,
                       11: 10, 12: 10, 13: 5, 14: 80, 15: 2, 16: 2, 17: 50, 20: 2}
        self.servo_goal = {11: 1500, 12: 1500}
        self.servo_last_key = {11: None, 12: None}
        self.holding = False
        self.last_key = self.last_status = 0.0
        self.message = 'Готов. Ничего не включено.'
        self.running = True

    @staticmethod
    def motion_key(key):
        return key in (ord('w'), ord('s'), ord('a'), ord('d'), ord('q'), ord('e'),
                       curses.KEY_UP, curses.KEY_DOWN, curses.KEY_LEFT, curses.KEY_RIGHT)

    def stop(self):
        self.holding = False
        self.console.stop()
        self.message = 'STOP: все управляющие выходы отключены.'

    def select(self, device):
        self.stop()
        self.selected = device
        self.message = f'{DEVICES[device][0]} выбран; ничего не включено.'

    def adjust(self, direction):
        self.stop()
        device = self.selected
        if device not in self.amount:
            return
        bounds = ((10, 200, 10) if device == 17 else
                  (1000, 50000, 1000) if device <= 3 else
                  (1, 100, 5) if device == 10 else
                  (1, 50, 1) if device in (11, 12) else
                  (1, 100, 1) if device == 13 else
                  (16, 400, 16) if device == 14 else (1, 5, 1))
        low, high, step = bounds
        self.amount[device] = max(low, min(high, self.amount[device] + direction * step))
        if device == 10:
            self.message = f'Мощность: {self.amount[device]}% PWM; W — пуск, S / Space — стоп.'

    def read(self):
        self.stop()
        data = self.console.transport.request(READ, bytes([self.selected]))
        if len(data) != 9:
            raise RuntimeError('неверный ответ чтения')
        result, value, extra = struct.unpack('<Bii', data)
        if result != 1:
            raise RuntimeError(RESULTS.get(result, str(result)))
        self.message = f'{"СИМУЛЯЦИЯ: " if self.console.simulated else ""}read: {value}, {extra}'

    def move(self, key):
        device = self.selected
        negative = key in (ord('s'), ord('a'), ord('e'), curses.KEY_DOWN, curses.KEY_LEFT)
        sign = -1 if negative else 1
        if device == 17:
            # Body-frame positive Y is left; keep the same conventions as teleop.py.
            if key in (ord('w'), ord('s'), curses.KEY_UP, curses.KEY_DOWN):
                command_device, value = 17, self.amount[17] * (-1 if key in (ord('s'), curses.KEY_DOWN) else 1)
            elif key in (ord('a'), ord('d'), curses.KEY_LEFT, curses.KEY_RIGHT):
                command_device, value = 18, self.amount[17] * (1 if key in (ord('a'), curses.KEY_LEFT) else -1)
            else:
                command_device, value = 19, min(self.amount[17] * 4, 500) * (1 if key == ord('q') else -1)
        else:
            if key in (ord('q'), ord('e'), ord('a'), ord('d')):
                return
            command_device = device
            if 4 <= device <= 10:
                if negative:
                    self.stop()
                    return
                value = 1 if device <= 9 else self.amount[device]
            elif device in (11, 12):
                low, high = DEVICES[device][3:]
                value = max(low, min(high, self.servo_goal[device] + sign * self.amount[device]))
            elif device in (15, 16, 20):
                # Always use measured angle, not a guessed previous goal.
                data = self.console.transport.request(READ, bytes([device]))
                if len(data) != 9 or data[0] != 1:
                    raise RuntimeError('Dynamixel не ответил; движение не запущено')
                angle = struct.unpack('<i', data[1:5])[0]
                if not 0 <= angle <= 300:
                    raise RuntimeError('Dynamixel: некорректный угол; движение не запущено')
                value = max(0, min(300, angle + sign * self.amount[device]))
            else:
                value = sign * self.amount[device]
        validate(command_device, value, 0.18)
        self.console.checked(JOG, struct.pack('<Bi', command_device, value))
        self.last_request = (command_device, value)
        if device in (11, 12):
            self.servo_goal[device] = value
            self.servo_last_key[device] = 'S/−' if negative else 'W/+'
        self.last_key = self.clock()
        self.holding = self.console.active = True
        self.message = f'{DEVICES[command_device][0]}: {value}; нет повтора клавиши → стоп.'

    def control(self, key):
        if key in (ord('x'), 27, 3):
            self.stop()
            self.running = False
        elif key == ord(' '):
            self.stop()
        elif key in self.GROUPS:
            group = self.GROUPS[key]
            device = group[(group.index(self.selected) + 1) % len(group)] if self.selected in group else group[0]
            self.select(device)
        elif key in (9, curses.KEY_BTAB):
            index = self.ORDER.index(self.selected)
            self.select(self.ORDER[(index + (1 if key == 9 else -1)) % len(self.ORDER)])
        elif key in (ord('+'), ord('='), ord('-')):
            self.adjust(1 if key != ord('-') else -1)
        elif key == ord('r'):
            self.read()

    def process(self, keys):
        # Collapse terminal/network bursts: never replay an accumulated motion queue.
        pending = None
        for key in keys:
            if not self.running:
                break
            if self.motion_key(key):
                pending = key
            else:
                pending = None
                self.control(key)
        if pending is not None and self.running:
            self.move(pending)

    def tick(self):
        if self.holding and self.clock() - self.last_key >= self.RELEASE_SECONDS:
            self.stop()
        if self.clock() - self.last_status >= 0.5:
            self.last_status = self.clock()
            state = self.console.state()
            if state.phase == 5:
                self.holding = self.console.active = False
                self.message = 'Ошибка устройства: ' + RESULTS.get(state.result, str(state.result))

    def servo_status(self):
        if self.selected not in (11, 12):
            return ''
        device = self.selected
        last_key = self.servo_last_key[device]
        if last_key is None:
            return 'Серво: команды ещё не было; начальная программная цель 1500 мкс.'
        signal = 'запрошены' if self.holding else 'выключены'
        return f'Цель: {self.servo_goal[device]} мкс | клавиша {last_key} | импульсы {signal}'

    def draw(self, screen):
        screen.erase()
        height, width = screen.getmaxyx()
        name, connection, units, _, _ = DEVICES[self.selected]
        lines = [f'Eurobot — {"СИМУЛЯЦИЯ" if self.console.simulated else "SSH keyboard control"}',
                 f'Выбрано: {name} | {connection}',
                 f'Шаг/скорость: {self.amount.get(self.selected, 1)} | {units}',
                 self.servo_status(),
                 '1 база   2 Maxon 1/2/3   3 насосы 1/2/3   4 клапаны 1/2/3',
                 '5 воздуходуйка   6 серво кубка   7 шаговики   8 Dynamixel',
                 'Повтор цифры — следующее устройство группы. Tab / Shift+Tab — все устройства.',
                 '',
                 'База: W/S или ↑/↓ — вперёд/назад; A/D или ←/→ — влево/вправо; Q/E — поворот.',
                 'Остальные: W/↑/→ — плюс/включить; S/↓/← — минус (насосы/клапаны: выкл).',
                 '+ / - — шаг или скорость; R — чтение; ПРОБЕЛ — стоп; X / Esc — выход.',
                 'Воздуходуйка: + / - мощность на 5% (1–100% PWM), затем W — пуск, S — стоп.',
                 '',
                 'Каждое нажатие даёт короткое движение. Нет автоповтора → стоп ≤180 мс на плате.',
                 'В SSH нет key-up: до первого автоповтора при удержании возможна пауза.',
                 'PWM5/6: первый целевой импульс от 1500 мкс; реальное положение не измеряется.',
                 '', self.message]
        for row, line in enumerate(lines[:height]):
            screen.addnstr(row, 0, line, max(0, width - 1), curses.A_BOLD if row == 1 else 0)
        screen.refresh()

    def run(self, screen):
        try:
            curses.curs_set(0)
        except curses.error:
            pass
        if hasattr(curses, 'set_escdelay'):
            curses.set_escdelay(30)
        screen.keypad(True)
        screen.nodelay(True)
        while self.running:
            try:
                keys = []
                for _ in range(128):
                    key = screen.getch()
                    if key == -1:
                        break
                    keys.append(key + 32 if ord('A') <= key <= ord('Z') else key)
                self.process(keys)
                self.tick()
            except (ValueError, RuntimeError, OSError) as error:
                self.holding = self.console.active = False
                try:
                    self.console.stop()
                except (RuntimeError, OSError):
                    pass
                self.message = f'Ошибка: {error}; движение не продлевается.'
            self.draw(screen)
            time.sleep(0.01)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='например /dev/ttyUSB0 или /dev/serial/by-id/...')
    parser.add_argument('--baudrate', type=int, default=921600)
    parser.add_argument('--timeout', type=float, default=0.3)
    parser.add_argument('--list', action='store_true', help='показать USB-UART порты')
    parser.add_argument('--keyboard', action='store_true', help='прежний экран клавиш вместо меню')
    parser.add_argument('--bench', action='store_true', help='диагностика и отдельные тесты устройств')
    parser.add_argument('--settings', help='путь к JSON-настройкам пульта')
    parser.add_argument('--line', action='store_true', help='старый построчный режим select/run, вместо клавиш')
    parser.add_argument('--simulate', action='store_true', help='симуляция пульта без платы и движения')
    args = parser.parse_args()
    if sum((args.line, args.keyboard, args.bench)) > 1:
        parser.error('выберите один режим: --bench, --keyboard или --line')
    normal = not (args.line or args.keyboard or args.bench)
    if normal:
        from control_panel import Controller, ControlPanel, Simulator as ControlSimulator
    if not 0.05 <= args.timeout <= 0.4:
        parser.error('--timeout: 0.05..0.4 секунд, чтобы не задерживать heartbeat')
    port = None
    if args.simulate:
        transport = ControlSimulator() if normal else Simulator()
        print('СИМУЛЯЦИЯ: плата не подключается, показания не являются измерениями.')
    else:
        try:
            import serial
            from serial.tools import list_ports
        except ImportError:
            parser.error('нужен pyserial: python3 -m pip install pyserial')
        ports = list(list_ports.comports())
        if args.list:
            for item in ports:
                print(item.device, item.description)
            return
        port_name = args.port
        if not port_name:
            if len(ports) != 1:
                parser.error('укажи --port; --list показывает доступные порты')
            port_name = ports[0].device
        # Configure control lines before opening: do not deliberately reset the STM32.
        port = serial.Serial(port=None, baudrate=args.baudrate, timeout=0.01, write_timeout=0.3, exclusive=True)
        port.dtr = port.rts = False
        port.port = port_name
        port.open()
        port.reset_input_buffer()
        transport = Transport(port, args.timeout)
        print(f'Порт {port_name}, {args.baudrate} бод. Проверка версии прошивки…')
    console = Controller(transport, args.simulate) if normal else Console(transport, args.simulate)

    def terminate(signum, _frame):
        raise SystemExit(128 + signum)

    for sig in (signal.SIGTERM, getattr(signal, 'SIGHUP', signal.SIGTERM)):
        signal.signal(sig, terminate)
    try:
        console.connect(start_monitor=args.line)
        if args.line:
            print('Плата готова. Устройства не запускаются при открытии пульта.')
            console.loop()
        else:
            if not sys.stdin.isatty():
                raise RuntimeError('для клавиш нужен терминал: ssh -t; для команд из файла используйте --line')
            if args.keyboard:
                panel = KeyboardPanel(console)
            else:
                from pathlib import Path
                root = Path(__file__).resolve().parents[1]
                suffix = '.simulated.json' if args.simulate else '.json'
                settings_path = Path(args.settings) if args.settings else root / (('control_settings' if normal else 'bench_settings') + suffix)
                if normal:
                    panel = ControlPanel(console, settings_path, legacy_path=root / ('bench_settings' + suffix))
                else:
                    from bench_menu import MenuPanel
                    panel = MenuPanel(console, settings_path)
            curses.wrapper(panel.run)
    finally:
        try:
            console.close()
        finally:
            if port:
                port.close()


if __name__ == '__main__':
    sys.modules.setdefault('bench_console', sys.modules[__name__])
    try:
        main()
    except (OSError, RuntimeError, KeyboardInterrupt) as error:
        print(f'Ошибка: {error}', file=sys.stderr)
        sys.exit(1)
