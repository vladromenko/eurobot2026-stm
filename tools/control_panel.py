"""Independent, keyboard-only SSH control. No outputs start when the panel opens."""
import curses
from dataclasses import dataclass
import struct
import time

import bench_console as bench
import bench_settings as settings

STATUS, SET, JOG, DRIVE, STOP = range(0x78, 0x7d)
DEFAULT_BLOWER = 75  # main 332530a: IMPELLER_DEFAULT_DUTY_PCT
MASK = (1 << 20) - 1


def bit(device):
    return 1 << (device - 1)


@dataclass
class State:
    ready: int
    active: int
    faults: int
    last_device: int
    result: int
    stopping: int


def decode(data):
    if len(data) != 17 or data[:5] != b'EBM1\x02':
        raise RuntimeError('Нужна новая прошивка рабочего пульта EBM1 v2; запуск не отправлен.')
    state = State(*struct.unpack('<BIIBBB', data[5:]))
    if state.ready not in (0, 1) or state.stopping not in (0, 1) or state.active & ~MASK or state.faults & ~MASK or state.last_device > 20 or state.result not in bench.RESULTS:
        raise RuntimeError('Некорректное состояние рабочего пульта')
    return state


class Rejected(RuntimeError):
    """One rejected command does not cancel unrelated mechanisms."""


class Controller:
    def __init__(self, transport, simulated=False):
        self.transport, self.simulated = transport, simulated
        self.connected = False
        self.snapshot = State(0, 0, 0, 0, 0, 0)

    def state(self):
        self.snapshot = decode(self.transport.request(STATUS))
        return self.snapshot

    def checked(self, command, payload=b''):
        reply = self.transport.request(command, payload)
        if len(reply) != 1:
            raise RuntimeError('Неверная длина подтверждения')
        if reply != b'\x01':
            raise Rejected(bench.RESULTS.get(reply[0], 'неизвестный ответ'))

    def connect(self, start_monitor=False):
        deadline = time.monotonic() + 3
        while not self.state().ready:
            if time.monotonic() >= deadline:
                raise RuntimeError('Плата ещё не готова')
            time.sleep(0.05)
        self.connected = True
        if self.snapshot.active or self.snapshot.stopping:
            self.stop()  # Never adopt another session's active outputs.

    def set(self, device, value):
        bench.validate(device, value, 0)
        self.checked(SET, struct.pack('<Bi', device, value))
        self.snapshot.active |= bit(device)

    def jog(self, device, value):
        bench.validate(device, value, .18)
        self.checked(JOG, struct.pack('<Bi', device, value))
        self.snapshot.active |= bit(device)

    def drive(self, forward, left, rotate):
        self.checked(DRIVE, struct.pack('<hhh', forward, left, rotate))
        self.snapshot.active |= bit(17)

    def read(self, device):
        reply = self.transport.request(bench.READ, bytes([device]))
        if len(reply) != 9:
            raise RuntimeError('Неверная длина чтения')
        result, value, extra = struct.unpack('<Bii', reply)
        if result != 1:
            raise Rejected(bench.RESULTS.get(result, str(result)))
        return value, extra

    def stop(self, device=0):
        if self.connected:
            self.checked(STOP, bytes([device]))
            mask = MASK if not device else bit(17 if device in (17, 18, 19) else device)
            deadline = time.monotonic() + 1
            while True:
                state = self.state()
                if not state.active & mask and (device or not state.stopping):
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError('Остановка не подтверждена')
                time.sleep(.01)

    def close(self):
        self.stop()


class Simulator:
    """Independent channels with the same heartbeat and real-key leases, no serial IO."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.snapshot = State(1, 0, 0, 0, 0, 0)
        self.values = {11: 1500, 12: 1500, 15: 80, 16: 148, 20: 150}
        self.deadlines = {}
        self.feed = clock()
        self.outputs = [1, 3, 5, 2, 4, 6]

    def request(self, command, payload=b''):
        now, s = self.clock(), self.snapshot
        for device, deadline in list(self.deadlines.items()):
            if now >= deadline:
                s.active &= ~bit(device)
                del self.deadlines[device]
        if s.active and now - self.feed >= 1:
            s.faults |= s.active
            s.active = 0
            s.result = 6
        if command == STATUS:
            return b'EBM1\x02' + struct.pack('<BIIBBB', s.ready, s.active, s.faults, s.last_device, s.result, s.stopping)
        if command == bench.HEARTBEAT:
            self.feed = now
            return b'\x01'
        if command == STOP:
            device = payload[0]
            mask = MASK if not device else bit(17 if device in (17,18,19) else device)
            s.active &= ~mask
            s.faults &= ~mask
            s.result = 7
            return b'\x01'
        if command in (SET, JOG):
            device, value = struct.unpack('<Bi', payload)
            try:
                bench.validate(device, value, 0)
            except (ValueError, KeyError):
                return b'\x00'
            if device in (17,18,19) or ((command == JOG) != (device <= 3)):
                return b'\x00'
            if device <= 3 and s.active & bit(17):
                return b'\x02'
            self.feed = now
            self.values[device] = self.values.get(device, 0) + value if device in (13,14) else value
            s.active |= bit(device)
            s.faults &= ~bit(device)
            s.last_device, s.result = device, 1
            if command == JOG or device in (13,14):
                self.deadlines[device] = now + .18
            return b'\x01'
        if command == DRIVE:
            forward, left, rotate = struct.unpack('<hhh', payload)
            if abs(forward) > 200 or abs(left) > 200 or abs(rotate) > 500:
                return b'\x00'
            if s.active & 7:
                return b'\x02'
            self.feed = now
            s.active = s.active | bit(17) if any((forward,left,rotate)) else s.active & ~bit(17)
            self.deadlines[17] = now + .18
            self.values.update({17: forward, 18: left, 19: rotate})
            return b'\x01'
        if command == bench.OUTPUTS:
            if s.active:
                return b'\x02'
            if len(payload) != 6 or len(set(payload)) != 6 or any(not 1 <= p <= 20 for p in payload):
                return b'\x00'
            self.outputs = list(payload)
            return b'\x01'
        if command == bench.PROBE:
            known = payload[1] in ((0x22,0x21,0x23) if payload[0] == 1 else (8,13,106))
            return bytes([1,0]) if known else bytes([4,1])
        if command == bench.READ:
            device = payload[0]
            active = bool(s.active & bit(17 if device in (17,18,19) else device))
            value = self.values.get(device, 0)
            if device in (11,12) or device <= 10 or device in (17,18,19):
                value = value if active else 0
            extra = self.outputs[device-4] if device in settings.OUTPUT_DEVICES else 2 if device == 10 and active else 0
            return struct.pack('<Bii', 1, value, extra)
        raise RuntimeError('Неизвестная команда симуляции')


class ControlPanel:
    GROUPS = {**bench.KeyboardPanel.GROUPS, ord('1'): [17,18,19]}
    CUP_KEYS = {ord('h'): 11, ord('n'): 12, ord('m'): 14}
    ORDER = [17, 18, 19] + list(range(1,17)) + [20]
    MOTION = {ord('w'):(1,0,0), ord('s'):(-1,0,0), ord('a'):(0,1,0),
              ord('d'):(0,-1,0), ord('q'):(0,0,1), ord('e'):(0,0,-1)}

    def __init__(self, control, path, clock=time.monotonic, legacy_path=None):
        self.control, self.path, self.clock = control, path, clock
        self.profiles = settings.load(path if path.exists() or legacy_path is None else legacy_path)
        if not path.exists():
            self.profiles[10]['value'] = DEFAULT_BLOWER
        self.selected = 20
        self.running, self.dirty = True, False
        self.last_heartbeat = self.last_status = self.last_save = clock()
        self.message = 'Готов. Выходы выключены. Space — общий STOP.'
        self.edit_buffer = None
        self.control.checked(bench.OUTPUTS, bytes(self.profiles[d]['output'] for d in settings.OUTPUT_DEVICES))

    def persist(self):
        settings.save(self.path, self.profiles)
        self.dirty = False

    def select(self, device):
        self.selected = device  # Selection never interrupts independent channels.
        self.message = f'Выбрано {bench.DEVICES[device][0]}; остальные устройства сохраняют состояние.'

    def read(self, device=None):
        device = self.selected if device is None else device
        value, extra = self.control.read(device)
        self.message = f'{bench.DEVICES[device][0]}: {value}, {extra}'
        return value

    def start(self, device, value=None):
        value = self.profiles[device]['value'] if value is None else value
        if device <= 3 or device in (17,18,19):
            self.message = 'Колёса: удерживайте W/A/S/D/Q/E; отдельный Maxon — стрелки ↑/↓.'
        elif value is None:
            self.message = 'Цель не задана. R — прочитать; G — задать угол; Shift+J/L — сохранить magazine.'
        else:
            self.control.set(device, value)
            if device in (11,12,15,16,20):
                self.profiles[device]['value'] = value
                self.dirty = True
            self.message = f'{bench.DEVICES[device][0]}: команда {value}'

    def endpoint(self, device, field):
        value = self.profiles[device][field]
        if value is None:
            self.message = f'{bench.DEVICES[device][0]}: позиция {field} не настроена; движение не отправлено.'
        else:
            self.start(device, value)

    def capture(self, field):
        value = self.control.read(20)[0]
        self.profiles = settings.updated(self.profiles, 20, field, value)
        self.persist()
        self.message = f'magazine: {field} = {value}°. Сохранено без движения.'

    def move_selected(self, direction, step=None):
        d, c = self.selected, self.profiles[self.selected]
        direction *= -1 if c['invert'] else 1
        if d <= 3:
            self.control.jog(d, direction * c['step'])
        elif d in (13,14):
            self.control.set(d, direction * c['step'])
        elif d in (11,12,15,16,20):
            value = self.control.read(d)[0] if d in (15,16,20) else c['value']
            low, high = settings.bounds(d)
            if value is None or not low <= value <= high:
                raise Rejected('Нет корректного исходного положения')
            increment = c['step'] if step is None else step
            self.start(d, max(low, min(high, value + direction * increment)))
        elif d <= 10:
            if direction > 0:
                self.start(d)
            else:
                self.control.stop(d)

    def power(self, delta, apply=True):
        value = max(1, min(100, self.profiles[10]['value'] + delta * 5))
        self.profiles = settings.updated(self.profiles, 10, 'value', value)
        self.dirty = True
        if apply and self.control.state().active & bit(10):
            self.control.set(10, value)
        self.message = f'Воздуходуйка: {value}% PWM; U — включить, O — выключить.'

    def adjust(self, direction):
        d = self.selected
        if d == 10:
            self.power(direction)
        elif d not in settings.OUTPUT_DEVICES:
            low, high, increment = ((1000,50000,1000) if d <= 3 else (1,50,1) if d in (11,12)
                                    else (1,100,1) if d == 13 else (16,400,16) if d == 14
                                    else (10,200,10) if d in (17,18) else (25,500,25) if d == 19 else (1,5,1))
            step = max(low, min(high, self.profiles[d]['step'] + direction * increment))
            self.profiles = settings.updated(self.profiles, d, 'step', step)
            self.dirty = True

    def process(self, keys):
        # A buffered emergency key takes priority over every other key in this batch.
        if any(key in (ord(' '), 3) for key in keys):
            self.edit_buffer = None
            self.control.stop()
            self.message = 'STOP: всё выключено.'
            return
        if self.edit_buffer is None and any(key in (ord('x'), 27) for key in keys):
            self.control.stop()
            self.running = False
            return
        motion, movement = None, None
        actions, power_delta = {}, 0
        captures, read_device = set(), None
        for key in keys:
            if not self.running:
                break
            if key in (ord(' '), 3):
                motion = movement = None
                actions.clear(); power_delta = 0; self.edit_buffer = None
                self.control.stop(); self.message = 'STOP: всё выключено.'
            elif key in (ord('x'), 27) and self.edit_buffer is None:
                motion = movement = None
                actions.clear(); power_delta = 0
                self.control.stop(); self.running = False
            elif self.edit_buffer is not None:
                if key == 27:
                    self.edit_buffer = None
                elif key in (10,13,curses.KEY_ENTER):
                    value = int(self.edit_buffer)
                    field = 'step' if self.selected in (1,2,3,17,18,19) else 'value'
                    self.profiles = settings.updated(self.profiles, self.selected, field, value)
                    self.edit_buffer = None; self.persist()
                    self.message = 'Параметр сохранён без движения. Механизм — Enter; колёса — клавиши движения.'
                elif key in (8,127,curses.KEY_BACKSPACE):
                    self.edit_buffer = self.edit_buffer[:-1]
                elif 0 <= key < 128 and chr(key) in '-0123456789' and len(self.edit_buffer) < 10:
                    self.edit_buffer += chr(key)
            elif key in self.MOTION:
                motion = self.MOTION[key]
            elif key in (curses.KEY_UP,curses.KEY_DOWN):
                movement = (1 if key == curses.KEY_UP else -1, None)
                actions.pop(self.selected, None)
            elif self.selected == 20 and key in (ord('t'), ord('y')):
                movement = (1 if key == ord('y') else -1, 10)
                actions.pop(20, None)
            elif self.selected == 20 and key == ord('z'):
                movement = None
                actions[20] = 300
            elif key in self.CUP_KEYS:
                self.select(self.CUP_KEYS[key])
                movement = None
            elif key in self.GROUPS:
                group = self.GROUPS[key]
                self.select(group[(group.index(self.selected)+1)%len(group)] if self.selected in group else group[0])
                movement = None
            elif key in (9,curses.KEY_BTAB):
                self.select(self.ORDER[(self.ORDER.index(self.selected)+(1 if key==9 else -1))%len(self.ORDER)])
                movement = None
            elif key in (ord('u'),ord('o')):
                actions[10] = self.profiles[10]['value'] if key == ord('u') else None
            elif key in (ord('i'),ord('k'),ord('p'),ord(';')):
                group = (4,5,6) if key in (ord('i'),ord('k')) else (7,8,9)
                for d in group:
                    actions[d] = 1 if key in (ord('i'),ord('p')) else None
            elif key in (ord('j'),ord('l')):
                field = 'close' if key == ord('j') else 'open'
                value = self.profiles[20][field]
                if value is None:
                    self.message = f'magazine: {field} не настроено. Непроверенные 180° не подставляются.'
                else:
                    actions[20] = value
                    if self.selected == 20:
                        movement = None
            elif key in (ord('J'),ord('L')):
                captures.add('close' if key == ord('J') else 'open')
            elif key in (ord('['),ord(']')):
                power_delta += 1 if key == ord(']') else -1
            elif key in (ord('+'),ord('-')):
                if self.selected == 10:
                    power_delta += 1 if key == ord('+') else -1
                else:
                    self.adjust(1 if key == ord('+') else -1)
            elif key in (ord('9'),ord('0')):
                direction = 1 if key == ord('0') else -1
                step = max(10, min(200, self.profiles[17]['step'] + 10 * direction))
                self.profiles[17]['step'] = self.profiles[18]['step'] = step
                turn = self.profiles[19]['step'] + 25 * direction
                self.profiles[19]['step'] = max(25, min(500, turn))
                self.dirty = True
            elif key == ord('b'):
                actions[17] = None; motion = None
            elif key == ord('f'):
                actions[self.selected] = None; movement = None
                if self.selected in (17,18,19):
                    motion = None
            elif key == ord('r'):
                read_device = self.selected
            elif key == ord('g'):
                self.edit_buffer = ''; motion = movement = None
            elif key == ord('v'):
                self.profiles = settings.updated(self.profiles, self.selected, 'invert', not self.profiles[self.selected]['invert'])
                self.dirty = True
            elif key in (10,13,curses.KEY_ENTER):
                value = self.profiles[self.selected]['value']
                if value is None:
                    self.message = 'Цель не задана. R — прочитать; G — задать угол.'
                else:
                    movement = None
                    actions[self.selected] = value
            elif key in (ord(','),ord('.')):
                value = self.profiles[self.selected]['close' if key == ord(',') else 'open']
                if value is None:
                    self.message = 'Сохранённая позиция не настроена; движение не отправлено.'
                else:
                    movement = None
                    actions[self.selected] = value
        if self.running:
            if read_device is not None:
                self.read(read_device)
            for field in sorted(captures):
                self.capture(field)
        if power_delta and self.running:
            self.power(power_delta, apply=10 not in actions)
            if 10 in actions and actions[10] is not None:
                actions[10] = self.profiles[10]['value']
        for device, value in actions.items():
            try:
                if value is None:
                    self.control.stop(device)
                else:
                    self.start(device, value)
            except Rejected as error:
                self.message = f'{bench.DEVICES[device][0]}: {error}'
        if movement is not None and self.running:
            try:
                self.move_selected(*movement)
            except Rejected as error:
                self.message = str(error)
        if motion is not None and self.running:
            vector = [direction * self.profiles[d]['step'] * (-1 if self.profiles[d]['invert'] else 1)
                      for d, direction in zip((17,18,19), motion)]
            self.control.drive(*vector)

    def tick(self):
        now = self.clock()
        if self.control.snapshot.active and now - self.last_heartbeat >= .2:
            self.control.checked(bench.HEARTBEAT); self.last_heartbeat = now
        if now - self.last_status >= .2:
            self.last_status = now
            previous = self.control.snapshot.faults
            state = self.control.state()
            if state.faults and state.faults != previous:
                self.message = f'{bench.DEVICES.get(state.last_device, ("Все устройства",))[0]}: {bench.RESULTS[state.result]}'
        if self.dirty and now - self.last_save >= 1:
            self.persist(); self.last_save = now

    def draw(self, screen):
        screen.erase(); height, width = screen.getmaxyx()
        s, c = self.control.snapshot, self.profiles[self.selected]
        active = ', '.join(bench.DEVICES[d][0] for d in bench.DEVICES if s.active & bit(d)) or 'всё выключено'
        faults = ', '.join(bench.DEVICES[d][0] for d in bench.DEVICES if s.faults & bit(d)) or 'нет'
        lines = [f'EUROBOT — РУЧНОЕ УПРАВЛЕНИЕ | {"СИМУЛЯЦИЯ" if self.control.simulated else "ПЛАТА"}',
                 f'Работают / в очереди: {active}',
                 f'Каналы с ошибкой: {faults}',
                 f'База X/Y: {self.profiles[17]["step"]}/{self.profiles[18]["step"]} мм/с | Q/E: {self.profiles[19]["step"]} мрад/с | воздуходуйка: {self.profiles[10]["value"]}%', '',
                 'ЛЕВАЯ РУКА                     ПРАВАЯ РУКА',
                 'W/A/S/D — ехать, Q/E — поворот   U / O — воздуходуйка вкл / выкл',
                 '9 / 0 — езда и поворот − / +    [ / ] — мощность воздуходуйки − / +',
                 'B — остановить только колёса    J / L — magazine: позиция 1 / 2',
                 'SPACE — ОСТАНОВИТЬ ВСЁ          I / K — насосы 1–3 вкл / выкл',
                 'X / Esc — STOP и выход          P / ; — клапаны 1–3 вкл / выкл', '',
                 f'magazine J={self.profiles[20]["close"]}°; L={self.profiles[20]["open"]}° (None = не настроено)',
                 'Shift+J / Shift+L — сохранить измеренный угол magazine, без движения',
                 'Выбран magazine: T / Y — шаг −/+10°, Z — абсолютные 300°',
                 'H — захват кубка | N — полка | M — лифт кубка | ↑/↓ — подстройка',
                 '1 база | 2 Maxon | 3 насосы | 4 клапаны | 5 blower | 6 RC | 7 лифты | 8 DXL',
                 f'Выбрано: {bench.DEVICES[self.selected][0]} — {bench.DEVICES[self.selected][1]}',
                 f'Цель: {c["value"]}; шаг ↑/↓: {c["step"]}; инверсия: {c["invert"]}',
                 'Tab — выбрать; ↑/↓ — подстройка/ход; Enter — пуск; F — стоп выбранного',
                 'G — задать цель; R — чтение; +/− — шаг; V — инверсия; ,/. — сохранённые позиции',
                 'Езда — по повторам клавиши; heartbeat не удерживает колёса без клавиш.',
                 f'Ввод значения: {self.edit_buffer}' if self.edit_buffer is not None else self.message]
        for row, line in enumerate(lines[:height]):
            screen.addnstr(row, 0, line, max(1,width-1), curses.A_BOLD if row in (0,17) else curses.A_NORMAL)
        screen.refresh()

    def run(self, screen):
        try:
            curses.curs_set(0)
        except curses.error:
            pass
        screen.keypad(True); screen.nodelay(True)
        if hasattr(curses, 'set_escdelay'):
            curses.set_escdelay(30)
        try:
            while self.running:
                keys = []
                for _ in range(128):
                    key = screen.getch()
                    if key == -1:
                        break
                    keys.append(key)
                try:
                    self.process(keys)
                except (ValueError, Rejected) as error:
                    self.message = str(error)
                # A rejected device command must not starve other channels' heartbeat.
                self.tick()
                self.draw(screen)
                time.sleep(.01)
        finally:
            if self.dirty:
                self.persist()
