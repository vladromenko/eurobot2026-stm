"""Device menu and calibration editor for the SSH bench application."""
import curses
import struct
import time
from bench_console import KeyboardPanel, DEVICES, RUN, READ, HEARTBEAT, OUTPUTS, PROBE, PHASES, RESULTS, validate
import bench_settings as settings


class MenuPanel(KeyboardPanel):
    def __init__(self, console, path, clock=time.monotonic):
        super().__init__(console, clock)
        self.ORDER = [17,18,19] + list(range(1,17)) + [20]
        self.path = path
        self.profiles = settings.load(path)
        self.page = 'devices'
        self.action_index = 0
        self.last_heartbeat = 0
        self.dirty = False
        self.report = []
        self.sync()
        self.apply_outputs(self.profiles)

    def sync(self):
        for device, config in self.profiles.items():
            self.amount[device] = config['value'] if device == 10 else config['step']
            if device in self.servo_goal:
                self.servo_goal[device] = config['value']

    def apply_outputs(self, profiles):
        self.console.checked(OUTPUTS, bytes(profiles[d]['output'] for d in settings.OUTPUT_DEVICES))

    def persist(self):
        settings.save(self.path, self.profiles)
        self.dirty = False

    def stop(self):
        super().stop()
        if getattr(self, 'dirty', False):
            self.persist()

    def select(self, device):
        self.stop()
        self.selected = device
        self.action_index = 0
        self.sync()
        self.message = f'{DEVICES[device][0]} выбран; выход выключен.'

    def change(self, field, value):
        self.stop()
        candidate = settings.updated(self.profiles, self.selected, field, value)
        if field == 'output':
            self.apply_outputs(candidate)
        self.profiles = candidate
        self.sync()
        self.persist()
        self.message = 'Настройка сохранена; устройство не запущено.'

    def start(self, value=None):
        self.stop()
        config = self.profiles[self.selected]
        value = config['value'] if value is None else value
        if value is None:
            self.message = 'Сначала прочитайте угол и задайте целевое положение или подстройте W/S.'
            return
        if config['invert'] and self.selected in (1,2,3,13,14,17,18,19):
            value = -value
        validate(self.selected, value, config['duration'])
        self.console.checked(RUN, struct.pack('<BiH', self.selected, value, round(config['duration'] * 1000)))
        self.console.active = True
        if self.selected in (11,12,15,16,20):
            self.profiles[self.selected]['value'] = value
            if self.selected in self.servo_goal:
                self.servo_goal[self.selected] = value
            self.dirty = True
            self.persist()
        self.holding = False
        self.last_heartbeat = self.clock()
        self.message = 'ВКЛ: до STOP' if config['duration'] == 0 else f'Запущено на {config["duration"]:g} с.'

    def adjust_power(self, direction):
        value = max(1, min(100, self.profiles[10]['value'] + direction * 5))
        self.change('value', value)
        self.message = f'Мощность: {value}% PWM; выход выключен. ВКЛЮЧИТЬ или W — пуск.'

    def move(self, key):
        if self.console.active and not self.holding:
            self.stop()
        if self.profiles[self.selected]['invert']:
            swap = {ord('w'):ord('s'),ord('s'):ord('w'),ord('a'):ord('d'),ord('d'):ord('a'),ord('q'):ord('e'),ord('e'):ord('q')}
            key = swap.get(key,key)
        super().move(key)
        if self.holding and self.selected in (11,12,15,16,20):
            self.profiles[self.selected]['value'] = self.last_request[1]
            self.dirty = True

    def capture(self, field):
        self.stop()
        if self.selected in (15,16,20):
            result, value, _ = struct.unpack('<Bii', self.console.transport.request(READ, bytes([self.selected])))
            if result != 1:
                raise RuntimeError(RESULTS.get(result,str(result)))
        else:
            value = self.profiles[self.selected]['value']
        self.change(field, value)
        self.message = f'{field}: сохранено {value}; новое движение не запускалось.'

    def step_id8_for_test(self, key):
        if self.selected != 20:
            return
        self.stop()
        # A quick test does not change the stored target, presets, or W/S step.
        original_step = self.amount[20]
        self.amount[20] = 10
        try:
            super().move(key)
        finally:
            self.amount[20] = original_step

    def diagnostics(self):
        self.stop()
        self.report = []
        if self.selected <= 3 or self.selected in (17,18,19):
            for number, address in ((1,0x22),(2,0x21),(3,0x23)):
                reply = self.console.transport.request(PROBE, bytes([1,address]))
                result, value, ticks = struct.unpack('<Bii', self.console.transport.request(READ, bytes([number])))
                probe_ok = reply == bytes([1, 0])
                self.report.append(f'maxon{number}, ID 0x{address:02X} ({address} dec): '
                                   f'опрос={"OK" if probe_ok else "нет ответа"}, read={RESULTS.get(result,result)}')
                if result == 1:
                    self.report.append(f'  TPM={value}, encoder ticks={ticks}')
                elif not probe_ok:
                    self.report.append('  НЕТ СВЯЗИ: проверьте питание, A/B/GND, адрес и 2 Мбит/с.')
                else:
                    self.report.append('  Контроллер отвечает, но скорость/энкодер прочитать не удалось.')
            self.report.append('Проверка возможных ID 21/22/23 в ДЕСЯТИЧНОМ виде:')
            for address in (21,22,23):
                reply = self.console.transport.request(PROBE, bytes([1,address]))
                self.report.append(f'  ID {address} dec (0x{address:02X}): ответ {reply.hex()}')
            self.report += ['Кабель к 0x21 и далее цепочкой — одна общая RS-485 шина.',
                            'Успешный опрос подтверждает обмен, но не вращение колеса.']
        elif self.selected in (15,16,20):
            address = {15: 13, 16: 106, 20: 8}[self.selected]
            reply = self.console.transport.request(PROBE,bytes([2,address]))
            self.report.append(f'USART3, ID {address}: ответ {reply.hex()}')
        else:
            result, value, output = struct.unpack('<Bii', self.console.transport.request(READ,bytes([self.selected])))
            self.report.append(f'Командное состояние: {value}; результат {RESULTS.get(result,result)}')
            if self.selected in settings.OUTPUT_DEVICES:
                self.report += [f'Фактическое назначение в STM32: Power Output {output}.',
                                'Это состояние управляющего выхода, а не измерение работы насоса.',
                                'Для pump3 по умолчанию PO5; в меню можно выбрать свободный выход.']
        self.page = 'diagnostics'

    def actions(self):
        d, c = self.selected, self.profiles[self.selected]
        units = 'мкс' if d in (11,12) else 'градусы' if d in (15,16,20) else 'шаги' if d in (13,14) else '% PWM' if d == 10 else 'TPM' if d <= 3 else 'мм/с' if d in (17,18) else 'мрад/с' if d == 19 else '1=вкл'
        label = 'Мощность' if d == 10 else 'Значение'
        value = c['value'] if c['value'] is not None else 'не задано'
        rows = [('start','ВКЛЮЧИТЬ / выполнить'),('stop','ВЫКЛЮЧИТЬ / STOP'),
                ('value',f'{label}: {value} {units}'),
                ('duration',f'Время: {c["duration"]:g} с (0 = до STOP)')]
        if d == 10:
            rows += [('power_up','Увеличить мощность на 5% (+)'),
                     ('power_down','Уменьшить мощность на 5% (−)')]
        if d not in range(4,11):
            rows.append(('step',f'Параметр W/S: {c["step"]}'))
        if d not in range(4,11):
            rows.append(('invert',f'Направление W/S: {"обратное (−)" if c["invert"] else "прямое (+)"}'))
        if d in settings.OUTPUT_DEVICES:
            rows.append(('output',f'Power Output: {c["output"]}'))
        if d in (11,12,15,16,20):
            rows += [('open',f'ОТКРЫТЬ: {c["open"] if c["open"] is not None else "не настроено"}'),
                     ('close',f'ЗАКРЫТЬ: {c["close"] if c["close"] is not None else "не настроено"}'),
                     ('set_open','Запомнить текущую позицию как ОТКРЫТО'),
                     ('set_close','Запомнить текущую позицию как ЗАКРЫТО')]
        if d == 20:
            rows += [('id8_plus', 'Тест ID 8 без тяги: шаг +10°'),
                     ('id8_minus', 'Тест ID 8 без тяги: шаг −10°')]
        return rows + [('read','Прочитать состояние'),('probe','Диагностика связи / выхода'),('back','Назад к устройствам')]

    def edit(self, screen, field):
        self.stop()
        height,width=screen.getmaxyx()
        prompt = f'{field}: число, Enter сохранить (0 секунд = до STOP): '
        try:
            screen.nodelay(False);curses.echo();curses.curs_set(1)
            screen.move(height-2,0);screen.clrtoeol();screen.addnstr(prompt,max(1,width-20))
            raw=screen.getstr(16).decode().strip()
        finally:
            curses.noecho();curses.curs_set(0);screen.nodelay(True)
        if raw:
            value=float(raw) if field=='duration' else int(raw)
            self.change(field,value)

    def activate(self, screen):
        action=self.actions()[self.action_index][0]
        if action=='start':self.start()
        elif action=='stop':self.stop()
        elif action in ('power_up','power_down'):self.adjust_power(1 if action=='power_up' else -1)
        elif action=='invert':self.change('invert',not self.profiles[self.selected]['invert'])
        elif action in ('value','duration','step','output'):self.edit(screen,action)
        elif action in ('open','close'):
            endpoint=self.profiles[self.selected][action]
            if endpoint is None:
                self.message='Сначала подстройте W/S, затем «Запомнить ... как ОТКРЫТО/ЗАКРЫТО».'
            else:self.start(endpoint)
        elif action in ('set_open','set_close'):self.capture(action[4:])
        elif action in ('id8_plus', 'id8_minus'):
            # Repeated Enter after a test points to read-only status.
            self.action_index = next(i for i, (name, _) in enumerate(self.actions()) if name == 'read')
            self.step_id8_for_test(ord('w') if action == 'id8_plus' else ord('s'))
        elif action=='read':self.read()
        elif action=='probe':self.diagnostics()
        elif action=='back':self.stop();self.page='devices'

    def handle(self, screen, key):
        if key in (ord('x'),3):self.stop();self.running=False;return
        if key==ord(' '):self.stop();return
        if key in (27,curses.KEY_LEFT):self.stop();self.page='devices';return
        if self.page=='diagnostics':
            if key in (10,13,curses.KEY_ENTER):self.page='device'
            return
        if self.page=='devices':
            if key in (curses.KEY_UP,curses.KEY_DOWN,9):
                index=self.ORDER.index(self.selected)
                self.select(self.ORDER[(index+(-1 if key==curses.KEY_UP else 1))%len(self.ORDER)])
            elif key in self.GROUPS:
                group=self.GROUPS[key]
                self.select(group[(group.index(self.selected)+1)%len(group)] if self.selected in group else group[0])
            elif key in (10,13,curses.KEY_ENTER):self.page='device';self.action_index=0
            return
        if key in (curses.KEY_UP,curses.KEY_DOWN):
            self.action_index=(self.action_index+(-1 if key==curses.KEY_UP else 1))%len(self.actions())
        elif self.selected == 10 and key in (ord('+'),ord('='),ord('-')):
            self.adjust_power(1 if key != ord('-') else -1)
        elif key in (10,13,curses.KEY_ENTER):self.activate(screen)
        elif self.motion_key(key):self.move(key)
        elif key==ord('r'):self.read()

    def tick(self):
        if self.holding and self.clock()-self.last_key>=self.RELEASE_SECONDS:self.stop()
        if self.console.active and not self.holding and self.clock()-self.last_heartbeat>=0.2:
            self.console.checked(HEARTBEAT);self.last_heartbeat=self.clock()
        if self.clock()-self.last_status>=0.5:
            self.last_status=self.clock();state=self.console.state()
            if self.console.active and state.phase not in (1,2,6):
                self.console.active=self.holding=False
                self.message=f'{PHASES[state.phase]}: {RESULTS.get(state.result,state.result)}'
                if self.dirty:self.persist()

    def draw(self, screen):
        screen.erase();height,width=screen.getmaxyx()
        header=f'Eurobot MENU | {"СИМУЛЯЦИЯ" if self.console.simulated else "плата"} | {"РАБОТАЕТ" if self.console.active else "ВЫКЛ"}'
        lines=[header,f'{DEVICES[self.selected][0]} | настройки: {self.path.name}','']
        chosen=-1
        if self.page=='devices':
            for device in self.ORDER:
                connection=f'PO{self.profiles[device]["output"]}' if device in settings.OUTPUT_DEVICES else DEVICES[device][1]
                if device==self.selected:chosen=len(lines)
                lines.append(f'{">" if device==self.selected else " "} {DEVICES[device][0]:11} {connection}')
        elif self.page=='diagnostics':lines+=self.report
        else:
            for i,(_,label) in enumerate(self.actions()):
                if i==self.action_index:chosen=len(lines)
                lines.append(('> ' if i==self.action_index else '  ')+label)
        footer=['↑/↓ выбрать; Enter открыть/изменить; Esc назад; Space STOP; X выход',
                'На странице устройства W/S — маленькие шаги; 0 секунд — держать до STOP.',self.message]
        if self.selected == 10 and self.page == 'device':
            footer[1] = 'Мощность +/− (1–100% PWM); затем ВКЛЮЧИТЬ или удерживать W; S — стоп.'
        available=max(1,height-len(footer)-3)
        offset=max(0,chosen-3-available+1) if chosen>=3 else 0
        visible=lines[:3]+lines[3+offset:3+offset+available]
        for row,line in enumerate(visible[:height-len(footer)]):
            original=row if row<3 else row+offset
            screen.addnstr(row,0,line,max(1,width-1),curses.A_REVERSE if original==chosen else curses.A_NORMAL)
        for row,line in enumerate(footer,start=max(len(visible),height-len(footer))):
            if row<height:screen.addnstr(row,0,line,max(1,width-1))
        screen.refresh()

    def run(self, screen):
        curses.curs_set(0);screen.keypad(True);screen.nodelay(True)
        if hasattr(curses,'set_escdelay'):curses.set_escdelay(30)
        while self.running:
            try:
                keys=[]
                for _ in range(128):
                    key=screen.getch()
                    if key==-1:break
                    keys.append(key+32 if ord('A')<=key<=ord('Z') else key)
                # At most one movement per frame; controls invalidate older pending motion.
                motion=None
                for key in keys:
                    if not self.running:break
                    if self.page=='device' and key in (ord('w'),ord('s'),ord('a'),ord('d'),ord('q'),ord('e')):motion=key
                    else:motion=None;self.handle(screen,key)
                if motion is not None and self.running:self.move(motion)
                self.tick()
            except (ValueError,RuntimeError,OSError,struct.error) as error:
                try:self.stop()
                except (RuntimeError,OSError):pass
                self.message=str(error)
            self.draw(screen);time.sleep(0.01)
        if self.dirty:self.persist()
