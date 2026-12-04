#!/usr/bin/env python3
"""Menu/settings tests without serial ports, device motion or real terminal IO."""
import copy
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import bench_console as app
import bench_settings as settings
from bench_menu import MenuPanel


class Trace(app.Simulator):
    def __init__(self):
        super().__init__();self.sent=[]
    def request(self,command,payload=b''):
        self.sent.append((command,payload))
        return super().request(command,payload)


class MenuTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.path=Path(self.tmp.name)/'settings.json'
        self.sim=Trace();self.console=app.Console(self.sim,True)
        self.console.connect(start_monitor=False)
        self.now=100.0
        self.menu=MenuPanel(self.console,self.path,clock=lambda:self.now)
    def tearDown(self):
        self.console.close();self.tmp.cleanup()
    def runs(self):return [struct.unpack('<BiH',p) for c,p in self.sim.sent if c==app.RUN]
    def test_open_applies_passive_mapping_without_start(self):
        self.assertEqual([c for c,_ in self.sim.sent],[app.STATUS,app.OUTPUTS])
        self.assertEqual(self.runs(),[])
        self.assertFalse(self.path.exists())
    def test_continuous_servo_run_keeps_value_until_stop(self):
        self.menu.select(12);self.menu.change('value',1600);self.menu.start()
        self.assertEqual(self.runs()[-1],(12,1600,0))
        self.now+=0.3;self.menu.tick()
        self.assertTrue(self.console.active)
        self.assertIn(app.HEARTBEAT,[c for c,_ in self.sim.sent])
        self.menu.stop();self.assertEqual(self.console.state().phase,4)
    def test_pump3_remap_persists_and_reload_stays_passive(self):
        self.menu.select(6);self.menu.change('output',9)
        self.assertEqual(self.sim.outputs,[1,3,9,2,4,6])
        self.assertEqual(settings.load(self.path)[6]['output'],9)
        count=len(self.runs());MenuPanel(self.console,self.path)
        self.assertEqual(len(self.runs()),count)
        with self.assertRaises(ValueError):self.menu.change('output',3)
        self.assertEqual(self.sim.outputs,[1,3,9,2,4,6])
    def test_dynamixel_direction_is_individual_and_saved(self):
        self.menu.select(15);self.menu.move(ord('w'));self.menu.stop()
        self.menu.select(16);self.menu.change('invert',True);self.menu.move(ord('w'));self.menu.stop()
        jogs=[struct.unpack('<Bi',p) for c,p in self.sim.sent if c==app.JOG]
        self.assertEqual(jogs,[(15,82),(16,146)])
        self.assertTrue(settings.load(self.path)[16]['invert'])
        self.assertFalse(settings.load(self.path)[15]['invert'])
    def test_capture_endpoint_does_not_move_then_open_uses_it(self):
        self.menu.select(11);self.menu.change('value',1550)
        self.menu.capture('open');self.assertEqual(self.runs(),[])
        self.menu.change('value',1450)
        self.menu.start(self.menu.profiles[11]['open'])
        self.assertEqual(self.runs()[-1],(11,1550,0))
        self.assertEqual(self.menu.servo_goal[11],1550)
        self.assertEqual(self.menu.profiles[11]['value'],1550)
    def test_direction_and_duration_for_single_maxon(self):
        self.menu.select(2);self.menu.change('invert',True);self.menu.change('duration',10)
        self.menu.start();self.assertEqual(self.runs()[-1],(2,-10000,10000))
    def test_diagnostics_does_not_enable_motors(self):
        self.menu.select(2);self.menu.diagnostics()
        self.assertEqual(self.runs(),[])
        self.assertEqual(len([1 for c,_ in self.sim.sent if c==app.PROBE]),6)
        self.assertIn('0x21','\n'.join(self.menu.report))
    def test_maxon_diagnostics_distinguishes_no_link_and_read_failure(self):
        self.menu.select(1)
        request = self.sim.request
        for probe_ok, read_ok, expected in (
                (False, False, 'НЕТ СВЯЗИ'),
                (True, False, 'Контроллер отвечает'),
                (False, True, 'TPM=123')):
            def reply(command, payload=b''):
                if command == app.PROBE:
                    return bytes([1, 0]) if probe_ok else bytes([4, 1])
                if command == app.READ:
                    return struct.pack('<Bii', 1 if read_ok else 4, 123, 456)
                return request(command, payload)
            with self.subTest(probe_ok=probe_ok, read_ok=read_ok):
                with patch.object(self.sim, 'request', side_effect=reply):
                    self.menu.diagnostics()
                self.assertIn(expected, '\n'.join(self.menu.report))
        self.assertEqual(self.runs(), [])
        self.assertNotIn(app.JOG, [c for c, _ in self.sim.sent])
    def test_invalid_settings_rejected(self):
        for field,value in [('duration',float('nan')),('duration',61),('value',300001),('step',0),('invert',1)]:
            candidate=copy.deepcopy(self.menu.profiles);candidate[1][field]=value
            with self.assertRaises(ValueError):settings.validate(candidate)
        self.path.write_text('{broken')
        with self.assertRaises(RuntimeError):settings.load(self.path)
    def test_old_firmware_cannot_accept_new_menu(self):
        old=b'EBT1\x02'+struct.pack('<BBBBiH',1,0,0,0,0,0)
        with self.assertRaises(RuntimeError):app.decode_state(old)

    def test_magazine_starts_unset_and_read_is_passive(self):
        self.menu.select(20)
        self.assertIn(20, self.menu.ORDER)
        self.assertIsNone(self.menu.profiles[20]['value'])
        self.assertEqual(self.menu.profiles[20]['duration'], 2.0)
        self.assertIn('не задано', dict(self.menu.actions())['value'])
        self.menu.start()
        self.assertIn('целевое положение', self.menu.message)
        self.menu.read()
        self.assertIsNone(self.menu.profiles[20]['value'])
        self.assertEqual(self.runs(), [])
        self.assertNotIn(app.JOG, [c for c, _ in self.sim.sent])
        self.menu.change('value', 152)
        self.menu.start()
        self.assertEqual(self.runs(), [(20, 152, 2000)])

    def test_magazine_capture_invert_and_reload_do_not_autostart(self):
        self.menu.select(20)
        self.menu.capture('open')
        self.assertEqual(self.menu.profiles[20]['open'], 150)
        self.assertIsNone(self.menu.profiles[20]['value'])
        self.assertEqual(self.runs(), [])
        self.menu.change('invert', True)
        self.menu.move(ord('w'))
        self.menu.stop()
        self.assertEqual([struct.unpack('<Bi', p) for c, p in self.sim.sent if c == app.JOG], [(20, 148)])
        saved = settings.load(self.path)[20]
        self.assertEqual(saved['value'], 148)
        self.assertTrue(saved['invert'])
        self.menu.start(saved['open'])
        self.assertEqual(self.runs(), [(20, 150, 2000)])  # Absolute angle is not inverted.
        self.menu.stop()
        before = len([c for c, _ in self.sim.sent if c in (app.RUN, app.JOG)])
        reloaded = MenuPanel(self.console, self.path)
        self.assertEqual(reloaded.profiles[20]['value'], 150)
        self.assertEqual(len([c for c, _ in self.sim.sent if c in (app.RUN, app.JOG)]), before)

    def test_magazine_diagnostics_uses_only_id8_on_usart3(self):
        for expected in (15, 16, 20):
            self.menu.handle(None, ord('8'))
            self.assertEqual(self.menu.selected, expected)
        self.menu.diagnostics()
        self.assertEqual([p for c, p in self.sim.sent if c == app.PROBE], [bytes([2, 8])])
        self.assertIn('USART3, ID 8', '\n'.join(self.menu.report))
        self.assertEqual(self.runs(), [])
        self.assertNotIn(app.JOG, [c for c, _ in self.sim.sent])

    def test_id8_single_steps_use_reading_without_persisting_goals(self):
        self.menu.select(20)
        self.menu.page = 'device'
        original = copy.deepcopy(self.menu.profiles[20])
        for action, measured, goal in (('id8_plus', 150, 160), ('id8_minus', 6, 0)):
            self.sim.values[20] = measured
            self.menu.action_index = [name for name, _ in self.menu.actions()].index(action)
            self.menu.handle(None, 10)
            self.assertEqual(self.menu.actions()[self.menu.action_index][0], 'read')
            self.assertEqual(self.sim.sent[-1], (app.JOG, struct.pack('<Bi', 20, goal)))
            self.menu.handle(None, 10)
        jogs = [struct.unpack('<Bi', payload) for cmd, payload in self.sim.sent if cmd == app.JOG]
        self.assertEqual(jogs, [(20, 160), (20, 0)])
        self.assertEqual(self.menu.profiles[20], original)
        self.assertEqual(self.menu.amount[20], original['step'])
        self.assertFalse(self.path.exists())
        self.menu.select(16)
        self.assertFalse(any(name.startswith('id8_') for name, _ in self.menu.actions()))

    def test_magazine_settings_bounds_none_and_legacy_load(self):
        profiles = settings.defaults()
        settings.validate(profiles)
        for value in (0, 300, None):
            settings.updated(profiles, 20, 'value', value)
        for field in ('value', 'open', 'close'):
            for value in (-1, 301, True, 1.5, '150'):
                with self.subTest(field=field, value=value):
                    with self.assertRaises(ValueError):
                        settings.updated(profiles, 20, field, value)
        with self.assertRaises(ValueError):
            settings.updated(profiles, 15, 'value', None)
        profiles.pop(20)
        self.path.write_text(json.dumps({'schema': 1, 'devices': profiles}))
        self.assertIsNone(settings.load(self.path)[20]['value'])

    def test_blower_power_shared_by_run_and_jog_and_saved(self):
        self.menu.select(10)
        self.menu.page = 'device'
        self.menu.change('value', 40)
        rows = dict(self.menu.actions())
        self.assertEqual(rows['value'], 'Мощность: 40 % PWM')
        self.assertIn('power_up', rows)
        self.assertNotIn('step', rows)
        self.menu.move(ord('w'))
        self.assertEqual([struct.unpack('<Bi', p) for c, p in self.sim.sent if c == app.JOG], [(10, 40)])
        self.menu.stop()
        self.menu.start()
        self.assertEqual(self.runs(), [(10, 40, 0)])
        self.menu.handle(None, ord('+'))
        self.assertFalse(self.console.active)
        self.assertEqual(self.runs(), [(10, 40, 0)])
        self.assertEqual(settings.load(self.path)[10]['value'], 45)
        self.menu.start()
        self.assertEqual(self.runs()[-1], (10, 45, 0))
        self.menu.stop()
        reloaded = MenuPanel(self.console, self.path)
        self.assertEqual(reloaded.amount[10], 45)
        self.assertEqual(len(self.runs()), 2)

    def test_blower_power_buttons_and_limits(self):
        self.menu.select(10)
        for value, action, expected in ((99, 'power_up', 100), (2, 'power_down', 1)):
            self.menu.change('value', value)
            self.menu.action_index = [key for key, _ in self.menu.actions()].index(action)
            self.menu.activate(None)
            self.assertEqual(self.menu.profiles[10]['value'], expected)
            self.assertEqual(self.menu.amount[10], expected)
        self.assertEqual(self.runs(), [])
        self.assertNotIn(app.JOG, [c for c, _ in self.sim.sent])


if __name__=='__main__':unittest.main()
