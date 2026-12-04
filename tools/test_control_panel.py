#!/usr/bin/env python3
"""SSH operational panel regression tests; never opens a serial port."""
import curses
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch

import bench_console as bench
import bench_settings as settings
import control_panel as app


class Trace(app.Simulator):
    def __init__(self, clock):
        super().__init__(clock)
        self.sent = []

    def request(self, command, payload=b''):
        self.sent.append((command, payload))
        return super().request(command, payload)


class PanelTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / 'settings.json'
        self.now = 100.0
        self.sim = Trace(lambda: self.now)
        self.control = app.Controller(self.sim, True)
        self.control.connect()
        self.panel = app.ControlPanel(self.control, self.path, lambda: self.now)

    def tearDown(self):
        self.control.close()
        self.tmp.cleanup()

    def keys(self, text):
        self.panel.process([ord(k) for k in text])

    def active(self, *devices):
        self.assertEqual(self.control.state().active, sum(app.bit(d) for d in devices))

    def sets(self):
        return [struct.unpack('<Bi', p) for c, p in self.sim.sent if c == app.SET]

    def test_passive_start_and_unset_magazine(self):
        self.assertEqual([c for c, _ in self.sim.sent], [app.STATUS, bench.OUTPUTS])
        self.assertEqual(self.panel.profiles[10]['value'], 75)
        self.assertIsNone(self.panel.profiles[20]['value'])
        self.keys('jl\n')
        self.assertEqual(self.sets(), [])
        self.active()

    def test_shelf_only_accepts_manual_targets_below_500(self):
        self.keys('ng450\n\n')
        self.assertEqual(self.sets(), [(12, 450)])
        self.panel.process([curses.KEY_DOWN])
        self.assertEqual(self.sets()[-1], (12, 440))
        with self.assertRaises(ValueError):
            self.control.set(11, 450)
        with self.assertRaises(ValueError):
            self.control.set(12, 0)

    def test_simultaneous_drive_blower_pumps_valves_and_magazine(self):
        self.panel.profiles[20]['open'] = 122
        self.keys('wuipl')
        self.active(4,5,6,7,8,9,10,17,20)
        self.assertEqual(self.sim.values[20], 122)
        self.assertEqual(self.sim.values[10], 75)
        self.assertIn((app.DRIVE, struct.pack('<hhh', 50, 0, 0)), self.sim.sent)

    def test_select_and_read_leave_every_channel_running(self):
        self.keys('uiw')
        self.keys('888r1\t')
        self.active(4,5,6,10,17)
        self.assertEqual(self.panel.selected, 18)
        self.assertFalse(any(c == app.STOP for c, _ in self.sim.sent))

    def test_drive_expires_even_while_panel_keeps_auxiliary_alive(self):
        self.keys('wu')
        for _ in range(10):
            self.now += .21
            self.panel.tick()
        self.active(10)
        self.assertEqual(sum(c == app.DRIVE for c, _ in self.sim.sent), 1)
        self.assertGreater(sum(c == bench.HEARTBEAT for c, _ in self.sim.sent), 0)
        self.now += 1.01
        self.active()
        self.assertTrue(self.control.snapshot.faults & app.bit(10))

    def test_independent_off_and_live_power(self):
        self.keys('wui')
        self.keys(']]')
        self.assertEqual(self.sim.values[10], 85)
        self.active(4,5,6,10,17)
        self.keys('o')
        self.active(4,5,6,17)
        self.keys('b')
        self.active(4,5,6)
        self.keys('k')
        self.active()

    def test_off_dominates_power_update_in_same_batch(self):
        self.keys('u')
        self.sim.sent.clear()
        self.keys(']o')
        self.assertEqual(self.panel.profiles[10]['value'], 80)
        self.assertEqual(self.sets(), [])
        self.active()

    def test_pending_on_uses_new_power_and_clamps(self):
        self.keys('u]]')
        self.assertEqual(self.sets(), [(10,85)])
        self.panel.power(100)
        self.assertEqual(self.sim.values[10], 100)
        self.panel.power(-100)
        self.assertEqual(self.sim.values[10], 1)

    def test_stop_dominates_all_buffered_motion(self):
        self.keys('u')
        self.sim.sent.clear()
        self.keys('wu\n iw')
        self.assertEqual(self.sets(), [])
        self.assertFalse(any(c in (app.DRIVE, app.JOG) for c, _ in self.sim.sent))
        self.active()
        self.assertTrue(self.panel.running)

    def test_exit_discards_buffered_motion(self):
        self.keys('u')
        self.sim.sent.clear()
        self.keys('wxui')
        self.active()
        self.assertFalse(self.panel.running)
        self.assertEqual(self.sets(), [])

    def test_capture_is_read_only_and_full_endpoint_is_explicit(self):
        self.sim.values[20] = 67
        self.keys('J')
        self.sim.values[20] = 128
        self.keys('L')
        self.assertEqual(self.sets(), [])
        self.assertEqual(settings.load(self.path)[20]['close'], 67)
        self.assertEqual(settings.load(self.path)[20]['open'], 128)
        self.keys('j')
        self.keys('l')
        self.assertEqual(self.sets(), [(20,67),(20,128)])

    def test_invalid_capture_or_read_never_sends_motion(self):
        self.sim.values[20] = 301
        with self.assertRaises(ValueError):
            self.keys('J')
        with self.assertRaises(app.Rejected):
            self.panel.move_selected(1)
        self.assertEqual(self.sets(), [])
        self.assertIsNone(self.panel.profiles[20]['close'])

    def test_arrows_use_measured_angle_clamp_and_inversion(self):
        self.sim.values[20] = 299
        self.panel.process([curses.KEY_UP])
        self.assertEqual(self.sets(), [(20,300)])
        self.keys('v')
        self.panel.process([curses.KEY_UP])
        self.assertEqual(self.sets()[-1], (20,298))

    def test_selected_magazine_ten_degree_steps_and_absolute_three_hundred(self):
        self.sim.values[20] = 50
        self.keys('y')
        self.keys('t')
        self.keys('z')
        self.assertEqual(self.sets(), [(20,60), (20,50), (20,300)])
        self.assertIsNone(self.panel.profiles[20]['open'])
        self.assertIsNone(self.panel.profiles[20]['close'])
        self.keys('8tyz')  # cursor is now selected
        self.assertEqual(len(self.sets()), 3)

    def test_magazine_shortcuts_do_not_replay_after_stop(self):
        self.keys('yz ')
        self.assertEqual(self.sets(), [])
        self.keys('yfz')
        self.assertEqual(self.sets(), [(20,300)])
        self.keys('zf')
        self.active()
        self.assertEqual(self.sets(), [(20,300)])

    def test_typing_target_only_saves_then_enter_runs(self):
        self.keys('g123\n')
        self.assertEqual(self.sets(), [])
        self.assertEqual(settings.load(self.path)[20]['value'], 123)
        self.keys('\n')
        self.assertEqual(self.sets(), [(20,123)])

    def test_typing_does_not_extend_drive_but_keeps_blower_alive(self):
        self.keys('wug12')
        self.now += .21
        self.panel.tick()
        self.active(10)
        self.keys('3\n')
        self.assertEqual(self.sets(), [(10,75)])

    def test_individual_maxon_lease_and_base_exclusion(self):
        self.keys('2u')
        self.panel.process([curses.KEY_UP])
        self.active(1,10)
        with self.assertRaises(app.Rejected):
            self.keys('w')
        self.now += .19
        self.active(10)
        self.keys('w')
        self.active(10,17)

    def test_base_axis_speeds_and_inversions_are_applied(self):
        self.keys('111+')
        self.assertEqual(self.panel.selected, 19)
        self.assertEqual(self.panel.profiles[19]['step'], 225)
        self.keys('vq')
        self.assertEqual(self.sim.values[19], -225)
        self.keys('11g80\nva')
        self.assertEqual(self.panel.selected, 18)
        self.assertEqual(self.sim.values[18], -80)
        self.keys('0w')
        self.assertEqual(self.sim.values[17], 60)
        self.assertEqual(self.panel.profiles[18]['step'], 60)
        self.keys('q')
        self.assertEqual(self.sim.values[19], -250)
        self.keys('0' * 40 + 'q')
        self.assertEqual(self.sim.values[19], -500)
        self.keys('9' * 40 + 'q')
        self.assertEqual(self.sim.values[19], -25)

    def test_cup_shortcuts_select_without_moving_and_keep_calibration_on_output(self):
        profiles = settings.defaults()
        profiles[11]['value'] = 1200  # Old PWM5 shelf calibration.
        profiles[12]['value'] = 1640  # Old PWM6 pick calibration.
        self.path.write_text(json.dumps({'schema': 1, 'devices': profiles}))
        self.panel = app.ControlPanel(self.control, self.path)
        for key, device in [('h', 11), ('n', 12), ('m', 14)]:
            self.keys(key)
            self.assertEqual(self.panel.selected, device)
        self.assertEqual(self.sets(), [])
        self.keys('h\nn\n')
        self.assertEqual(self.sets(), [(11,1640),(12,1200)])
        self.panel.persist()
        self.assertEqual(settings.load(self.path)[11]['value'], 1640)

    def test_buffered_read_and_capture_repeats_are_collapsed(self):
        self.keys('RR')  # Uppercase R is deliberately not a motion key.
        self.keys('r' * 40 + 'J' * 40)
        self.assertEqual(sum(c == bench.READ for c, _ in self.sim.sent), 2)
        self.assertEqual(self.sets(), [])

    def test_profiles_import_mapping_and_angles_passively(self):
        old = Path(self.tmp.name) / 'old.json'
        profiles = settings.defaults()
        profiles[6]['output'] = 9
        profiles[20].update(value=77, close=60, open=120)
        settings.save(old, profiles)
        other = app.ControlPanel(self.control, self.path, legacy_path=old)
        self.assertEqual(other.profiles[20]['open'], 120)
        self.assertEqual(other.profiles[6]['output'], 9)
        self.assertEqual(other.profiles[10]['value'], 75)
        self.assertEqual(self.sets(), [])
        other.profiles[10]['value'] = 50
        other.persist()
        reloaded = app.ControlPanel(self.control, self.path, legacy_path=old)
        self.assertEqual(reloaded.profiles[10]['value'], 50)

    def test_connect_stops_old_session_and_rejects_old_protocol_passively(self):
        self.keys('u')
        other = app.Controller(self.sim, True)
        other.connect()
        self.active()
        sent = []
        class Old:
            def request(self, command, payload=b''):
                sent.append(command)
                return b'EBT1\x03'
        old = app.Controller(Old())
        with self.assertRaisesRegex(RuntimeError, 'EBM1'):
            old.connect()
        old.close()
        self.assertEqual(sent, [app.STATUS])

    def test_bad_status_ack_and_read_are_fatal_transport_errors(self):
        for response in (b'', b'EBM1\x02',
                         b'EBM1\x01' + struct.pack('<BIIBBB', 1, 0, 0, 0, 1, 0),
                         b'EBM1\x02' + struct.pack('<BIIBBB', 1, 1<<30, 0, 0, 1, 0)):
            with self.assertRaises(RuntimeError):
                app.decode(response)
        with patch.object(self.sim, 'request', return_value=b''):
            with self.assertRaises(RuntimeError):
                self.control.set(10,75)
            with self.assertRaises(RuntimeError):
                self.control.read(20)

    def test_all_group_selections_are_tabbable(self):
        for key, group in self.panel.GROUPS.items():
            for _ in group:
                self.panel.process([key])
                self.assertIn(self.panel.selected, group)
                self.panel.process([9,curses.KEY_BTAB])
        self.assertEqual(self.sets(), [])

    def test_cli_defaults_to_normal_panel_and_stops_after_transport_error(self):
        def display(run):
            panel = run.__self__
            self.assertIsInstance(panel, app.ControlPanel)
            panel.process([ord(k) for k in 'wui'])
            self.active(4,5,6,10,17)
            raise RuntimeError('simulated serial failure')
        with patch('sys.argv', ['bench_console.py','--simulate','--settings',str(self.path)]), \
             patch('sys.stdin.isatty', return_value=True), patch('sys.stdout', new=io.StringIO()), \
             patch.object(app, 'Simulator', return_value=self.sim), patch.object(bench.curses, 'wrapper', side_effect=display):
            with self.assertRaisesRegex(RuntimeError, 'serial failure'):
                bench.main()
        self.active()

    def test_rejected_device_command_does_not_starve_other_heartbeats(self):
        self.keys('u')
        self.now += .21
        screen = Mock()
        screen.getch.return_value = -1
        with patch.object(self.panel, 'process', side_effect=app.Rejected('занято')), \
             patch.object(self.panel, 'draw', side_effect=lambda _: setattr(self.panel, 'running', False)), \
             patch.object(app.curses, 'curs_set'), patch.object(app, 'time'):
            self.panel.run(screen)
        self.assertIn((bench.HEARTBEAT, b''), self.sim.sent)
        self.active(10)


if __name__ == '__main__':
    unittest.main()
