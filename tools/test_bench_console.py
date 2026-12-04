#!/usr/bin/env python3
"""No hardware: test the console, wire framing, selection and incompatible-firmware handling."""
import contextlib
import io
from pathlib import Path
import struct
import subprocess
import sys
import time
import unittest
from unittest.mock import patch

import bench_console as app


class TracedSimulator(app.Simulator):
    def __init__(self):
        super().__init__()
        self.sent = []

    def request(self, command, payload=b''):
        self.sent.append((command, payload))
        return super().request(command, payload)


class SerialStub:
    def __init__(self, corrupt=False):
        self.pending = bytearray()
        self.sent = []
        self.corrupt = corrupt

    def write(self, packet):
        self.sent.append(packet)
        assert packet[:2] == b'\xff\xff' and sum(packet[2:]) & 255 == 255
        response = bytearray(app.frame(packet[3], b'\x01'))
        if self.corrupt:
            response[-1] ^= 1
        self.pending.extend(b'[init] noise\r\n' + response)

    def flush(self):
        pass

    def read(self, _count):
        # Fragment every byte, including the two sync bytes.
        result = bytes(self.pending[:1])
        del self.pending[:1]
        return result


class ConsoleTests(unittest.TestCase):
    def setUp(self):
        self.sim = TracedSimulator()
        self.console = app.Console(self.sim, simulated=True)
        self.output = contextlib.redirect_stdout(io.StringIO())
        self.output.__enter__()
        self.console.connect()

    def tearDown(self):
        self.console.close()
        self.output.__exit__(None, None, None)

    def test_open_select_read_never_start(self):
        self.assertEqual(self.sim.sent, [(app.STATUS, b'')])
        self.console.execute('select cursor')
        self.console.execute('read')
        self.assertNotIn(app.RUN, [cmd for cmd, _ in self.sim.sent])
        self.assertEqual(self.sim.sent[-1], (app.READ, b'\x0f'))

    def test_individual_start_and_explicit_stop(self):
        self.console.execute('select pump2')
        self.console.execute('run 1 0.5')
        self.assertIn((app.RUN, struct.pack('<BiH', 5, 1, 500)), self.sim.sent)
        with self.assertRaises(RuntimeError):
            self.console.execute('select maxon1')
        self.console.execute('stop')
        self.assertEqual(self.console.state().phase, 4)
        self.console.execute('select maxon1')
        self.console.execute('run -10000 0.5')
        self.assertIn((app.RUN, struct.pack('<BiH', 1, -10000, 500)), self.sim.sent)

    def test_magazine_select_read_requires_explicit_target(self):
        self.console.execute('select magazine')
        self.assertEqual(self.console.selected, 20)
        self.console.execute('read')
        self.assertIn((app.READ, bytes([20])), self.sim.sent)
        for line in ('run', 'run -1', 'run 301', 'run 150 0.01'):
            with self.assertRaises(ValueError):
                self.console.execute(line)
        self.assertNotIn(app.RUN, [cmd for cmd, _ in self.sim.sent])
        self.console.execute('run 152 2')
        self.assertIn((app.RUN, struct.pack('<BiH', 20, 152, 2000)), self.sim.sent)
        self.assertEqual(self.console.state().device, 20)
        self.console.stop()
        self.console.execute('select 8')
        self.assertEqual(self.console.selected, 8)  # Existing valve2 numbering is unchanged.

    def test_invalid_commands_do_not_emit_run(self):
        self.console.execute('select cup_pick')
        for line in ('run 499', 'run 2501', 'run 1500 nan', 'run 1500 inf', 'run 1500 61'):
            with self.assertRaises(ValueError):
                self.console.execute(line)
        self.assertNotIn(app.RUN, [cmd for cmd, _ in self.sim.sent])

    def test_monitor_completes_without_user_typing(self):
        self.console.execute('select blower')
        self.console.execute('run 10 0.1')
        deadline = time.monotonic() + 1
        while self.console.active and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertFalse(self.console.active)
        self.assertEqual(self.console.state().phase, 3)

    def test_ctrl_c_stops_then_accepts_quit(self):
        self.console.execute('select pump1')
        self.console.execute('run 1 10')
        with patch('builtins.input', side_effect=[KeyboardInterrupt, 'quit']):
            self.console.loop()
        self.assertFalse(self.console.active)
        self.assertEqual(self.console.state().phase, 4)


class KeyboardTests(unittest.TestCase):
    def setUp(self):
        self.sim = TracedSimulator()
        self.console = app.Console(self.sim, simulated=True)
        self.console.connect(start_monitor=False)
        self.now = 100.0
        self.panel = app.KeyboardPanel(self.console, clock=lambda: self.now)

    def tearDown(self):
        self.console.close()

    def jogs(self):
        return [struct.unpack('<Bi', payload) for cmd, payload in self.sim.sent if cmd == app.JOG]

    def test_release_stops_without_synthetic_key_repeats(self):
        self.assertEqual(self.jogs(), [])
        self.panel.process([ord('w')])
        self.assertEqual(self.jogs(), [(17, 50)])
        self.now += 0.159
        self.panel.tick()
        self.assertTrue(self.panel.holding)
        self.now += 0.002
        self.panel.tick()
        self.assertFalse(self.panel.holding)
        self.assertEqual(self.jogs(), [(17, 50)])
        self.assertEqual(self.console.state().phase, 4)
        self.assertNotIn(app.HEARTBEAT, [cmd for cmd, _ in self.sim.sent])

    def test_base_directions_and_rotation(self):
        for key, expected in [('w',(17,50)),('s',(17,-50)),('a',(18,50)),('d',(18,-50)),('q',(19,200)),('e',(19,-200))]:
            self.panel.process([ord(key)])
            self.assertEqual(self.jogs()[-1], expected)

    def test_groups_select_without_movement_and_individual_motor(self):
        self.panel.process([ord('2')])
        self.panel.process([ord('2')])
        self.assertEqual(self.panel.selected, 2)
        self.assertEqual(self.jogs(), [])
        self.panel.process([ord('w')])
        self.assertEqual(self.jogs(), [(2,10000)])

    def test_drain_collapses_repeats_and_obeys_later_stop(self):
        self.panel.process([ord('w')]*100)
        self.assertEqual(len(self.jogs()), 1)
        self.panel.process([ord('w'),ord(' ')])
        self.assertEqual(len(self.jogs()), 1)
        self.assertFalse(self.panel.holding)
        self.panel.process([ord('w'),ord('3'),ord('w')])
        self.assertEqual(self.jogs()[-1], (4,1))
        self.assertEqual(len(self.jogs()), 2)

    def test_stepper_small_signed_steps(self):
        self.panel.select(14)
        self.panel.process([ord('w')])
        self.panel.process([ord('s')])
        self.assertEqual(self.jogs(), [(14,80),(14,-80)])

    def test_servo_uses_small_pulse_increments_and_retains_commanded_goal(self):
        self.panel.select(11)
        self.panel.process([ord('w')])
        self.panel.stop()
        self.panel.process([ord('w')])
        self.panel.process([ord('s')])
        self.assertEqual(self.jogs(), [(11,1510),(11,1520),(11,1510)])

    def test_pwm6_reverse_and_target_remain_visible_after_release(self):
        self.panel.select(12)
        self.assertIn('команды ещё не было', self.panel.servo_status())
        self.panel.process([ord('w')])
        self.panel.process([ord('s')])
        self.panel.process([ord('s')])
        self.assertEqual(self.jogs(), [(12,1510),(12,1500),(12,1490)])
        self.now += 0.2
        self.panel.tick()
        self.assertFalse(self.panel.holding)
        line = self.panel.servo_status()
        self.assertIn('1490 мкс', line)
        self.assertIn('S/−', line)
        self.assertIn('выключены', line)

    def test_dynamixel_jog_reads_angle_before_targeting(self):
        self.panel.select(15)
        self.panel.process([ord('w')])
        self.assertEqual(self.jogs(), [(15,82)])
        self.assertLess([c for c,_ in self.sim.sent].index(app.READ),[c for c,_ in self.sim.sent].index(app.JOG))
        self.panel.process([ord('s')])
        self.assertEqual(self.jogs()[-1], (15,80))

    def test_pump_negative_key_turns_off_and_exit_drops_pending_motion(self):
        self.panel.select(4)
        self.panel.process([ord('w')])
        self.panel.process([ord('s')])
        self.assertFalse(self.panel.holding)
        self.assertEqual(self.jogs(), [(4,1)])
        self.panel.process([ord('x'),ord('w')])
        self.assertFalse(self.panel.running)
        self.assertEqual(len(self.jogs()), 1)

    def test_magazine_group_step_measured_angle_and_release(self):
        for expected in (15, 16, 20):
            self.panel.process([ord('8')])
            self.assertEqual(self.panel.selected, expected)
        self.assertEqual(self.jogs(), [])
        self.assertIn(20, self.panel.ORDER)
        self.panel.process([ord('w')])
        self.panel.process([ord('s')])
        self.assertEqual(self.jogs(), [(20, 152), (20, 150)])
        self.assertEqual((self.sim.values[15], self.sim.values[16]), (80, 148))
        self.panel.process([ord('+')])
        self.assertEqual(self.panel.amount[20], 3)
        self.panel.process([ord('w')])
        self.assertEqual(self.jogs()[-1], (20, 153))
        self.now += 0.2
        self.panel.tick()
        self.assertFalse(self.panel.holding)
        self.assertEqual(self.console.state().phase, 4)

    def test_magazine_jog_rejects_bad_read_and_clamps_targets(self):
        self.panel.select(20)
        request = self.sim.request
        for reply in (b'', struct.pack('<Bii', 4, 150, 0),
                      struct.pack('<Bii', 1, -1, 0), struct.pack('<Bii', 1, 301, 0)):
            with self.subTest(reply=reply):
                with patch.object(self.sim, 'request', side_effect=lambda c, p=b'': reply if c == app.READ else request(c, p)):
                    with self.assertRaises(RuntimeError):
                        self.panel.move(ord('w'))
        self.assertEqual(self.jogs(), [])
        for angle, key, target in ((299, 'w', 300), (1, 's', 0)):
            self.sim.values[20] = angle
            self.panel.process([ord(key)])
            self.assertEqual(self.jogs()[-1], (20, target))
            self.panel.stop()

    def test_blower_power_adjustment_is_passive_and_bounded(self):
        self.panel.select(10)
        self.panel.process([ord('+')])
        self.assertEqual(self.jogs(), [])
        self.panel.process([ord('w')])
        self.assertEqual(self.jogs(), [(10, 15)])
        self.assertEqual(struct.unpack('<Bii', self.sim.request(app.READ, bytes([10]))), (1, 15, 2))
        self.panel.process([ord('s')])
        self.assertFalse(self.panel.holding)
        for initial, key, expected in ((99, '+', 100), (2, '-', 1)):
            self.panel.amount[10] = initial
            self.panel.process([ord(key)])
            self.assertEqual(self.panel.amount[10], expected)
        self.assertEqual(len(self.jogs()), 1)


class ProtocolTests(unittest.TestCase):
    def test_magazine_state_and_simulated_probe(self):
        packet = b'EBT1\x03' + struct.pack('<BBBBiH', 1, 20, 2, 1, 152, 7)
        self.assertEqual(app.decode_state(packet).device, 20)
        invalid = b'EBT1\x03' + struct.pack('<BBBBiH', 1, 21, 2, 1, 152, 7)
        with self.assertRaises(RuntimeError):
            app.decode_state(invalid)
        sim = app.Simulator()
        for address in (8, 13, 106):
            self.assertEqual(sim.request(app.PROBE, bytes([2, address])), b'\x01\x00')
        with self.assertRaises(ValueError):
            app.validate(20, None, 2)

    def test_serial_noise_fragmentation_checksum(self):
        serial = SerialStub()
        self.assertEqual(app.Transport(serial).request(app.HEARTBEAT), b'\x01')
        with self.assertRaisesRegex(RuntimeError, 'контрольная'):
            app.Transport(SerialStub(corrupt=True)).request(app.STATUS)

    def test_wrong_firmware_never_sends_start_or_stop(self):
        class OldFirmware:
            sent = []
            def request(self, command, payload=b''):
                self.sent.append(command)
                return b'old'
        transport = OldFirmware()
        console = app.Console(transport)
        with self.assertRaisesRegex(RuntimeError, 'несовместимая'):
            console.connect()
        console.close()
        self.assertEqual(transport.sent, [app.STATUS])
        self.assertEqual(app.STATUS, 0x70)  # 0x30 starts the blower on legacy lymunt!

    def test_header_codes_match_application(self):
        text = (Path(__file__).resolve().parents[1] / 'Core/App/Include/terminal_cmd_table.h').read_text()
        for name, value in [('STATUS', app.STATUS), ('RUN', app.RUN), ('HEARTBEAT', app.HEARTBEAT), ('STOP', app.STOP), ('READ', app.READ), ('JOG', app.JOG)]:
            self.assertRegex(text, rf'BOARD_BENCH_{name}\s+0x{value:02X}')

    def test_simulation_cli_and_eof(self):
        result = subprocess.run([sys.executable, str(Path(__file__).with_name('bench_console.py')), '--simulate', '--line'],
                                input='select cup_lift\nrun -400 0.2\nstop\n', text=True, capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('СИМУЛЯЦИЯ', result.stdout)
        self.assertIn('Остановка подтверждена', result.stdout)


if __name__ == '__main__':
    unittest.main()
