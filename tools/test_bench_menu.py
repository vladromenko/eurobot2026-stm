#!/usr/bin/env python3
"""Menu/settings tests without serial ports, device motion or real terminal IO."""
import copy
from pathlib import Path
import struct
import tempfile
import unittest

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
    def test_invalid_settings_rejected(self):
        for field,value in [('duration',float('nan')),('duration',61),('value',300001),('step',0),('invert',1)]:
            candidate=copy.deepcopy(self.menu.profiles);candidate[1][field]=value
            with self.assertRaises(ValueError):settings.validate(candidate)
        self.path.write_text('{broken')
        with self.assertRaises(RuntimeError):settings.load(self.path)
    def test_old_firmware_cannot_accept_new_menu(self):
        old=b'EBT1\x02'+struct.pack('<BBBBiH',1,0,0,0,0,0)
        with self.assertRaises(RuntimeError):app.decode_state(old)


if __name__=='__main__':unittest.main()
