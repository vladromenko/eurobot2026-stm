import csv
import ctypes
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))

from odometry_lab import model, protocol as p
from odometry_lab.scenarios import catalog
from odometry_lab.runner import write_json
from odometry_lab.vive import compare, project
from odometry_lab.simulator import Simulator, VirtualClock


class Protocol(unittest.TestCase):
    def test_golden_frame_and_resync(self):
        frame = p.frame(0x07)
        self.assertEqual(frame.hex(), "ffff0207f6")
        parser = p.Decoder()
        self.assertEqual(parser.feed(b"ready\xff\xff\x7f"+frame[:2]), [])
        self.assertEqual(parser.feed(frame[2:]+bytes.fromhex("ffff020700")+frame), [(7,b""),(7,b"")])
        with self.assertRaises(ValueError):
            p.frame(7,b"0"*33)

    def test_firmware_command_indices(self):
        content = (ROOT/"firmware/Core/App/odom_bench.c").read_text()
        self.assertIn("INFO = 0x40, SNAPSHOT, WHEEL_STATE, STATS, CONFIG_GET, CONFIG_SET,",content)
        self.assertIn("ODOM_RESET, DRIVE_MODE, WHEEL_COMMAND, STOP, LOG_READ, TIMING, BUS_MODE, BODY_COMMAND, CLOCK, DRIVE_LIMIT",content)
        self.assertEqual(len(struct.pack("<II3i3f",1,2,3,4,5,6,7,8)),32)
        self.assertEqual(p.DRIVE_LIMIT,0x4f)

    def test_protocol_simulator_lease_and_fault(self):
        clock = VirtualClock()
        machine = Simulator(clock,drop_at=250)
        client = p.Client(machine,clock=clock.now)
        with self.assertRaises(RuntimeError):
            client.speed((.1,0,0))
        self.assertEqual(client.identify()["motor_ids"],[34,33,35])
        clock.sleep(.03)
        client.drive(2,1000)
        client.speed((.1,0,0))
        clock.sleep(.22)
        latest = client.sample()
        self.assertEqual(latest.flags & 7,6)
        self.assertEqual(client.stats()["err1"],1)
        clock.sleep(.07)
        self.assertEqual(client.wheels()["drive_mode"],0)
        with self.assertRaises(RuntimeError):
            client.wheel(1,25000)
        self.assertIsNotNone(client.sample(latest.sequence))
        clock.sleep(5.5)
        self.assertIsNone(client.sample(latest.sequence))

    def test_catalog(self):
        tests = catalog()
        self.assertGreater(len(tests),150)
        for key in ("C-w1-+10","D-xp-1000","J-50m","F-n-3600","G-225-1000","H-eight"):
            self.assertIn(key,tests)


class Vive(unittest.TestCase):
    def test_mount_frame_and_monotonic_comparison(self):
        transform = {"rotation":[[1,0,0],[0,1,0],[0,0,1]],"translation":[0,0,0],
                     "mount":[.1,0],"axis":0,"yaw_offset_rad":0.,"spatial_check_pass":True}
        self.assertEqual(project([[0,-1,0,0],[1,0,0,.1],[0,0,1,0]],transform)[:2],
                         (-.1*math.cos(math.pi/2),0.))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            write_json(path/"cal.json",transform)
            write_json(path/"session.json", {
                "start_clock":{"stm_ms":1000,"host_s":8,"rtt_s":.001},
                "end_clock":{"stm_ms":1100,"host_s":8.1,"rtt_s":.001}
            })
            with (path/"odometry.csv").open("w",newline="") as stream:
                writer=csv.writer(stream)
                writer.writerow(("host_receive_s","phase","stm_ms","sequence","flags","t1","t2","t3","x_m","y_m","yaw_rad"))
                for i in range(1,10):
                    writer.writerow((8+i*.01,"motion",1000+i*10,i,15,0,0,0,i*.001,0,0))
            with (path/"track.csv").open("w",newline="") as stream:
                writer=csv.writer(stream)
                writer.writerow(("host_s","valid","connected","tracking_result",
                                 *(f"m{r}{c}" for r in range(3) for c in range(4))))
                for i in range(11):
                    writer.writerow((8+i*.01,1,1,200,1,0,0,.1+i*.001,0,1,0,0,0,0,1,0))
            result=compare(path,path/"track.csv",path/"cal.json",0.,0.,.3)
            self.assertEqual(result["pairs"],9)
            self.assertLess(result["rmse_mm"],1e-8)
            self.assertTrue(result["dynamic_time_budget_pass"])


class Pose(ctypes.Structure):
    _fields_ = [(x,ctypes.c_float) for x in ("x","y","yaw")]


class Config(ctypes.Structure):
    _fields_ = [("meters_per_tick",ctypes.c_float*3),("arm_m",ctypes.c_float),("integrator",ctypes.c_uint8)]


class FirmwareMath(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        lib = Path(cls.temp.name)/"model.so"
        app = ROOT/"firmware/Core/App"
        subprocess.run([shutil.which("cc") or "cc","-shared","-fPIC","-std=c99","-Wall","-Wextra","-Werror",
                        "-I",str(app/"Include"),str(app/"odom_model.c"),"-o",str(lib),"-lm"],check=True)
        cls.model = ctypes.CDLL(str(lib))
        cls.model.OdomTickDelta.argtypes = [ctypes.c_int32, ctypes.c_int32]
        cls.model.OdomTickDelta.restype = ctypes.c_int32
        cls.model.OdomConfigValid.argtypes = [ctypes.POINTER(Config)]
        cls.model.OdomConfigValid.restype = ctypes.c_bool
        cls.model.OdomDeltaPlausible.argtypes = [ctypes.POINTER(Config),ctypes.POINTER(ctypes.c_int32),ctypes.c_uint32]
        cls.model.OdomDeltaPlausible.restype = ctypes.c_bool

    def test_wrap_and_plausibility(self):
        model_c = self.model
        cfg = Config.in_dll(model_c,"OdomBaseline")
        self.assertTrue(model_c.OdomConfigValid(ctypes.byref(cfg)))
        self.assertEqual(model_c.OdomTickDelta(-2147483648,2147483647),1)
        self.assertEqual(model_c.OdomTickDelta(2147483647,-2147483648),-1)
        self.assertFalse(model_c.OdomDeltaPlausible(ctypes.byref(cfg),(ctypes.c_int32*3)(200000,0,0),10))
        self.assertTrue(model_c.OdomDeltaPlausible(ctypes.byref(cfg),(ctypes.c_int32*3)(100,0,0),25))
        self.assertFalse(model_c.OdomDeltaPlausible(ctypes.byref(cfg),(ctypes.c_int32*3)(100,0,0),251))
        bad = Config((ctypes.c_float*3)(2e-6,float("nan"),2e-6),cfg.arm_m,0)
        self.assertFalse(model_c.OdomConfigValid(ctypes.byref(bad)))

    def test_actual_bench_reference_fault_reset_and_watchdog(self):
        folder = Path(self.temp.name)
        app = ROOT/"firmware/Core/App"
        for name in ("bus_device","hw_instance","os_tasks","mpu6050","terminal","terminal_cmd_table"):
            (folder/f"{name}.h").write_text('#include "bench_stubs.h"\n')
        binary = folder/"bench_harness"
        test_dir = Path(__file__).resolve().parent
        subprocess.run([shutil.which("cc") or "cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=undefined", "-fno-sanitize-recover=all", "-I",str(folder),
                        "-I",str(test_dir),"-I",str(app),"-I",str(app/"Include"),
                        str(test_dir/"bench_harness.c"),str(app/"odom_model.c"),"-lm","-o",str(binary)],check=True)
        subprocess.run([str(binary)],check=True)

    def test_basis_and_world_rotation(self):
        cfg = Config.in_dll(self.model,"OdomBaseline")
        for ticks, expected, heading in [
            ((0,0,0),(0,0,0),0), ((-39519,39519,0),(.1,0,0),0),
            ((-39519,39519,0),(0,.1,math.pi/2),math.pi/2),
            ((-22816,-22816,45633),(0,.1,0),0), ((-77056,-77056,-77056),(0,0,math.pi/2),0),
            ((39519,-39519,0),(-.1,0,0),0),
        ]:
            pose = Pose(0,0,heading)
            self.model.OdomIntegrate(ctypes.byref(cfg),(ctypes.c_int32*3)(*ticks),ctypes.byref(pose))
            for actual, target in zip((pose.x,pose.y,pose.yaw),expected):
                self.assertAlmostEqual(actual,target,delta=2e-5)

    def test_arc_against_analytic_and_round_trip(self):
        cfg = Config.in_dll(self.model,"OdomBaseline")
        experiment = Config(cfg.meters_per_tick,cfg.arm_m,2)
        increment = model.to_wheels((math.pi*.2/2,0,math.pi/2),cfg.arm_m)
        ticks = [round(delta/scale) for delta,scale in zip(increment,cfg.meters_per_tick)]
        pose = Pose(0,0,0)
        self.model.OdomIntegrate(ctypes.byref(experiment),(ctypes.c_int32*3)(*ticks),ctypes.byref(pose))
        self.assertAlmostEqual(pose.x,.2,delta=5e-6)
        self.assertAlmostEqual(pose.y,.2,delta=5e-6)
        for input_ in (Pose(.4,0,0),Pose(0,-.14,.5),Pose(.2,.2,-1)):
            counts = (ctypes.c_int32*3)()
            result = Pose()
            self.model.OdomTargets(ctypes.byref(cfg),ctypes.byref(input_),counts)
            self.model.OdomVelocity(ctypes.byref(cfg),counts,ctypes.byref(result))
            for name in ("x","y","yaw"):
                self.assertAlmostEqual(getattr(input_,name),getattr(result,name),delta=1e-5)


if __name__ == "__main__":
    unittest.main()
