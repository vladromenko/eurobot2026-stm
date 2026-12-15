"""Ideal virtual chassis with the same byte framing and an injectable wheel dropout."""

import math
import struct

from . import protocol as p
from .model import BASELINE, from_wheels, integrate, tick_delta, to_wheels


class VirtualClock:
    def __init__(self):
        self.value = 0.

    def now(self):
        return self.value

    def sleep(self, seconds):
        self.value += max(seconds, 0.)


class Simulator:
    def __init__(self, clock, *, drop_at=None):
        self.clock = clock
        self.drop_at = drop_at
        self.output = bytearray()
        self.tick = 0
        self.sequence = 0
        self.time_of_command = self.expires = 0
        self.mode = self.bus = self.sync = 0
        self.limit = 9000000
        self.last = [0, 0, 0]
        self.tick_values = [0., 0., 0.]
        self.target = [0, 0, 0]
        self.odom = self.truth = (0., 0., 0.)
        self.config = dict(BASELINE)
        self.history = {}
        self.watchdogs = self.integrated = self.errors = 0
        self.rebase = True

    def reset_input_buffer(self):
        self.output.clear()

    @property
    def in_waiting(self):
        return len(self.output)

    def read(self, count):
        result = bytes(self.output[:count])
        del self.output[:count]
        if not result:
            self.clock.sleep(.001)
        return result

    def stop(self):
        self.mode = 0
        self.target = [0, 0, 0]

    def advance(self):
        while self.tick + 10 <= round(self.clock.now()*1000):
            self.tick += 10
            if self.mode == 2 and (self.tick - self.time_of_command >= 250 or self.tick >= self.expires):
                self.watchdogs += 1
                self.stop()
            delta = [v / 6000 for v in self.target]
            self.truth = integrate(self.truth, from_wheels(
                [v*s for v,s in zip(delta, BASELINE["meters_per_tick"])], BASELINE["arm_m"]))
            self.tick_values = [x+d for x,d in zip(self.tick_values, delta)]
            ticks = [((round(x)+2**31) % 2**32)-2**31 for x in self.tick_values]
            flags = 7 | (p.ARMED if self.mode == 2 else 0)
            if self.drop_at == self.tick:
                flags &= ~1
                self.errors += 1
            elif self.rebase:
                self.last = ticks
                flags |= p.BASELINED
                self.rebase = False
            else:
                distance = [tick_delta(n,o)*s for n,o,s in zip(ticks,self.last,self.config["meters_per_tick"])]
                self.odom = integrate(self.odom, from_wheels(distance,self.config["arm_m"]), self.config["integrator"])
                self.last = ticks
                flags |= p.INTEGRATED
                self.integrated += 1
            self.sequence = (self.sequence + 1) & p.SEQUENCE_MASK
            yaw = math.fmod(self.odom[2], math.tau) if abs(self.odom[2]) > math.tau else self.odom[2]
            self.history[self.sequence] = struct.pack("<II3i3f", self.tick & 0xFFFFFFFF,
                                                       self.sequence | flags << 24, *ticks, *self.odom[:2], yaw)
            self.history.pop((self.sequence-512) & p.SEQUENCE_MASK, None)

    def write(self, packet):
        self.advance()
        for command, payload in p.Decoder().feed(packet):
            self.output.extend(p.frame(command, self.respond(command, payload)))
        return len(packet)

    def respond(self, cmd, data):
        ok, invalid, busy, missing, disarmed = (bytes([n]) for n in range(5))
        if cmd == p.PING:
            return b""
        if cmd == p.INFO:
            return b"OD27\x01\x00d\x00\x22\x21\x23"
        if cmd in (p.SNAPSHOT, p.LOG_READ):
            seq = struct.unpack("<I", data)[0] if cmd == p.LOG_READ else self.sequence
            return self.history.get(seq, missing)
        if cmd == p.CONFIG_GET:
            return struct.pack("<4fB", *self.config["meters_per_tick"], self.config["arm_m"], self.config["integrator"])
        if cmd == p.CONFIG_SET:
            if self.mode == 2:
                return busy
            *scales, arm, integrator = struct.unpack("<4fB", data)
            if not all(.5e-6 <= s <= 6e-6 for s in scales) or not .04 <= arm <= .3 or integrator > 2:
                return invalid
            self.config = {"meters_per_tick": scales, "arm_m": arm, "integrator": integrator}
            self.rebase = True
        elif cmd == p.BUS_MODE:
            if self.mode == 2:
                return busy
            self.bus, self.sync = data
        elif cmd == p.RESET:
            if self.mode == 2:
                return busy
            self.odom = struct.unpack("<3f", data)
            self.rebase = True
        elif cmd == p.DRIVE_MODE:
            mode, duration = struct.unpack("<BI", data)
            if mode == 2 and self.mode == 2:
                return busy
            if mode == 2 and (self.rebase or not self.history):
                return missing
            self.stop()
            self.mode = mode
            self.time_of_command = self.tick
            self.expires = self.tick + duration
        elif cmd == p.STOP:
            self.stop()
        elif cmd in (p.BODY_COMMAND, p.WHEEL_COMMAND):
            if self.mode != 2:
                return disarmed
            if cmd == p.WHEEL_COMMAND:
                wheel, tpm = struct.unpack("<Bi", data)
                values = [0, 0, 0]
                values[wheel] = tpm
            else:
                speed = struct.unpack("<3f", data)
                if not (math.hypot(*speed[:2]) <= .60001 and abs(speed[2]) <= 2):
                    return invalid
                values = [round(60*v/s) for v,s in zip(to_wheels(speed,self.config["arm_m"]), self.config["meters_per_tick"])]
            if any(abs(v) > self.limit for v in values):
                return invalid
            self.target = values
            self.time_of_command = self.tick
        elif cmd == p.DRIVE_LIMIT:
            if not data:
                return struct.pack("<i",self.limit)
            if self.mode == 2:
                return busy
            limit = struct.unpack("<i",data)[0]
            if not 1000 <= limit <= 30000000:
                return invalid
            self.limit = limit
        elif cmd == p.CLOCK:
            return struct.pack("<I", round(self.clock.now()*1000) & 0xFFFFFFFF)
        elif cmd == p.STATS:
            return struct.pack("<8I", self.tick//10,self.integrated,self.errors,0,0,0,self.watchdogs,0)
        elif cmd == p.TIMING:
            return struct.pack("<8I", self.sequence,10000,500,10000,150,150,150,300)
        elif cmd == p.WHEEL_STATE:
            return struct.pack("<I6i4B", self.tick, *self.target, *self.target, 7 if self.bus else 0,
                               self.mode, self.bus, self.sync)
        elif cmd == p.GET_COORD:
            return struct.pack("<3f", *self.odom)
        elif cmd == p.IMU:
            return struct.pack("<B7fbB", 1,0,0,1,0,0, math.degrees(from_wheels(
                [v*s/60 for v,s in zip(self.target, BASELINE["meters_per_tick"])], BASELINE["arm_m"])[2]),25,0,0x68)
        elif cmd == p.BATTERY:
            return struct.pack("<I6H2B", 0,4000,4000,4000,0,12000,0,90,3)
        else:
            return b"\x05"
        return ok
