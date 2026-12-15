"""HL-RTU transport and the bench protocol, little-endian on the wire."""

from dataclasses import dataclass
import struct
import time

PING, GET_SPEED, GET_COORD, BATTERY, IMU = 0, 5, 7, 8, 0x18
(INFO, SNAPSHOT, WHEEL_STATE, STATS, CONFIG_GET, CONFIG_SET,
 RESET, DRIVE_MODE, WHEEL_COMMAND, STOP, LOG_READ, TIMING, BUS_MODE, BODY_COMMAND, CLOCK, DRIVE_LIMIT) = range(0x40, 0x50)
SEQUENCE_MASK = 0xFFFFFF
WHEELS_VALID, INTEGRATED, BASELINED, DISCONTINUITY, ARMED = 7, 8, 16, 32, 64
ACK = ("ok", "invalid request", "busy", "no sample", "not armed", "unsupported")


def frame(command, payload=b""):
    if len(payload) > 32:
        raise ValueError("HL-RTU payload exceeds 32 bytes")
    body = bytes((len(payload) + 2, command)) + payload
    return b"\xff\xff" + body + bytes((~sum(body) & 255,))


class Decoder:
    def __init__(self):
        self.data = bytearray()

    def feed(self, chunk):
        self.data.extend(chunk)
        frames = []
        while self.data:
            index = self.data.find(b"\xff\xff")
            if index < 0:
                self.data[:] = self.data[-1:] if self.data[-1] == 255 else b""
                break
            del self.data[:index]
            if len(self.data) < 3:
                break
            length = self.data[2]
            if not 2 <= length <= 34:
                del self.data[0]
                continue
            if len(self.data) < length + 3:
                break
            end = length + 3
            if sum(self.data[2:end]) & 255 != 255:
                del self.data[0]
                continue
            frames.append((self.data[3], bytes(self.data[4:end - 1])))
            del self.data[:end]
        return frames


@dataclass(frozen=True)
class Sample:
    stm_ms: int
    sequence: int
    flags: int
    ticks: tuple
    pose: tuple

    @classmethod
    def parse(cls, payload):
        ms, tag, *values = struct.unpack("<II3i3f", payload)
        return cls(ms, tag & SEQUENCE_MASK, tag >> 24, tuple(values[:3]), tuple(values[3:]))


class Client:
    def __init__(self, port, timeout=0.10, clock=time.monotonic):
        self.port, self.timeout, self.clock = port, timeout, clock
        self.lab = False

    def request(self, code, payload=b""):
        if not self.lab and code not in (PING, INFO, GET_COORD, GET_SPEED, BATTERY, IMU):
            raise RuntimeError("Сначала подтвердите протокол стендовой прошивки")
        self.port.reset_input_buffer()
        packet = frame(code, payload)
        if self.port.write(packet) != len(packet):
            raise OSError("UART short write")
        deadline = self.clock() + self.timeout
        decoder = Decoder()
        while self.clock() < deadline:
            chunks = decoder.feed(self.port.read(max(1, min(128, self.port.in_waiting))))
            for command, reply in chunks:
                if command == code:
                    return reply
        raise TimeoutError(f"Нет ответа на 0x{code:02X}")

    def identify(self):
        self.request(PING)
        try:
            payload = self.request(INFO)
        except TimeoutError:
            return None
        if len(payload) != 11 or payload[:6] != b"OD27\x01\x00":
            return None
        self.lab = True
        return {"protocol": 1, "rate_hz": int.from_bytes(payload[6:8], "little"),
                "motor_ids": list(payload[8:11])}

    def ack(self, code, payload=b""):
        reply = self.request(code, payload)
        if reply != b"\x00":
            status = ACK[reply[0]] if len(reply) == 1 and reply[0] < len(ACK) else reply.hex()
            raise RuntimeError(f"0x{code:02X} ответил {status}")

    def sample(self, sequence=None):
        payload = self.request(SNAPSHOT) if sequence is None else self.request(LOG_READ, struct.pack("<I", sequence))
        if payload == b"\x03":
            return None
        return Sample.parse(payload)

    def pose(self):
        return struct.unpack("<3f", self.request(GET_COORD))

    def stats(self):
        keys = ("cycles", "integrated", "err1", "err2", "err3", "discontinuities", "watchdogs", "age_ms")
        return dict(zip(keys, struct.unpack("<8I", self.request(STATS))))

    def timing(self):
        keys = ("sequence", "period_us", "duration_us", "max_period_us", "read1_us",
                "read2_us", "read3_us", "skew_us")
        return dict(zip(keys, struct.unpack("<8I", self.request(TIMING))))

    def wheels(self):
        values = struct.unpack("<I6i4B", self.request(WHEEL_STATE))
        return dict(zip(("tpm_at_ms", "target1", "target2", "target3", "tpm1", "tpm2",
                         "tpm3", "valid_mask", "drive_mode", "bus_mode", "sync_write"), values))

    def config(self):
        s1, s2, s3, arm, integrator = struct.unpack("<4fB", self.request(CONFIG_GET))
        return {"meters_per_tick": [s1, s2, s3], "arm_m": arm, "integrator": integrator}

    def apply(self, config):
        self.ack(CONFIG_SET, struct.pack("<4fB", *config["meters_per_tick"],
                                         config["arm_m"], config["integrator"]))

    def reset(self, pose=(0., 0., 0.)):
        self.ack(RESET, struct.pack("<3f", *pose))

    def drive(self, mode, duration_ms=0):
        self.ack(DRIVE_MODE, struct.pack("<BI", mode, duration_ms))

    def speed(self, speed):
        self.ack(BODY_COMMAND, struct.pack("<3f", *speed))

    def wheel(self, wheel, tpm):
        self.ack(WHEEL_COMMAND, struct.pack("<Bi", wheel - 1, tpm))

    def stop(self):
        self.ack(STOP)

    def battery(self):
        values = self.request(BATTERY)
        if len(values) != 18:
            return None
        _, *values = struct.unpack("<I6H2B", values)
        return {"voltage_mv": values[4], "current_ma_raw": values[5], "soc": values[6]}

    def imu(self):
        return struct.unpack("<B7fbB", self.request(IMU))
