"""Interactive measurement and time-bounded acquisition."""

import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct
import threading

from . import protocol as p
from .model import marked_pose, tick_delta, wrap


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n")


def read_json(path):
    return json.loads(path.read_text())


def input_pose(prompt):
    print(prompt)
    while True:
        try:
            points = [float(x.replace(",", "."))/1000 for x in input("A_x A_y B_x B_y [мм] > ").split()]
            if len(points) != 4 or not all(math.isfinite(x) for x in points):
                raise ValueError("Введите четыре конечных числа")
            return marked_pose(points), points
        except ValueError as error:
            print(error)


class Journal:
    def __init__(self, client, directory, now):
        self.client, self.now = client, now
        self.files = {}
        self.sequence = None
        self.gaps = 0
        self.last_aux = -math.inf

        def close_open_files():
            for stream, _ in self.files.values():
                stream.close()

        headers = {
            "odometry": "host_receive_s,phase,stm_ms,sequence,flags,t1,t2,t3,x_m,y_m,yaw_rad",
            "commands": "host_s,kind,vx,vy,omega,wheel,tpm",
            "timing": "host_s,sequence,period_us,duration_us,max_period_us,read1_us,read2_us,read3_us,skew_us",
            "wheels": "host_s,tpm_at_ms,target1,target2,target3,tpm1,tpm2,tpm3,valid_mask,drive_mode,bus_mode,sync_write",
            "imu": "host_s,valid,ax,ay,az,gx,gy,gz,temp,error,address",
        }
        try:
            for name, header in headers.items():
                stream = (directory / f"{name}.csv").open("x", newline="")
                writer = csv.writer(stream)
                writer.writerow(header.split(","))
                self.files[name] = (stream, writer)
        except Exception:
            close_open_files()
            raise

    def emit(self, name, values):
        self.files[name][1].writerow(values)

    def close(self):
        for stream, _ in self.files.values():
            stream.close()

    def capture(self, phase):
        latest = self.client.sample()
        if latest is None:
            return
        if self.sequence is None:
            self.sequence = (latest.sequence - 1) & p.SEQUENCE_MASK
        count = (latest.sequence - self.sequence) & p.SEQUENCE_MASK
        if count > 512:
            self.gaps += count - 512
            self.sequence = (latest.sequence - 512) & p.SEQUENCE_MASK
            count = 512
        deadline = self.now() + .030
        for _ in range(min(count, 32)):
            if self.now() >= deadline:
                break
            self.sequence = (self.sequence+1) & p.SEQUENCE_MASK
            sample = latest if self.sequence == latest.sequence else self.client.sample(self.sequence)
            if sample is None:
                self.gaps += 1
                continue
            self.emit("odometry", (self.now(), phase, sample.stm_ms, sample.sequence,
                                   sample.flags, *sample.ticks, *sample.pose))
        if self.now() - self.last_aux >= .10:
            self.last_aux = self.now()
            self.emit("timing", (self.now(), *self.client.timing().values()))
            self.emit("wheels", (self.now(), *self.client.wheels().values()))
            self.emit("imu", (self.now(), *self.client.imu()))


def clock_anchor(client, now):
    observations = []
    for _ in range(9):
        before = now()
        ms = struct.unpack("<I", client.request(p.CLOCK))[0]
        after = now()
        observations.append({"host_s": (before+after)/2, "stm_ms": ms, "rtt_s": after-before})
    return min(observations, key=lambda row: row["rtt_s"])


def load_samples(path):
    with path.open(newline="") as stream:
        output = []
        for r in csv.DictReader(stream):
            output.append({key: (float(value) if key in ("host_receive_s","x_m","y_m","yaw_rad")
                                 else value if key == "phase" else int(value)) for key,value in r.items()})
    return output


def evaluate(directory):
    meta = read_json(directory/"session.json")
    measured = read_json(directory/"measurements.json")
    rows = load_samples(directory/"odometry.csv")
    pre = [r for r in rows if r["phase"] == "pre"]
    post = [r for r in rows if r["phase"] == "post"]
    result = {"result": "INCONCLUSIVE", "reference": measured.get("reference"),
              "samples": len(rows), "missing_samples": meta.get("missing_samples",0),
              "wheel_error_cycles": sum(r["flags"] & 7 != 7 for r in rows),
              "discontinuity_cycles": sum(bool(r["flags"] & p.DISCONTINUITY) for r in rows)}
    if not pre or not post:
        return result
    start, end = pre[-1], post[-1]
    span = rows[rows.index(start):rows.index(end)+1]
    angular = sum(wrap(b["yaw_rad"]-a["yaw_rad"]) for a,b in zip(span,span[1:]))
    displacement = end["x_m"]-start["x_m"], end["y_m"]-start["y_m"], angular
    result["odom_delta"] = displacement
    # Absolute total difference also bridges short missing frames. Extended spin
    # trials stay well inside half of the 32-bit counter range.
    counts = [tick_delta(end[f"t{i}"], start[f"t{i}"]) for i in (1,2,3)]
    result["delta_ticks"] = counts
    if measured.get("wheel") and measured.get("turns"):
        result["ticks_per_turn"] = abs(counts[measured["wheel"]-1]/measured["turns"])
    if measured.get("start") is not None and measured.get("end") is not None:
        a,b = measured["start"], measured["end"]
        real = (b[0]-a[0], b[1]-a[1], wrap(b[2]-a[2])+math.tau*measured.get("full_turns",0))
        errors = tuple(x-y for x,y in zip(displacement,real))
        distance = math.hypot(*real[:2])
        result.update(real_delta=real, position_error_mm=1000*math.hypot(*errors[:2]),
                      yaw_error_deg=math.degrees(errors[2]))
        if distance > .001:
            unit = (real[0]/distance,real[1]/distance)
            result["along_error_mm"] = 1000*(errors[0]*unit[0]+errors[1]*unit[1])
            result["cross_error_mm"] = 1000*(-errors[0]*unit[1]+errors[1]*unit[0])
        kind = meta["kind"]
        if kind in ("line","passive-line") and distance >= .10:
            error, limit, uncertainty = result["position_error_mm"], 10*distance, measured["u_mm"]
        elif kind in ("spin","passive-spin") and abs(real[2]) >= math.tau*.9:
            error = abs(result["yaw_error_deg"])
            limit, uncertainty = abs(real[2])/math.tau, measured["u_deg"]
        else:
            error = None
        if error is not None:
            result.update(limit=limit, uncertainty=uncertainty)
            valid = (meta.get("status") == "complete" and not result["missing_samples"] and
                     not result["discontinuity_cycles"] and not result["wheel_error_cycles"] and
                     measured.get("qualified", False))
            if valid:
                result["result"] = ("PASS" if error+uncertainty <= limit else
                                    "FAIL" if error-uncertainty > limit else "INCONCLUSIVE")
    timing_file = directory/"timing.csv"
    with timing_file.open(newline="") as stream:
        periods = sorted(int(r["period_us"]) for r in csv.DictReader(stream) if int(r["period_us"]) > 0)
    if len(rows) > 1:
        elapsed_ms = (rows[-1]["stm_ms"]-rows[0]["stm_ms"]) & 0xFFFFFFFF
        if elapsed_ms:
            sequence_span = (rows[-1]["sequence"]-rows[0]["sequence"]) & p.SEQUENCE_MASK
            result["mean_cycle_hz"] = sequence_span*1000/elapsed_ms
    if periods:
        result["period_us"] = {"sampled": len(periods), "median": statistics.median(periods),
                               "p99": periods[math.ceil(.99*len(periods))-1], "max": max(periods)}
    return result


def run(client, scenario, directory, args, now, sleep, simulation=None):
    directory.mkdir(parents=True, exist_ok=False)
    meta = {"scenario": scenario.key, "title": scenario.title, "kind": scenario.kind,
            "utc": datetime.now(timezone.utc).isoformat(), "simulation": simulation is not None,
            "configuration": client.config(), "firmware": args.firmware, "surface": args.surface,
            "load": args.load, "operator_notes": args.notes, "status": "started",
            "condition": args.condition, "ramp_s": args.ramp, "tpm_limit": args.tpm_limit,
            "bus": args.bus, "sync_write": args.experimental_sync_write}
    if args.image:
        meta["operator_supplied_image_sha256"] = hashlib.sha256(Path(args.image).read_bytes()).hexdigest()
    write_json(directory/"session.json", meta)
    manual = scenario.kind.startswith("passive") or scenario.kind == "encoder"
    measurement = {"start": None, "end": None, "reference": "none", "qualified": args.qualified,
                   "u_mm": args.u_mm, "u_deg": args.u_deg}
    if scenario.kind == "encoder":
        measurement.update(wheel=scenario.wheel, turns=scenario.turns)
    if args.measure and scenario.kind not in ("encoder", "wheel", "idle"):
        measurement["reference"] = "manual"
        measurement["start"], measurement["start_marks_m"] = input_pose("Отметьте переднюю A и заднюю B.")
    if simulation is not None:
        measurement.update(start=simulation.truth, reference="simulation", qualified=True, u_mm=0., u_deg=0.)
    origin = measurement["start"] or (0.,0.,0.)
    client.stop()
    client.reset((*origin[:2], wrap(origin[2])))
    before = client.stats()
    meta["battery_before"] = client.battery()
    meta["start_clock"] = clock_anchor(client, now)
    journal = Journal(client, directory, now)

    def record(seconds, phase):
        stop_at = now()+seconds
        while now() < stop_at:
            journal.capture(phase)
            sleep(min(.02, max(0,stop_at-now())))

    def operator_motion():
        if simulation is not None:
            raise ValueError("Для симуляции выберите автоматический сценарий")
        completed = threading.Event()
        error = []
        def prompt():
            try:
                input("Выполните движение вручную и после остановки нажмите Enter. ")
            except EOFError as exc:
                error.append(exc)
            finally:
                completed.set()
        threading.Thread(target=prompt, daemon=True).start()
        while not completed.is_set():
            record(.10, "motion")
        if error:
            raise error[0]

    try:
        if manual:
            client.drive(1)
        record(1., "pre")
        if manual:
            operator_motion()
        elif scenario.kind == "idle":
            record(scenario.segments[0].seconds, "motion")
        else:
            total = sum(s.seconds for s in scenario.segments) if scenario.kind != "wheel" else args.seconds
            client.drive(2, math.ceil((total + 1.5) * 1000))
            if scenario.kind == "wheel":
                until = now() + args.seconds
                while now() < until:
                    client.wheel(args.wheel, args.tpm)
                    journal.emit("commands",(now(),"wheel",0,0,0,args.wheel,args.tpm))
                    record(min(.04, max(0,until-now())), "motion")
            else:
                previous = (0.,0.,0.)
                for segment in scenario.segments:
                    start = now()
                    deadline = start + segment.seconds
                    while now() < deadline:
                        frac = min(1., (now()-start)/args.ramp) if args.ramp else 1.
                        velocity = tuple(a+frac*(b-a) for a,b in zip(previous,segment.velocity))
                        client.speed(velocity)
                        journal.emit("commands",(now(),"body",*velocity,0,0))
                        record(min(.04, max(0,deadline-now())), "motion")
                    previous = segment.velocity
            client.speed((0.,0.,0.))
            journal.emit("commands",(now(),"zero",0,0,0,0,0))
            client.stop()
        record(2., "post")
        meta["status"] = "complete"
    finally:
        try:
            client.stop()
            journal.emit("commands",(now(),"stop",0,0,0,0,0))
            meta["stats_before"], meta["stats_after"] = before, client.stats()
            meta["end_clock"] = clock_anchor(client, now)
        except (OSError, RuntimeError, ValueError) as exc:
            meta["final_transport_error"] = str(exc)
        finally:
            journal.close()
            meta["missing_samples"] = journal.gaps
            write_json(directory/"session.json", meta)
            write_json(directory/"measurements.json", measurement)
    if simulation is not None:
        simulation.advance()
        measurement["end"] = simulation.truth
        raw = simulation.truth[2]-origin[2]
        measurement["full_turns"] = round((raw-wrap(raw))/math.tau)
    elif measurement["reference"] == "manual":
        measurement["end"], measurement["end_marks_m"] = input_pose("Запишите обе конечные точки.")
        if scenario.angle_deg or scenario.kind == "route":
            measurement["full_turns"] = int(input("Число полных оборотов с учётом знака, сверх угла между метками [0] > ") or "0")
    write_json(directory/"measurements.json", measurement)
    result = evaluate(directory)
    write_json(directory/"result.json", result)
    return result
