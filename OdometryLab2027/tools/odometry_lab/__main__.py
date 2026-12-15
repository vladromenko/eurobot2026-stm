import argparse
from contextlib import nullcontext
from datetime import datetime
import csv
import json
import math
from pathlib import Path
import struct
import sys
import time

from . import analysis, protocol as p
from .runner import evaluate, read_json, run, write_json
from .scenarios import catalog
from .simulator import Simulator, VirtualClock

ROOT = Path(__file__).resolve().parents[2]


def parser():
    ap = argparse.ArgumentParser(description="Стенд одометрии Eurobot 2027")
    ap.add_argument("--port", help="Порт HL-RTU")
    ap.add_argument("--simulate", action="store_true")
    ap.add_argument("--timeout", type=float, default=.10)
    sub = ap.add_subparsers(dest="action", required=True)
    sub.add_parser("list")
    sub.add_parser("inspect")
    diagnostic = sub.add_parser("diagnostics")
    diagnostic.add_argument("--pings", type=int, default=1000)
    bench = sub.add_parser("run")
    bench.add_argument("scenario")
    bench.add_argument("--out", type=Path, default=ROOT/"results")
    bench.add_argument("--repeat", type=int, default=1)
    bench.add_argument("--measure", action="store_true")
    bench.add_argument("--qualified", action="store_true", help="Погрешность ручного эталона ранее проверена")
    bench.add_argument("--u-mm", type=float, default=3.)
    bench.add_argument("--u-deg", type=float, default=.3)
    bench.add_argument("--allow-motion", action="store_true")
    bench.add_argument("--surface", default="не указано")
    bench.add_argument("--load", default="не указано")
    bench.add_argument("--notes", default="")
    bench.add_argument("--condition", choices=("baseline","calibration","validation","exploratory"), default="baseline")
    bench.add_argument("--ramp", type=float, default=0., help="Интерполяция от предыдущего задания, в секундах")
    bench.add_argument("--image", type=Path)
    bench.add_argument("--wheel", type=int, choices=(1,2,3), default=1)
    bench.add_argument("--tpm", type=int, default=25000)
    bench.add_argument("--tpm-limit", type=int, default=9000000)
    bench.add_argument("--seconds", type=float, default=2.)
    bench.add_argument("--bus", choices=("ticks","separate","combined"), default="ticks")
    bench.add_argument("--experimental-sync-write", action="store_true")
    bench.add_argument("--config", type=Path)
    fault = sub.add_parser("watchdog")
    fault.add_argument("--allow-motion", action="store_true")
    bus = sub.add_parser("probe-bus")
    bus.add_argument("--samples", type=int, default=100)
    for action in ("report","calibrate","replay"):
        item = sub.add_parser(action)
        item.add_argument("input", type=Path)
        item.add_argument("output", type=Path)
        if action == "replay":
            item.add_argument("--configuration", type=Path, required=True)
            item.add_argument("--integrator", choices=("end","mid","se2"))
    val = sub.add_parser("acceptance")
    val.add_argument("input", type=Path)
    return ap


def print_json(value):
    print(json.dumps(value, ensure_ascii=False, indent=2))


def acceptance(root):
    required = {f"E-{key}-1000" for key in ("xp","xn","yp","yn")} | {"F-p-360","F-n-360"}
    results = {name: [] for name in required}
    groups = set()
    for path in analysis.runs(root):
        meta = read_json(path/"session.json")
        key = meta["scenario"]
        if meta["condition"] == "validation" and not meta["simulation"] and key in required:
            groups.add(json.dumps([meta["configuration"], meta.get("operator_supplied_image_sha256"), meta["surface"], meta["load"]],
                                  sort_keys=True))
            results[key].append(evaluate(path)["result"])
    output = {name:{state: values.count(state) for state in ("PASS","FAIL","INCONCLUSIVE")}
              for name,values in sorted(results.items())}
    passed = len(groups) == 1 and all(v["PASS"] >= 10 and not v["FAIL"] for v in output.values())
    print_json({"result":"PASS" if passed else "INCOMPLETE_OR_FAILED", "configurations":len(groups),"series":output})
    return 0 if passed else 1


def main():
    args = parser().parse_args()
    scenarios = catalog()
    if args.action == "list":
        for key,s in scenarios.items():
            print(f"{key:<22} {s.title}")
        return 0
    if args.action == "acceptance":
        return acceptance(args.input)
    if args.action == "report":
        print(f"Заездов в отчёте: {analysis.report(args.input,args.output)}")
        return 0
    if args.action == "calibrate":
        print_json(analysis.calibration(args.input,args.output))
        return 0
    if args.action == "replay":
        config = read_json(args.configuration)
        if args.integrator:
            config["integrator"] = ("end","mid","se2").index(args.integrator)
        with args.output.open("x", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("stm_ms","x_m","y_m","yaw_rad"))
            writer.writerows(analysis.replay(analysis.load_samples(args.input),config))
        return 0

    simulation = None
    if args.simulate:
        clock = VirtualClock()
        simulation = Simulator(clock)
        context = nullcontext(simulation)
        now, sleep = clock.now, clock.sleep
    elif args.port:
        import serial
        options = {"exclusive": True} if sys.platform.startswith(("linux","darwin")) else {}
        context = serial.Serial(args.port,921600,timeout=.003,write_timeout=.03,**options)
        now,sleep = time.monotonic,time.sleep
    else:
        raise ValueError("Укажите --port или --simulate")
    if not .01 <= args.timeout <= .1:
        raise ValueError("--timeout должен быть в диапазоне 0.01–0.10 с")
    with context as port:
        client = p.Client(port,args.timeout,now)
        info = client.identify()
        if args.action == "inspect":
            if info:
                print_json({"firmware":info,"config":client.config(),"stats":client.stats()})
            else:
                print_json({"firmware":"штатный режим чтения", "pose":client.pose(),
                            "speed":struct.unpack("<3f",client.request(p.GET_SPEED))})
            return 0
        if info is None:
            raise RuntimeError("Команда требует стендовую прошивку OD27")
        if args.action == "diagnostics":
            if args.pings < 1:
                raise ValueError("Нужен минимум один PING")
            timings, failures = [], 0
            for _ in range(args.pings):
                start = now()
                try:
                    client.request(p.PING)
                    timings.append((now()-start)*1000)
                except TimeoutError:
                    failures += 1
            print_json({"pings":args.pings, "failures":failures,"max_rtt_ms":max(timings,default=None),
                        "wheel_ids":info["motor_ids"], "stats":client.stats(),"battery":client.battery()})
            return int(bool(failures))
        if args.action == "probe-bus":
            if args.samples < 5:
                raise ValueError("Нужно не менее пяти наблюдений")
            client.stop()
            try:
                for mode in range(3):
                    before = client.stats()
                    client.ack(p.BUS_MODE,bytes((mode,0)))
                    timings, state = [], None
                    for _ in range(args.samples):
                        sleep(.02)
                        timings.append(client.timing())
                        state = client.wheels()
                    after = client.stats()
                    print_json({"mode":mode, "error_delta":[after[f"err{i}"]-before[f"err{i}"] for i in (1,2,3)],
                                "tpm_mask":state["valid_mask"], "max_period_us":max(t["period_us"] for t in timings),
                                "max_skew_us":max(t["skew_us"] for t in timings)})
            finally:
                client.ack(p.BUS_MODE,b"\0\0")
            return 0
        if args.action == "watchdog":
            if not (args.allow_motion or simulation):
                raise ValueError("На вывешенном шасси подтвердите --allow-motion")
            client.stop()
            client.reset()
            sleep(.12)
            before = client.stats()
            try:
                client.drive(2,1500)
                client.wheel(1,50000)
                sleep(.35)
                state = client.wheels()
                rearms = False
                try:
                    client.wheel(1,50000)
                    rearms = True
                except RuntimeError:
                    pass
                passed = state["drive_mode"] == 0 and client.stats()["watchdogs"] > before["watchdogs"] and not rearms
                print_json({"passed":passed,"wheel_state":state,"late_command_accepted":rearms})
                return 0 if passed else 1
            finally:
                client.stop()
        scenario = scenarios.get(args.scenario)
        if scenario is None:
            raise ValueError("Неизвестный сценарий, см. list")
        active = not (scenario.kind.startswith("passive") or scenario.kind in ("idle","encoder"))
        if active and not (simulation or args.allow_motion):
            raise ValueError("Подтвердите разрешение на движение флагом --allow-motion")
        if not (args.repeat >= 1 and .05 <= args.seconds <= 55 and 0 <= args.ramp <= 10 and
                math.isfinite(args.u_mm) and math.isfinite(args.u_deg) and min(args.u_mm,args.u_deg) >= 0):
            raise ValueError("Проверьте длительность, число повторов и погрешность эталона")
        if not 1000 <= args.tpm_limit <= 30000000:
            raise ValueError("Допустимый предел TPM от 1000 до 30000000")
        args.firmware = info
        client.stop()
        client.ack(p.BUS_MODE, bytes((("ticks","separate","combined").index(args.bus),
                                      args.experimental_sync_write)))
        client.ack(p.DRIVE_LIMIT,struct.pack("<i",args.tpm_limit))
        if args.config:
            client.apply(read_json(args.config))
        if active:
            from .model import to_wheels
            cfg = client.config()
            max_tpm = (abs(args.tpm) if scenario.kind == "wheel" else
                       max(abs(v*60/m) for seg in scenario.segments for v,m in zip(
                           to_wheels(seg.velocity,cfg["arm_m"]),cfg["meters_per_tick"])))
            if max_tpm > args.tpm_limit:
                raise ValueError(f"Сценарию нужно около {math.ceil(max_tpm)} TPM. Сначала проверьте доступный диапазон Maxon.")
        stamp = datetime.now().astimezone().strftime("%Y-%m-%d_%H%M%S_%f")
        for i in range(1,args.repeat+1):
            print(scenario.title)
            if active and simulation is None:
                input("Проверьте свободный участок и подготовьте отключение силового питания. Enter для запуска > ")
            folder = args.out/stamp/f"{scenario.key}_{i:02}"
            result = run(client,scenario,folder,args,now,sleep,simulation)
            print(folder)
            print_json(result)
        return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError,OSError,RuntimeError,KeyboardInterrupt,EOFError,struct.error) as error:
        print(f"Стенд: {error or type(error).__name__}", file=sys.stderr)
        sys.exit(2)
