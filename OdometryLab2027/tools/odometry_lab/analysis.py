"""Offline replay, calibration proposals and reports."""

import csv
from html import escape
import math
from pathlib import Path
import statistics

from .model import from_wheels, integrate, tick_delta, to_wheels, wrap
from .runner import evaluate, load_samples, read_json, write_json
from .protocol import BASELINED, DISCONTINUITY, INTEGRATED, WHEELS_VALID


def runs(root):
    return sorted(path.parent for path in root.rglob("session.json")
                  if (path.parent/"odometry.csv").is_file() and (path.parent/"measurements.json").is_file())


def replay(rows, config):
    pose = (0.,0.,0.)
    previous = None
    for row in rows:
        ticks = tuple(row[f"t{i}"] for i in (1,2,3))
        flags = row["flags"]
        if flags & DISCONTINUITY:
            previous = None
        elif flags & WHEELS_VALID == WHEELS_VALID:
            if previous is not None and flags & INTEGRATED:
                local = from_wheels([tick_delta(n,o)*s for n,o,s in zip(ticks,previous,config["meters_per_tick"])],
                                    config["arm_m"])
                pose = integrate(pose,local,config["integrator"])
            if flags & (BASELINED | INTEGRATED):
                previous = ticks
        yield row["stm_ms"], *pose


def calibration(root, output):
    selected = []
    for directory in runs(root):
        # Only explicitly marked, independently measured calibration runs enter the fit.
        meta = read_json(directory/"session.json")
        if meta.get("condition") != "calibration" or meta.get("simulation"):
            continue
        row = evaluate(directory)
        if ("real_delta" in row and row["reference"] == "manual" and
            not any(row[key] for key in ("missing_samples","discontinuity_cycles","wheel_error_cycles")) and
            meta.get("status") == "complete"):
            selected.append((directory,meta,row))
    if not selected:
        raise ValueError("Нет чистых ручных заездов с --condition calibration")
    config = selected[0][1]["configuration"]
    if any(meta["configuration"] != config for _,meta,_ in selected):
        raise ValueError("Калибровочная серия должна иметь одну конфигурацию")
    ratios = [[],[],[]]
    linear = []
    for directory,meta,row in selected:
        x,y,theta = row["real_delta"]
        count = row["delta_ticks"]
        if meta["kind"] in ("line","passive-line") and math.hypot(x,y) >= .25 and abs(theta) <= math.radians(1):
            initial = read_json(directory/"measurements.json")["start"][2]
            c,s = math.cos(initial),math.sin(initial)
            dx,dy = c*x+s*y, -s*x+c*y
            wheel_paths = to_wheels((dx,dy,theta),config["arm_m"])
            for i,(meters,ticks) in enumerate(zip(wheel_paths,count)):
                if abs(meters) >= .05 and ticks:
                    ratios[i].append(meters/ticks)
            linear.append(str(directory))
    if any(len(values) < 3 for values in ratios) or any(x <= 0 for values in ratios for x in values):
        raise ValueError("Нужно минимум три согласованных линейных замера для каждого колеса. Проверьте карту и знаки.")
    scales = [statistics.median(values) for values in ratios]
    arms = []
    angular = []
    for directory,meta,row in selected:
        x,y,theta = row["real_delta"]
        if (meta["kind"] in ("spin","passive-spin") and abs(theta) >= math.tau*.9 and math.hypot(x,y) < .03):
            arms.append(-sum(s*t for s,t in zip(scales,row["delta_ticks"]))/(3*theta))
            angular.append(str(directory))
    if len(arms) < 3 or any(x <= 0 for x in arms):
        raise ValueError("Нужно минимум три согласованных замера поворота на полный оборот")
    candidate = {"meters_per_tick": scales, "arm_m": statistics.median(arms), "integrator": config["integrator"],
                 "linear_runs": linear, "spin_runs": angular}
    write_json(output,candidate)
    return candidate


def plot_series(series, title, x_label, y_label):
    points = [point for _,data in series for point in data if all(math.isfinite(v) for v in point)]
    if not points:
        return ""
    x,y = zip(*points)
    dx,dy = max(max(x)-min(x),1e-6), max(max(y)-min(y),1e-6)
    isotropic = x_label == "X [м]" and y_label == "Y [м]"
    sx,sy = 570/dx,210/dy
    if isotropic:
        sx = sy = min(sx,sy)
    colors = ("#226398","#c04432","#208254")
    legend, paths = [],[]
    stride = max(1,len(points)//4000)
    for (name,data), color in zip(series,colors):
        d = " ".join(f"{45+(a-min(x))*sx:.2f},{247-(b-min(y))*sy:.2f}"
                     for a,b in data[::stride] if math.isfinite(a) and math.isfinite(b))
        paths.append(f'<polyline points="{d}" fill="none" stroke="{color}" stroke-width="1.5"/>')
        legend.append(f'<span style="color:{color}">{escape(name)}</span>')
    return (f"<figure><h4>{escape(title)}</h4>" + " · ".join(legend) +
            f'<svg viewBox="0 0 650 278" role="img"><path d="M45 35V247H615" fill="none" stroke="#555"/>'
            '<text x="7" y="22">' + escape(y_label) + '</text><text x="600" y="270">' + escape(x_label) +
            f'</text><text x="45" y="263">{min(x):.3g}</text><text x="{max(60,45+dx*sx-35):.1f}" y="263">{max(x):.3g}</text>'
            f'<text x="4" y="247">{min(y):.3g}</text><text x="4" y="{min(230,247-dy*sy):.1f}">{max(y):.3g}</text>'
            + "".join(paths) + "</svg></figure>")


def report(root, output):
    output.mkdir(parents=True, exist_ok=True)
    pages, summary, by_case = [], [], {}
    for path in runs(root):
        result = evaluate(path)
        meta = read_json(path/"session.json")
        ext = read_json(path/"vive_comparison.json") if (path/"vive_comparison.json").exists() else {}
        short = str(path.relative_to(root)) if path != root else root.name
        summary.append((short,meta["scenario"],result["result"],result.get("position_error_mm"),
                        result.get("yaw_error_deg"),result["missing_samples"],ext.get("rmse_mm")))
        by_case.setdefault(meta["scenario"],[]).append(result)
        rows = load_samples(path/"odometry.csv")
        figure = plot_series([("STM32",[(r["x_m"],r["y_m"]) for r in rows])],
                             "Траектория", "X [м]", "Y [м]")
        if rows:
            start = rows[0]["stm_ms"]
            figure += plot_series([(f"Колесо {i}",[((r["stm_ms"]-start)&0xFFFFFFFF,r[f"t{i}"]) for r in rows])
                                   for i in (1,2,3)],"Накопленные тики","Время [мс]","Тики")
        if rows:
            timestamp = lambda r: ((r["stm_ms"]-start) & 0xFFFFFFFF)/1000
            yaw = rows[0]["yaw_rad"]
            angles = [(timestamp(rows[0]),math.degrees(yaw))]
            speeds = []
            for a,b in zip(rows,rows[1:]):
                yaw += wrap(b["yaw_rad"]-a["yaw_rad"])
                angles.append((timestamp(b),math.degrees(yaw)))
                dt = timestamp(b)-timestamp(a)
                if dt > 0 and b["flags"] & INTEGRATED:
                    speeds.append((timestamp(b),math.hypot(b["x_m"]-a["x_m"],b["y_m"]-a["y_m"])/dt))
            figure += plot_series([("Энкодеры",angles)],"Курс","Время [с]","Курс [°]")
            figure += plot_series([("Энкодеры",speeds)],"Модуль скорости","Время [с]","Скорость [м/с]")
            with (path/"wheels.csv").open(newline="") as stream:
                wheel_rows = list(csv.DictReader(stream))
            for i in (1,2,3):
                sampled = [(((int(r["tpm_at_ms"])-start)&0xFFFFFFFF)/1000,int(r[f"tpm{i}"]))
                           for r in wheel_rows if int(r["valid_mask"]) & (1<<(i-1)) and
                           ((int(r["tpm_at_ms"])-start)&0xFFFFFFFF) < 600_000]
                if sampled:
                    # Wheel telemetry time stamps describe the last TPM poll.
                    target = [(((int(r["tpm_at_ms"])-start)&0xFFFFFFFF)/1000,int(r[f"target{i}"]))
                              for r in wheel_rows if int(r["valid_mask"]) & (1<<(i-1)) and
                              ((int(r["tpm_at_ms"])-start)&0xFFFFFFFF) < 600_000]
                    derived = []
                    for a,b in zip(rows,rows[1:]):
                        dt = timestamp(b)-timestamp(a)
                        if dt > 0 and a["flags"] & (1<<(i-1)) and b["flags"] & (1<<(i-1)):
                            derived.append((timestamp(b),60*tick_delta(b[f"t{i}"],a[f"t{i}"])/dt))
                    figure += plot_series([("Задание на момент запроса",target),("Регистр",sampled),
                                           ("По тикам",derived)],f"Колесо {i}","Время [с]","TPM")
        comparisons = (path/"vive_comparison.csv")
        if comparisons.exists():
            with comparisons.open(newline="") as stream:
                paired = [{k:float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
            figure += plot_series([("STM32",[(r["ox"],r["oy"]) for r in paired]),
                                   ("Vive",[(r["vx"],r["vy"]) for r in paired])],
                                  "Сравнение в координатах поля","X [м]","Y [м]")
            figure += plot_series([("Положение",[(r["seconds"],r["error_mm"]) for r in paired])],
                                  "Ошибка вдоль траектории","Время [с]","Ошибка [мм]")
            figure += plot_series([("Курс",[(r["seconds"],r["error_deg"]) for r in paired])],
                                  "Ошибка курса","Время [с]","Ошибка [°]")
        pages.append(f"<details><summary>{escape(short)} · {result['result']}</summary>"
                     f"<pre>{escape(str(result))}</pre>{figure}</details>")
    def rounded(value):
        return round(value, 4) if value is not None else ""
    with (output/"summary.csv").open("w",newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("run","scenario","result","position_error_mm","yaw_error_deg","lost","vive_rmse_mm"))
        for row in summary:
            writer.writerow(row[:3]+tuple(rounded(v) for v in row[3:]))
    grouped = []
    for name, records in sorted(by_case.items()):
        for field in ("position_error_mm","yaw_error_deg","ticks_per_turn"):
            data = sorted(r[field] for r in records if field in r)
            if data:
                grouped.append((name,field,len(data),statistics.mean(data),statistics.median(data),
                                statistics.stdev(data) if len(data)>1 else 0.,data[math.ceil(.95*len(data))-1],max(data)))
    with (output/"groups.csv").open("w",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(("scenario","metric","n","mean","median","sd","p95","max"))
        writer.writerows(grouped)
    table = "".join("<tr>"+"".join(f"<td>{escape(str(value if value is not None else '—'))}</td>" for value in row)+"</tr>" for row in summary)
    (output/"report.html").write_text(
        '<!doctype html><html lang="ru"><meta charset="utf-8"><title>Одометрия Eurobot 2027</title>'
        '<style>body{max-width:1000px;margin:2rem auto;padding:0 1rem;font:16px system-ui}td,th{padding:.4rem;text-align:left}'
        'pre{white-space:pre-wrap}svg{display:block;max-width:650px}details{margin:.5rem 0}</style>'
        '<h1>Одометрия Eurobot 2027</h1><table><tr><th>Заезд</th><th>Сценарий</th><th>Результат</th>'
        f'<th>мм</th><th>°</th><th>Пропуски</th><th>Vive RMSE, мм</th></tr>{table}</table>' + "".join(pages))
    return len(summary)
