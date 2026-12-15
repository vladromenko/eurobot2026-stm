"""Optional OpenVR logger and offline alignment. Numpy is used only for field fitting."""

import argparse
from bisect import bisect_left
import csv
import math
from pathlib import Path
import statistics
import time

from .model import wrap
from .runner import load_samples, read_json, write_json


def capture(output, serial, hz):
    import openvr
    if not 1 <= hz <= 250:
        raise ValueError("Частота записи Vive должна быть от 1 до 250 Гц")
    system = openvr.init(openvr.VRApplication_Background)
    try:
        with output.open("x",newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("host_s","valid","connected","tracking_result","device_serial",
                             *(f"m{r}{c}" for r in range(3) for c in range(4))))
            deadline = time.monotonic()
            index = None
            while True:
                before = time.monotonic()
                poses = system.getDeviceToAbsoluteTrackingPose(openvr.TrackingUniverseStanding,0,
                                                               openvr.k_unMaxTrackedDeviceCount)
                sampled = (time.monotonic()+before)/2
                if index is None or not poses[index].bDeviceIsConnected:
                    index = None
                    for i, pose in enumerate(poses):
                        if not pose.bDeviceIsConnected:
                            continue
                        try:
                            name = system.getStringTrackedDeviceProperty(i, openvr.Prop_SerialNumber_String)
                        except openvr.OpenVRError:
                            continue
                        if isinstance(name,bytes):
                            name = name.decode()
                        if name == serial:
                            index = i
                            break
                if index is None:
                    writer.writerow((sampled,0,0,0,serial,*([0]*12)))
                else:
                    pose = poses[index]
                    m = pose.mDeviceToAbsoluteTracking.m
                    writer.writerow((sampled,int(pose.bPoseIsValid),int(pose.bDeviceIsConnected),
                                     pose.eTrackingResult,serial,*(m[r][c] for r in range(3) for c in range(4))))
                deadline += 1/hz
                if deadline < time.monotonic():
                    deadline = time.monotonic()
                time.sleep(max(0, deadline-time.monotonic()))
    finally:
        openvr.shutdown()


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def project(matrix, config):
    rotation, trans = config["rotation"], config["translation"]
    p = [sum(a*b for a,b in zip(axis,[row[3] for row in matrix]))+offset
         for axis,offset in zip(rotation,trans)]
    heading = [sum(a*b for a,b in zip(axis,[row[config["axis"]] for row in matrix])) for axis in rotation]
    if math.hypot(*heading[:2]) < .1:
        raise ValueError("Ось трекера практически вертикальна")
    yaw = wrap(math.atan2(heading[1],heading[0])+config["yaw_offset_rad"])
    c,s = math.cos(yaw),math.sin(yaw)
    x,y = config["mount"]
    return p[0] - c*x + s*y, p[1] - s*x - c*y, yaw


def matrix(row):
    return [[float(row[f"m{r}{c}"]) for c in range(4)] for r in range(3)]


def fit(source, output, mount, axis):
    import numpy as np
    rows = read_csv(source)
    training = [row for row in rows if row["role"] == "fit"]
    validation = [row for row in rows if row["role"] == "check"]
    if len(training) < 9 or len(validation) < 4:
        raise ValueError("Требуется ≥9 fit и ≥4 независимых check")
    b = np.array([[matrix(row)[k][3] for k in range(3)] for row in training])
    target = []
    for row in training:
        x,y,angle = (float(row[k]) for k in ("x_m","y_m","yaw_deg"))
        c,s = math.cos(math.radians(angle)),math.sin(math.radians(angle))
        target.append((x+c*mount[0]-s*mount[1],y+s*mount[0]+c*mount[1],0))
    a = np.array(target)
    if not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError("Неконечные координаты Vive")
    if np.linalg.matrix_rank(a-a.mean(axis=0),tol=.01) < 2:
        raise ValueError("Контрольные точки должны покрывать плоскость")
    u,_,vt = np.linalg.svd((b-b.mean(axis=0)).T @ (a-a.mean(axis=0)))
    sign = 1 if np.linalg.det(vt.T @ u.T) > 0 else -1
    rotation = vt.T @ np.diag((1,1,sign)) @ u.T
    translation = a.mean(axis=0)-rotation @ b.mean(axis=0)
    config = {"rotation":rotation.tolist(),"translation":translation.tolist(),"mount":mount,
              "axis":axis,"yaw_offset_rad":0.}
    yaw_offsets = [wrap(math.radians(float(row["yaw_deg"]))-project(matrix(row),config)[2])
                   for row in training]
    config["yaw_offset_rad"] = math.atan2(sum(map(math.sin,yaw_offsets)),sum(map(math.cos,yaw_offsets)))
    position,yaws = [],[]
    for row in validation:
        x,y,yaw = project(matrix(row),config)
        position.append(math.hypot(x-float(row["x_m"]),y-float(row["y_m"]))*1000)
        yaws.append(abs(math.degrees(wrap(yaw-math.radians(float(row["yaw_deg"]))))))
    config.update(check_mm=max(position),check_deg=max(yaws),
                  spatial_check_pass=max(position)<=3 and max(yaws)<=.3)
    write_json(output,config)
    return config


def compare(run, source, config_path, clock_offset, latency_ms, extra_u_ms):
    config = read_json(config_path)
    session = read_json(run/"session.json")
    a,b = session["start_clock"],session["end_clock"]
    delta_ms = (b["stm_ms"]-a["stm_ms"]) & 0xFFFFFFFF
    if delta_ms == 0:
        raise ValueError("Нет двух независимых отметок часов STM32")
    scale = (b["host_s"]-a["host_s"])/delta_ms
    if not .00098 <= scale <= .00102:
        raise ValueError("Разошлись часы STM32 и компьютера")
    uncertainty = 1 + 500*max(a["rtt_s"],b["rtt_s"]) + extra_u_ms
    odom = load_samples(run/"odometry.csv")
    if not odom:
        raise ValueError("Нет журнала одометрии")
    # Define tracker time in the clock domain of the odometry host.
    raw = read_csv(source)
    timestamps = [float(r["host_s"])+clock_offset-latency_ms/1000 for r in raw]
    if any(y <= x for x,y in zip(timestamps,timestamps[1:])):
        raise ValueError("Часы Vive немонотонны")
    poses = [project(matrix(r),config) if int(r["valid"]) and int(r["connected"]) and
             int(r["tracking_result"]) == 200 else None for r in raw]
    fields = ("seconds","ox","oy","vx","vy","error_mm","error_deg")
    paired, lost = [], 0
    prior = None
    max_sync_mm,max_sync_deg = 0.,0.
    for r in odom:
        if not r["flags"] & 8:
            continue
        elapsed = ((r["stm_ms"]-a["stm_ms"]) & 0xFFFFFFFF)*scale
        host = a["host_s"]+elapsed
        i = bisect_left(timestamps,host)
        if not (0 < i < len(raw) and poses[i-1] is not None and poses[i] is not None):
            lost += 1
            continue
        gap = timestamps[i]-timestamps[i-1]
        if gap > .05:
            lost += 1
            continue
        mix = (host-timestamps[i-1])/gap
        x0,y0,t0 = poses[i-1]
        dx,dy,dyaw = poses[i][0]-x0,poses[i][1]-y0,wrap(poses[i][2]-t0)
        x,y,yaw = x0+mix*dx,y0+mix*dy,t0+mix*dyaw
        if prior is not None and i != prior:
            max_sync_mm = max(max_sync_mm,math.hypot(dx,dy)*uncertainty/gap)
            max_sync_deg = max(max_sync_deg,abs(math.degrees(dyaw))*uncertainty/(1000*gap))
        prior = i
        error = math.hypot(r["x_m"]-x,r["y_m"]-y)*1000
        paired.append((elapsed,r["x_m"],r["y_m"],x,y,error,math.degrees(wrap(r["yaw_rad"]-yaw))))
    if not paired:
        raise ValueError("Нет пар поз. Проверьте перекрытие логов и часы компьютеров.")
    with (run/"vive_comparison.csv").open("w",newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(paired)
    errors = sorted(row[-2] for row in paired)
    result = {"pairs":len(paired),"missing_pairs":lost,"rmse_mm":math.sqrt(statistics.mean(x*x for x in errors)),
              "p95_mm":errors[math.ceil(.95*len(errors))-1],"max_mm":max(errors),"timing_uncertainty_ms":uncertainty,
              "time_budget_mm":max_sync_mm,"time_budget_deg":max_sync_deg,
              "spatial_check_pass":config["spatial_check_pass"],"dynamic_time_budget_pass":
                  uncertainty <= 3 and max_sync_mm <= 3 and max_sync_deg <= .3}
    write_json(run/"vive_comparison.json",result)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="action",required=True)
    logger = sub.add_parser("capture")
    logger.add_argument("output",type=Path)
    logger.add_argument("--serial",required=True)
    logger.add_argument("--hz",default=100.,type=float)
    calibrate = sub.add_parser("fit")
    calibrate.add_argument("control_csv",type=Path)
    calibrate.add_argument("output",type=Path)
    calibrate.add_argument("--mount",nargs=2,type=float,required=True)
    calibrate.add_argument("--axis",type=int,choices=(0,1,2),default=0)
    merge = sub.add_parser("compare")
    merge.add_argument("run",type=Path)
    merge.add_argument("poses",type=Path)
    merge.add_argument("calibration",type=Path)
    merge.add_argument("--clock-offset",type=float,default=0.,help="Одометрия минус Vive, секунды")
    merge.add_argument("--latency-ms",type=float,required=True)
    merge.add_argument("--extra-u-ms",type=float,required=True)
    args = ap.parse_args()
    if args.action == "capture":
        try:
            capture(args.output,args.serial,args.hz)
        except KeyboardInterrupt:
            pass
    elif args.action == "fit":
        print(fit(args.control_csv,args.output,args.mount,args.axis))
    else:
        if not all(math.isfinite(v) for v in (args.clock_offset,args.latency_ms,args.extra_u_ms)) or args.extra_u_ms < 0:
            ap.error("Укажите конечные оценки задержки и неотрицательную погрешность")
        print(compare(args.run,args.poses,args.calibration,args.clock_offset,args.latency_ms,args.extra_u_ms))


if __name__ == "__main__":
    main()
