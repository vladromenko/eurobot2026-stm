"""Host reference geometry and angles. Distances in m and angles in rad."""

import math

COS30 = math.sqrt(3) / 2
BASELINE = {"meters_per_tick": [math.tau * .03 / 86016] * 3, "arm_m": .1075, "integrator": 0}


def wrap(angle):
    return math.remainder(angle, math.tau)


def tick_delta(now, old):
    return (now - old + 2**31) % 2**32 - 2**31


def to_wheels(body, arm):
    x, y, angle = body
    return (-COS30 * x - y / 2 - arm * angle,
             COS30 * x - y / 2 - arm * angle, y - arm * angle)


def from_wheels(wheels, arm):
    a, b, c = wheels
    return ((b-a)/math.sqrt(3), (2*c-a-b)/3, -(a+b+c)/(3*arm))


def integrate(pose, local, integrator=2):
    x, y, phi = pose
    dx, dy, dphi = local
    angle = phi + (dphi if integrator == 0 else dphi / 2)
    half = dphi / 2
    scale = math.sin(half) / half if integrator == 2 and abs(half) > 1e-8 else 1.
    c, s = math.cos(angle), math.sin(angle)
    return x + scale * (c*dx-s*dy), y + scale * (s*dx+c*dy), phi+dphi


def marked_pose(points):
    ax, ay, bx, by = points
    if math.hypot(ax-bx, ay-by) < .10:
        raise ValueError("Расстояние между метками должно быть не меньше 100 мм")
    return (ax+bx)/2, (ay+by)/2, math.atan2(ay-by, ax-bx)
