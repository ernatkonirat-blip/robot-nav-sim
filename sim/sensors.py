"""
VL53L0X лазерлік қашықтық сенсорының моделі (дәрістегі (6.1)-(6.4)):
    z = h(x) + v,  v ~ N(0, σ²),  σ = 5 мм + 3 % · d
Сенсор 25° конус ішіндегі ең жақын бетке дейінгі қашықтықты береді.
Конус 7 сәулемен модельденеді, солардың ең кішісі алынады.
"""
import math

import numpy as np

from .config import TOF


def sensor_pose(x, y, th, s):
    """Сенсордың әлемдегі орны және бағыты: (6.5) түрлендіруі."""
    sx, sy, sa = s
    c, si = math.cos(th), math.sin(th)
    return x + c * sx - si * sy, y + si * sx + c * sy, th + sa


def measure(world, x, y, th, sensors, rng):
    """Әр сенсор үшін (қашықтық, нысана бар ма) қайтарады."""
    out = []
    half = TOF["fov"] / 2
    offs = np.linspace(-half, half, TOF["rays"])
    for s in sensors:
        ox, oy, a = sensor_pose(x, y, th, s)
        d = float(world.raycast(ox, oy, a + offs, TOF["range"]).min())
        if d < TOF["range"] - 1e-6:
            d = d + rng.normal(0, TOF["noise_abs"] + TOF["noise_rel"] * d)
            d = min(max(d, 0.03), TOF["range"])
            out.append((d, d < TOF["range"] * 0.99))
        else:
            out.append((TOF["range"], False))
    return out
