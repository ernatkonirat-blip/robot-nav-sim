"""
Виртуалды орта: қабырғалар, статикалық және қозғалатын кедергілер,
LiDAR сәулелерін бақылау (ray casting) және соқтығысуды тексеру.
"""
import math
import numpy as np

from .config import ROBOT


class World:
    def __init__(self, mode_cfg, rng=None):
        self.size = mode_cfg.get("size")
        rects = list(mode_cfg.get("rects", []))
        if self.size:
            W, H, t = self.size[0], self.size[1], 0.05
            # бөлменің сыртқы қабырғалары
            rects += [(-t, -t, W + t, 0.0), (-t, H, W + t, H + t), (-t, 0.0, 0.0, H), (W, 0.0, W + t, H)]
        self.rects = np.array(rects, dtype=float).reshape(-1, 4)
        self.circles = np.array(mode_cfg.get("circles", []), dtype=float).reshape(-1, 3)
        self.movers = [dict(m) for m in mode_cfg.get("movers", [])]
        self.n_static_rects = len(mode_cfg.get("rects", []))

    # ---------- қозғалатын кедергілер ----------
    def update(self, dt):
        if not self.movers:
            return
        W, H = self.size
        for m in self.movers:
            m["x"] += m["vx"] * dt
            m["y"] += m["vy"] * dt
            xb, yb = m.get("xb", (0.3, W - 0.3)), m.get("yb", (0.3, H - 0.3))
            if (m["x"] < xb[0] and m["vx"] < 0) or (m["x"] > xb[1] and m["vx"] > 0):
                m["vx"] = -m["vx"]
            if (m["y"] < yb[0] and m["vy"] < 0) or (m["y"] > yb[1] and m["vy"] > 0):
                m["vy"] = -m["vy"]
            # бір-бірімен және статикалық шеңберлермен соқтығысса, кері бұрылады
            for c in self.circles:
                dx, dy = m["x"] - c[0], m["y"] - c[1]
                if math.hypot(dx, dy) < m["r"] + c[2] and (dx * m["vx"] + dy * m["vy"]) < 0:
                    m["vx"], m["vy"] = -m["vx"], -m["vy"]

    def all_circles(self):
        if not self.movers:
            return self.circles
        mv = np.array([[m["x"], m["y"], m["r"]] for m in self.movers])
        return np.vstack([self.circles, mv]) if len(self.circles) else mv

    # ---------- қашықтық ----------
    def clearance(self, cx, cy):
        """Нүктеден ең жақын кедергінің бетіне дейінгі қашықтық, м."""
        d = math.inf
        R = self.rects
        if len(R):
            dx = np.maximum(np.maximum(R[:, 0] - cx, 0.0), cx - R[:, 2])
            dy = np.maximum(np.maximum(R[:, 1] - cy, 0.0), cy - R[:, 3])
            d = float(np.min(np.hypot(dx, dy)))
        C = self.all_circles()
        if len(C):
            d = min(d, float(np.min(np.hypot(C[:, 0] - cx, C[:, 1] - cy) - C[:, 2])))
        return d

    def robot_clearance(self, x, y, th):
        cx = x + ROBOT["c_off"] * math.cos(th)
        cy = y + ROBOT["c_off"] * math.sin(th)
        return self.clearance(cx, cy) - ROBOT["radius"]

    # ---------- LiDAR ----------
    def raycast(self, ox, oy, angles, rmax):
        """Әр сәуле үшін ең жақын кедергіге дейінгі қашықтық (векторланған)."""
        dx, dy = np.cos(angles), np.sin(angles)
        best = np.full(len(angles), rmax)
        R = self.rects
        if len(R):
            with np.errstate(divide="ignore", invalid="ignore"):
                idx = np.where(np.abs(dx) < 1e-12, 1e-12, dx)
                idy = np.where(np.abs(dy) < 1e-12, 1e-12, dy)
                tx1 = (R[:, 0][:, None] - ox) / idx
                tx2 = (R[:, 2][:, None] - ox) / idx
                ty1 = (R[:, 1][:, None] - oy) / idy
                ty2 = (R[:, 3][:, None] - oy) / idy
            tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
            tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
            hit = (tmax >= np.maximum(tmin, 0.0))
            t = np.where(tmin > 0, tmin, 0.0)
            t = np.where(hit, t, np.inf)
            best = np.minimum(best, t.min(axis=0))
        C = self.all_circles()
        if len(C):
            ocx = ox - C[:, 0][:, None]
            ocy = oy - C[:, 1][:, None]
            b = ocx * dx + ocy * dy
            c = ocx ** 2 + ocy ** 2 - (C[:, 2] ** 2)[:, None]
            disc = b * b - c
            sq = np.sqrt(np.maximum(disc, 0.0))
            t = -b - sq
            t = np.where((disc >= 0) & (t > 0), t, np.inf)
            best = np.minimum(best, t.min(axis=0))
        return np.minimum(best, rmax)

    # ---------- эталон карта ----------
    def ground_truth_grid(self, res, org=-0.1):
        W, H = self.size
        nx, ny = int(math.ceil((W - 2 * org) / res)), int(math.ceil((H - 2 * org) / res))
        xs = (org + np.arange(nx) * res)[None, :]
        ys = (org + np.arange(ny) * res)[:, None]
        occ = np.zeros((ny, nx), bool)
        for x0, y0, x1, y1 in self.rects:
            occ |= (xs < x1) & (xs + res > x0) & (ys < y1) & (ys + res > y0)
        for cx, cy, r in self.circles:
            dx = np.maximum(np.maximum(xs - cx, 0.0), cx - (xs + res))
            dy = np.maximum(np.maximum(ys - cy, 0.0), cy - (ys + res))
            occ |= np.hypot(dx, dy) <= r
        return occ

    def describe(self):
        return dict(size=self.size,
                    rects=[[round(float(v), 3) for v in r] for r in self.rects],
                    circles=[[round(float(v), 3) for v in c] for c in self.circles])
