"""
Басқару және жоспарлау.
  PathFollower  - 1-симуляция: берілген немесе қолмен сызылған жолмен жүру
                  (pure pursuit + бұрыштарда тоқтап, орнында бұрылу)
  NavController - 2, 3, 4-симуляциялар. Робот кедергілерді тек VL53L0X арқылы көреді:
                  өлшеулерді жадындағы торлы картаға жинап (6.5)-(6.6), DWA немесе APF
                  алгоритмімен жүреді. Қозғалатын кедергілер үшін TTC және CPA (10.1)-(10.4).
"""
import math
import time

import numpy as np

from .config import ROBOT, TOF
from .mapping import GridMap
from .sensors import sensor_pose


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ======================= Траектория пішіндері =======================
def shape_points(path, side=1.0, custom=None):
    s = side
    if path == "custom" and custom:
        pts = [(0.0, 0.0)] + [(float(p[0]), float(p[1])) for p in custom]
    elif path == "line":
        pts = [(0.0, 0.0), (2 * s, 0.0)]
    elif path == "circle":
        R = s / 2
        pts = [(R * math.sin(a), R - R * math.cos(a)) for a in np.linspace(0, 2 * math.pi, 73)]
    elif path == "eight":
        R = 0.4 * s
        c1 = [(R * math.sin(a), R - R * math.cos(a)) for a in np.linspace(0, 2 * math.pi, 73)]
        c2 = [(R * math.sin(a), -R + R * math.cos(a)) for a in np.linspace(0, 2 * math.pi, 73)]
        pts = c1 + c2[1:]
    else:
        pts = [(0.0, 0.0), (s, 0.0), (s, s), (0.0, s), (0.0, 0.0)]
    out = [pts[0]]
    for p in pts[1:]:                       # тым жақын нүктелерді алып тастау
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 0.03:
            out.append(p)
    return out


# ======================= 1. Жолмен жүру =======================
class PathFollower:
    """
    Pure pursuit: алда L_d қашықтықтағы нүктеге бағытталған доға, қисықтығы κ = 2·y_L / L_d².
    Жолдың өткір бұрышында (>45°) робот тоқтайды (ZUPT), орнында бұрылады, сосын жалғастырады.
    Робот өз орнын біріктірілген локализация бағасы бойынша біледі.
    """
    LD = 0.15

    def __init__(self, pts):
        P = np.array(pts, float)
        runs, cur = [], [P[0]]
        for i in range(1, len(P)):
            cur.append(P[i])
            if i < len(P) - 1:
                a1 = math.atan2(P[i, 1] - P[i - 1, 1], P[i, 0] - P[i - 1, 0])
                a2 = math.atan2(P[i + 1, 1] - P[i, 1], P[i + 1, 0] - P[i, 0])
                if abs(wrap(a2 - a1)) > math.radians(45):
                    runs.append(cur)
                    cur = [P[i]]
        runs.append(cur)
        self.runs = [self._densify(np.array(r)) for r in runs if len(r) >= 2]
        self.planned = [[round(float(x), 3), round(float(y), 3)] for x, y in P]
        length = sum(np.hypot(*np.diff(r, axis=0).T).sum() for r in self.runs)
        self.T = length / ROBOT["v_path"] * 1.5 + 8 * len(self.runs) + 10
        self.ri, self.idx = 0, 0
        self.state, self.ts, self.stop_dur = "stop", 0.0, 1.0   # басында 1 с тұрады (калибровка)
        self.done = False
        self.info = {}

    @staticmethod
    def _densify(r):
        out = [r[0]]
        for a, b in zip(r[:-1], r[1:]):
            n = max(1, int(math.hypot(*(b - a)) / 0.02))
            for k in range(1, n + 1):
                out.append(a + (b - a) * k / n)
        return np.array(out)

    def update(self, t, belief, meas=None):
        x, y, th = belief
        if self.done or t > self.T:
            self.done = True
            return 0.0, 0.0, None
        run = self.runs[self.ri]
        self.info = dict(state=self.state)
        if self.state == "stop":
            if t - self.ts >= self.stop_dur:
                self.state = "turn"
            return 0.0, 0.0, None
        if self.state == "turn":
            k = min(len(run) - 1, 5)
            h = math.atan2(run[k, 1] - run[0, 1], run[k, 0] - run[0, 0])
            err = float(wrap(h - th))
            if abs(err) < 0.03:
                self.state, self.ts = "go", t
                return 0.0, 0.0, None
            w = max(0.35, min(ROBOT["w_turn"], 2.5 * abs(err))) * (1 if err > 0 else -1)
            return 0.0, w, None
        # --- pure pursuit ---
        win = run[self.idx:self.idx + 40]
        self.idx += int(np.argmin(np.hypot(win[:, 0] - x, win[:, 1] - y)))
        end = run[-1]
        d_end = math.hypot(end[0] - x, end[1] - y)
        dirv = run[-1] - run[-2]
        passed = (x - end[0]) * dirv[0] + (y - end[1]) * dirv[1] > 0
        near_end = self.idx > 0.6 * len(run)            # тұйық жолда басы мен соңы бір нүкте
        if near_end and ((self.idx >= len(run) - 2 and d_end < 0.05) or (passed and d_end < 0.15)):
            self.ri += 1
            self.idx = 0
            if self.ri >= len(self.runs):
                self.done = True
                return 0.0, 0.0, None
            self.state, self.ts, self.stop_dur = "stop", t, 0.6
            return 0.0, 0.0, None
        rest = run[self.idx:]
        dd = np.hypot(rest[:, 0] - x, rest[:, 1] - y)
        j = int(np.argmax(dd >= self.LD)) if (dd >= self.LD).any() else len(rest) - 1
        tx, ty = rest[j]
        c, s = math.cos(-th), math.sin(-th)
        lx, ly = c * (tx - x) - s * (ty - y), s * (tx - x) + c * (ty - y)
        L2 = max(lx * lx + ly * ly, 1e-6)
        if lx < 0:
            return 0.0, ROBOT["w_turn"] * (1 if ly > 0 else -1), None
        v = ROBOT["v_path"] * max(0.3, min(1.0, d_end / 0.2))
        w = max(-ROBOT["w_turn"], min(ROBOT["w_turn"], v * 2 * ly / L2))
        return v, w, None


# ======================= Қозғалатын нүктелерді анықтау =======================
class DynamicDetector:
    """
    Бұрын бірнеше рет бос көрінген ұяшыққа енді сәуле тисе және оның 3×3 көршілерінде
    тұрақты «тиді» тарихы болмаса, бұл нүкте қозғалатын кедергіге тиесілі деп танылады.
    """

    def __init__(self, size, res=0.1):
        self.res = res
        W, H = size
        self.nx, self.ny = int(W / res) + 6, int(H / res) + 6
        self.free = np.zeros((self.ny, self.nx), np.int32)
        self.hit = np.zeros((self.ny, self.nx), np.int32)

    def _idx(self, x, y):
        ix = np.clip(np.floor(np.asarray(x) / self.res).astype(int) + 3, 0, self.nx - 1)
        iy = np.clip(np.floor(np.asarray(y) / self.res).astype(int) + 3, 0, self.ny - 1)
        return iy, ix

    def check(self, ox, oy, a, r, hit, rmax):
        S = np.arange(0.0, max(0.0, r - self.res), self.res * 0.7)
        if len(S):
            iy, ix = self._idx(ox + math.cos(a) * S, oy + math.sin(a) * S)
            flat = np.unique(iy * self.nx + ix)
            self.free.flat[flat] += 1
        if not hit:
            return False
        iy, ix = self._idx(ox + math.cos(a) * r, oy + math.sin(a) * r)
        iy, ix = int(iy), int(ix)
        y0, y1, x0, x1 = max(0, iy - 1), min(self.ny, iy + 2), max(0, ix - 1), min(self.nx, ix + 2)
        hn = int(self.hit[y0:y1, x0:x1].max())
        fr = int(self.free[iy, ix])
        self.hit[iy, ix] += 1
        return fr >= 4 and hn * 4 <= fr


class ObstacleTracker:
    """Қозғалатын нүктелерден кедергі центрі мен жылдамдығын бағалау: p(t+Δt) = p(t) + v·Δt (14.5)."""
    R_OBS = 0.15

    def __init__(self):
        self.tracks = []

    def update(self, t, pts, sensor_xy):
        centers = []
        for p in pts:                       # бет нүктесінен кедергі центріне ығысу
            d = np.array(p) - np.array(sensor_xy)
            n = np.linalg.norm(d)
            c = np.array(p) + (d / n * self.R_OBS if n > 1e-6 else 0)
            if all(math.hypot(c[0] - q[0], c[1] - q[1]) > 0.2 for q in centers):
                centers.append(c)
        used = set()
        for tr in self.tracks:
            best, bd = None, 0.45
            for j, c in enumerate(centers):
                d = math.hypot(c[0] - tr["x"], c[1] - tr["y"])
                if j not in used and d < bd:
                    best, bd = j, d
            if best is not None:
                used.add(best)
                c = centers[best]
                dt = max(1e-3, t - tr["t_obs"])
                vx, vy = (c[0] - tr["x_obs"]) / dt, (c[1] - tr["y_obs"]) / dt
                sp = math.hypot(vx, vy)
                if sp > 0.5:
                    vx, vy = vx * 0.5 / sp, vy * 0.5 / sp
                k = 0.3 if tr["n"] > 1 else 1.0
                tr["vx"] += k * (vx - tr["vx"]); tr["vy"] += k * (vy - tr["vy"])
                tr.update(x=float(c[0]), y=float(c[1]), x_obs=float(c[0]), y_obs=float(c[1]),
                          t=t, t_obs=t, n=tr["n"] + 1)
        for j, c in enumerate(centers):
            if j not in used:
                self.tracks.append(dict(x=float(c[0]), y=float(c[1]), x_obs=float(c[0]), y_obs=float(c[1]),
                                        vx=0.0, vy=0.0, t=t, t_obs=t, n=1))
        for tr in self.tracks:              # көрінбей тұрғанда тұрақты жылдамдықпен болжау
            if tr["t"] < t:
                tr["x"] += tr["vx"] * (t - tr["t"]); tr["y"] += tr["vy"] * (t - tr["t"]); tr["t"] = t
        self.tracks = [tr for tr in self.tracks if t - tr["t_obs"] < 2.5]
        return self.tracks


def ttc_cpa(rx, ry, rvx, rvy, tr):
    """(10.1)-(10.3): салыстырмалы жылдамдық, соқтығысу уақыты және ең аз қашықтық."""
    dx, dy = tr["x"] - rx, tr["y"] - ry
    vx, vy = tr["vx"] - rvx, tr["vy"] - rvy
    n2 = vx * vx + vy * vy
    dv = dx * vx + dy * vy
    if n2 < 1e-4 or dv >= 0:
        return math.inf, math.hypot(dx, dy)
    ttc = -dv / n2
    cpa = math.sqrt(max(0.0, dx * dx + dy * dy - dv * dv / n2))
    return ttc, cpa


# ======================= A* жоспарлау (жадтағы карта бойынша) =======================
def astar(occ, unknown, start, goal):
    """8 бағытты A*: f(n) = g(n) + h(n). Белгісіз ұяшықтарға қосымша құн (сақтық)."""
    import heapq
    ny, nx = occ.shape
    sy, sx = start
    gy, gx = goal
    INF = 1e18
    g = np.full((ny, nx), INF)
    came = -np.ones((ny, nx), np.int64)
    g[sy, sx] = 0.0
    h0 = math.hypot(gx - sx, gy - sy)
    heap = [(h0, 0.0, sy, sx)]
    nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    while heap:
        f, gc, y, x = heapq.heappop(heap)
        if (y, x) == (gy, gx):
            break
        if gc > g[y, x]:
            continue
        for dy, dx, c in nb:
            yy, xx = y + dy, x + dx
            if 0 <= yy < ny and 0 <= xx < nx and not occ[yy, xx]:
                ng = gc + c * (1.0 + 2.0 * unknown[yy, xx])   # белгісіз / кедергіге жақын ұяшық қымбатырақ
                if ng < g[yy, xx]:
                    g[yy, xx] = ng
                    came[yy, xx] = y * nx + x
                    heapq.heappush(heap, (ng + math.hypot(gx - xx, gy - yy), ng, yy, xx))
    if g[gy, gx] >= INF:
        return None
    path, cur = [], gy * nx + gx
    while cur >= 0:
        path.append(divmod(int(cur), nx))
        if path[-1] == (sy, sx):
            break
        cur = came[path[-1]]
    return path[::-1]


# ======================= 2-4. Навигация =======================
class NavController:
    """
    Бір VL53L0X сенсоры бар робот үшін «сканерле -> жоспарла -> жүр» циклі:
      1) орнында 360° айналып, айналаны жадтағы торлы картаға (6.6) жинайды;
      2) осы карта бойынша A* әдісімен мақсатқа жол табады (кедергілер робот радиусымен кеңейтіледі);
      3) жолдың белгілі бөлігімен (≈1 м) pure pursuit арқылы жүреді, алдыңғы сенсор бақылап тұрады;
      4) қайтадан сканерлейді. Қозғалатын кедергілер үшін TTC және CPA (10.1)-(10.4) есептеледі.
    """
    T_TH, D_SAFE = 2.0, 0.55        # дәрістегі (10.4): ескерту уақыты және қауіпсіз қашықтық
    PRES = 0.1                      # жоспарлау торының өлшемі, м

    def __init__(self, goals, size, sensors, algo="astar", dynamic=False, scan_at_wp=False,
                 T=150.0, tol=0.12, wp_tol=0.2):
        self.goals, self.gi = list(goals), 0
        self.size = size
        self.sensors = sensors
        self.dynamic = dynamic
        self.scan_at_wp = scan_at_wp
        self.T, self.tol, self.wp_tol = T, tol, wp_tol
        self.mem = GridMap(size)
        self.det = DynamicDetector(size) if dynamic else None
        self.tracker = ObstacleTracker() if dynamic else None
        self.tracks = []
        self.done = self.failed = False
        self.skipped = 0
        self.state = "scan"
        self.scan_acc, self.scan_prev = 0.0, None
        self.path = None                 # ағымдағы жол (әлем координаталары)
        self.pidx, self.move_len, self.move_start = 0, 0.0, None
        self.fail_plans = 0
        self.wait_since = None
        self.stall = False
        self.recover_until = -1.0
        self.n_bumps = 0
        self.v_prev = self.w_prev = 0.0
        self.r_prev, self.t_prev = None, None
        self.last_plan_ms = 0.0
        self.plan_times = []
        self.info = {}
        self.moving_hits = []
        self.t_goal_start = 0.0
        self.seg_len = 1.6 if scan_at_wp else 1.2     # бір сканнан кейін жүретін ең көп жол, м

    def current_goal(self):
        return self.goals[self.gi] if self.gi < len(self.goals) else None

    # ---------- өлшеулерді жадқа жинау: (6.5) координата түрлендіру, (6.6) тор ----------
    def sense(self, t, belief, meas):
        bx, by, bth = belief
        self.moving_hits = []
        dt = (t - self.t_prev) if self.t_prev is not None else None
        for k, (s, (r, hit)) in enumerate(zip(self.sensors, meas)):
            ox, oy, a = sensor_pose(bx, by, bth, s)
            moving = False
            if self.det is not None:
                moving = self.det.check(ox, oy, a, r, hit, TOF["range"])
                if hit and dt and self.r_prev is not None and self.r_prev[k][1] and abs(self.w_prev) < 0.3:
                    rdot = (r - self.r_prev[k][0]) / dt
                    if rdot + self.v_prev * math.cos(s[2]) < -0.12:
                        moving = True
            self.mem.update_cone(ox, oy, a, r, hit, TOF["range"], TOF["fov"], occupy=not moving)
            if hit and moving:
                self.moving_hits.append((ox + r * math.cos(a), oy + r * math.sin(a)))
        self.r_prev, self.t_prev = list(meas), t
        if self.tracker is not None:
            so = sensor_pose(bx, by, bth, self.sensors[len(self.sensors) // 2])
            self.tracks = self.tracker.update(t, self.moving_hits, so[:2])

    # ---------- жоспарлау торы ----------
    def _plan_grid(self):
        g, f = self.mem, int(round(self.PRES / self.mem.res))
        ny, nx = g.ny // f, g.nx // f
        L = g.L[:ny * f, :nx * f].reshape(ny, f, nx, f)
        occ = (L > 0.4).any(axis=(1, 3))
        unknown = (np.abs(L) < 0.05).all(axis=(1, 3))
        # қабырғалар бөлменің шекарасы ретінде белгілі емес: робот оны тек өлшеу арқылы біледі
        def inflate(m, n):
            out = m.copy()
            for dy in range(-n, n + 1):
                for dx in range(-n, n + 1):
                    if dx * dx + dy * dy <= n * n:
                        out |= np.roll(np.roll(m, dy, 0), dx, 1)
            return out
        # қозғалатын кедергілердің келесі 3 с ішіндегі болжамды орындары да бос емес деп саналады (14.5)
        for tr in self.tracks:
            if tr["n"] < 2:
                continue
            for tau in np.arange(0.0, 3.01, 0.25):
                px, py = tr["x"] + tr["vx"] * tau, tr["y"] + tr["vy"] * tau
                j, i = int((py - self.mem.org) / self.PRES), int((px - self.mem.org) / self.PRES)
                if 0 <= j < occ.shape[0] and 0 <= i < occ.shape[1]:
                    occ[j, i] = True
        n = int(round((ROBOT["radius"] + 0.15) / self.PRES))       # робот радиусы + 15 см қор ≈ 3 ұяшық
        big = inflate(occ, n)
        near = inflate(occ, n + 2) & ~big                          # кедергіге жақын аймақ: қосымша құн
        self._unknown = unknown
        return big, unknown.astype(float) + 0.6 * near, f

    def _cell(self, x, y, shape):
        ny, nx = shape
        i = int((x - self.mem.org) / self.PRES)
        j = int((y - self.mem.org) / self.PRES)
        return min(max(j, 0), ny - 1), min(max(i, 0), nx - 1)

    def _plan(self, bx, by, goal):
        t0 = time.perf_counter()
        occ, unk, f = self._plan_grid()
        s = self._cell(bx, by, occ.shape)
        gc = self._cell(goal[0], goal[1], occ.shape)
        occ[max(0, s[0] - 1):s[0] + 2, max(0, s[1] - 1):s[1] + 2] = False   # робот тұрған жер бос
        if occ[gc]:
            free = np.argwhere(~occ)
            if len(free):
                k = np.argmin(np.hypot(free[:, 0] - gc[0], free[:, 1] - gc[1]))
                gc = tuple(free[k])
        cells = astar(occ, unk, s, gc)
        self.plan_times.append((time.perf_counter() - t0) * 1000)
        if cells is None:
            return None
        pts = [(self.mem.org + (c[1] + 0.5) * self.PRES, self.mem.org + (c[0] + 0.5) * self.PRES) for c in cells]
        pts[0] = (bx, by)
        pts[-1] = goal if not occ[self._cell(goal[0], goal[1], occ.shape)] else pts[-1]
        # белгілі аймақпен шектеу: бірінші белгісіз ұяшыққа дейін ғана жүреміз
        known_len = len(pts)
        for k, c in enumerate(cells):
            if self._unknown[c] and k > 2:
                known_len = k
                break
        return pts, known_len

    def update(self, t, belief, meas):
        t0 = time.perf_counter()
        bx, by, bth = belief
        self.sense(t, belief, meas)
        front = meas[len(meas) // 2][0] if meas[len(meas) // 2][1] else TOF["range"]
        self.info = dict(state=self.state, front=round(front, 3))
        goal = self.current_goal()
        if goal is None or t >= self.T:
            self.done = True
            return self._ret(t0, 0.0, 0.0)

        # ---------- қозғалатын кедергілер: TTC, CPA, қауіп деңгейі (10.4) ----------
        risk, ttc_min, cpa_min = 0, math.inf, math.inf
        if self.dynamic:
            rvx, rvy = self.v_prev * math.cos(bth), self.v_prev * math.sin(bth)
            for tr in self.tracks:
                if tr["n"] < 2:
                    continue
                ttc, cpa = ttc_cpa(bx, by, rvx, rvy, tr)
                ttc_min, cpa_min = min(ttc_min, ttc), min(cpa_min, cpa)
                lvl = 2 if (ttc < self.T_TH and cpa < self.D_SAFE) else (1 if (ttc < self.T_TH or cpa < self.D_SAFE) else 0)
                risk = max(risk, lvl)
            self.info.update(risk=risk, ttc=None if math.isinf(ttc_min) else round(ttc_min, 2),
                             cpa=None if math.isinf(cpa_min) else round(cpa_min, 2))

        # ---------- тірелу (IMU және энкодер сәйкессіздігі) ----------
        if self.stall and t >= self.recover_until:
            self.stall = False
            self.n_bumps += 1
            self.recover_until = t + 0.8
            for da in (-0.5, -0.25, 0.0, 0.25, 0.5):
                self.mem.update_rays(bx, by, [bth + da], [0.2], 1.0)
            self.path = None
        if t < self.recover_until:
            self.info["state"] = "bump"
            if t >= self.recover_until - 0.05:
                self.state = "scan"
            return self._ret(t0, -0.10, 0.0)

        # ---------- мақсатқа жету ----------
        last = self.gi == len(self.goals) - 1
        d_goal = math.hypot(goal[0] - bx, goal[1] - by)
        if d_goal < (self.tol if last else self.wp_tol) or t - self.t_goal_start > (80.0 if self.scan_at_wp else 1e9):
            if d_goal >= (self.tol if last else self.wp_tol):
                self.skipped += 1
            self.gi += 1
            self.t_goal_start = t
            self.path = None
            if self.gi >= len(self.goals):
                self.done = True
                return self._ret(t0, 0.0, 0.0)
            self.state = "scan" if self.scan_at_wp else "plan"
            return self._ret(t0, 0.0, 0.0)

        # ---------- 360° сканерлеу ----------
        if self.state == "scan" and risk == 2:
            # сканерлеп тұрғанда кедергі жақындап келеді: одан қарсы бағытқа 0.6 м шегіну
            tr = min((q for q in self.tracks if q["n"] >= 2), key=lambda q: math.hypot(q["x"] - bx, q["y"] - by), default=None)
            if tr is not None:
                ax, ay = bx - tr["x"], by - tr["y"]
                n = math.hypot(ax, ay) or 1.0
                vx, vy = tr["vx"], tr["vy"]
                sp = math.hypot(vx, vy)
                if sp > 0.05:                       # кедергі қозғалысына перпендикуляр, одан алыс жаққа
                    px, py = -vy / sp, vx / sp
                    if px * ax + py * ay < 0:
                        px, py = -px, -py
                    ax, ay, n = px, py, 1.0
                goal_esc = (bx + 0.6 * ax / n, by + 0.6 * ay / n)
                self.path = PathFollower._densify(np.array([(bx, by), goal_esc]))
                self.full_path = [(bx, by), goal_esc]
                self.pidx, self.move_start = 0, (bx, by)
                self.scan_prev, self.scan_acc = None, 0.0
                self.state = "move"
        if self.state == "scan":
            if self.scan_prev is not None:
                self.scan_acc += abs(float(wrap(bth - self.scan_prev)))
            self.scan_prev = bth
            if self.scan_acc < 2 * math.pi:
                self.v_prev, self.w_prev = 0.0, 1.2
                return self._ret(t0, 0.0, 1.2)
            self.state, self.scan_prev, self.scan_acc = "plan", None, 0.0

        # ---------- жоспарлау ----------
        if self.state == "plan":
            res = self._plan(bx, by, goal)
            if res is None:
                self.fail_plans += 1
                if self.fail_plans > 4:
                    if last:
                        self.done = self.failed = True
                    else:
                        self.skipped += 1; self.gi += 1; self.fail_plans = 0
                    return self._ret(t0, 0.0, 0.0)
                self.state = "scan"
                return self._ret(t0, 0.0, 0.0)
            self.fail_plans = 0
            pts, known = res
            self.path = PathFollower._densify(np.array(pts[:max(2, known)], float))
            self.full_path = pts
            self.pidx, self.move_start = 0, (bx, by)
            self.state = "move"

        # ---------- жүру: pure pursuit, алдыңғы сенсор және қауіп деңгейі ----------
        if self.state in ("move", "wait"):
            if risk == 2 and self.wait_ok(bx, by):           # жоғары қауіп: тоқтап күту
                if self.state != "wait":
                    self.state, self.wait_since = "wait", t
                if t - self.wait_since < 8.0:
                    self.info["state"] = "wait"
                    return self._ret(t0, 0.0, 0.0)
            if self.state == "wait":
                self.state = "plan"
                return self._ret(t0, 0.0, 0.0)
            run = self.path
            win = run[self.pidx:self.pidx + 40]
            self.pidx += int(np.argmin(np.hypot(win[:, 0] - bx, win[:, 1] - by)))
            moved = math.hypot(bx - self.move_start[0], by - self.move_start[1])
            end = run[-1]
            if self.pidx >= len(run) - 2 or moved > self.seg_len:
                reached_goal_path = math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.05
                self.state = "plan" if reached_goal_path and moved <= self.seg_len else "scan"
                return self._ret(t0, 0.0, 0.0)
            rest = run[self.pidx:]
            dd = np.hypot(rest[:, 0] - bx, rest[:, 1] - by)
            j = int(np.argmax(dd >= 0.18)) if (dd >= 0.18).any() else len(rest) - 1
            tx, ty = rest[j]
            c, s = math.cos(-bth), math.sin(-bth)
            lx, ly = c * (tx - bx) - s * (ty - by), s * (tx - bx) + c * (ty - by)
            err = math.atan2(ly, lx)
            if abs(err) > 0.6:                               # алдымен бағытқа бұрылу
                w = max(0.4, min(1.4, 2.5 * abs(err))) * (1 if err > 0 else -1)
                self.v_prev, self.w_prev = 0.0, w
                return self._ret(t0, 0.0, w)
            if front < 0.22:                               # күтпеген кедергі алда: тоқтап, қайта сканерлеу
                self.state = "scan"
                return self._ret(t0, 0.0, 0.0)
            vmax = 0.10 if risk == 1 else 0.18              # орташа қауіп: баяулау
            v = vmax * max(0.3, min(1.0, (front - 0.2) / 0.4))
            w = max(-1.4, min(1.4, v * 2 * ly / max(lx * lx + ly * ly, 1e-6)))
            self.v_prev, self.w_prev = v, w
            return self._ret(t0, v, w)
        return self._ret(t0, 0.0, 0.0)

    def wait_ok(self, bx, by):
        """Тоқтап күту тек кедергі роботтың өз орнына бағытталмаса ғана қауіпсіз."""
        for tr in self.tracks:
            if tr["n"] < 2:
                continue
            ttc, cpa = ttc_cpa(bx, by, 0.0, 0.0, tr)       # робот тұрса
            if ttc < self.T_TH and cpa < ROBOT["radius"] + ObstacleTracker.R_OBS + 0.05:
                return False                                # тұрса да соқтығысады: жүре беру керек
        return True

    def _ret(self, t0, v, w):
        self.v_prev, self.w_prev = v, w
        self.last_plan_ms = self.plan_times[-1] if self.plan_times else 0.0
        return v, w, None

    def path_world(self):
        if self.path is None or self.state not in ("move", "wait"):
            return None
        P = self.full_path
        step = max(1, len(P) // 40)
        return [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in P[::step]] + [[round(float(P[-1][0]), 3), round(float(P[-1][1]), 3)]]
