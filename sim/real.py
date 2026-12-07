"""
Нақты робот: роботтың «миы» Python-да (браузерде, Pyodide).

ESP32 тек көпір қызметін атқарады: датчиктерді оқып, Bluetooth (BLE) арқылы жібереді
және келген команда бойынша моторлар мен сервоны айналдырады. Қалғанының бәрі осында:
  - үш бағалау: одометрия (1)-(5), INS (гиро + акселерометр, ZUPT), гибрид
  - торлы карта (Occupancy Grid, log-odds, VL53L0X конус моделі)
  - маршрут нүктелерімен жүру және кедергіні сканерлеп айналып өту
MockRobot — робот қосылмағанда сайтты тексеруге арналған виртуал робот.
Ол нақты ESP32-мен бірдей телеметрия форматын береді.
"""
import math
import time

import numpy as np

from .mapping import GridMap
from .planner import astar
from .world import World

SCAN_ANG = list(range(30, 151, 10))  # серво бұрыштары (90 = алға, >90 = солға)
RMAX = 1.5                           # картаға түсіретін VL53L0X қашықтығы, м
FOV = math.radians(25)

P = dict(
    r=0.033, b=0.13, s_off=0.05,     # дөңгелек радиусы, дөңгелектер арасы, сенсордың алға ығысуы (м)
    motor="4wd", ticks=20, vmax=0.26,
    base=60, slow=45, turn_max=60, turn_min=42, kp=70.0, back_pct=50, back_time=2.0, rot_limit=10.0,
    wp_tol=0.06,                     # нүктеге жетті, м
    avoid=0.30,                      # осыдан жақын кедергі -> сканерлеу, м
    stop=0.15,                       # айналып өту кезінде осыдан жақын -> тоқта, м
    clear=0.50,                      # бос бағыт, м
    adv=0.35, back=0.12, max_avoid=25, turn_tol=0.08,
    sign_l=1, sign_r=1, sign_g=1, sign_a=1,
    inv_l=0, inv_r=0, swap=0,        # мотор сымдары: сол/оң кері жалғанған, сол мен оң орын ауысқан
)

# Мотор түріне қарай баптаулар
PROFILES = {
    # DC редукторлы мотор + L298N + LM393 (20 саңылаулы диск)
    "dc": dict(motor="dc", ticks=20, vmax=0.26, base=60, slow=45, turn_max=60, turn_min=42, kp=70.0,
               back_pct=50, back_time=2.0, rot_limit=10.0, b=0.13, s_off=0.05,
               avoid=0.30, stop=0.15, clear=0.50, adv=0.35, turn_tol=0.08),
    # 4WD: 4 DC мотор (әр жақта екеуі параллель), L298N, LM393. Сырғанай бұрылады: бұрылуға көп күш керек,
    # энкодер бойынша бағыт үшін тиімді ен b_eff ≈ 0.20 м (дөңгелек орталары 0.122 м). Сенсор центрден 0.10 м алда.
    # Нақты 4WD жылдам, ал Bluetooth + VL53L0X кідірісі ~0.1–0.2 с: сондықтан баяу жүреді, кедергіні ертерек
    # (40 см) байқайды, бұрылыс дәлдігі кеңірек (сырғанай бұрылғанда асып кетпеуі үшін).
    "4wd": dict(motor="4wd", ticks=20, vmax=0.26, base=48, slow=40, turn_max=78, turn_min=60, kp=70.0,
                back_pct=55, back_time=2.0, rot_limit=12.0, b=0.20, s_off=0.10,
                avoid=0.40, stop=0.22, clear=0.55, adv=0.40, turn_tol=0.14),
    # 28BYJ-48 + ULN2003: бір айналым = 4096 жарты қадам, 100 % = 900 жарты қадам/с
    "step": dict(motor="step", ticks=4096, vmax=0.045, base=85, slow=60, turn_max=90, turn_min=55, kp=110.0,
                 back_pct=80, back_time=5.0, rot_limit=25.0, b=0.13, s_off=0.05,
                 avoid=0.30, stop=0.15, clear=0.50, adv=0.35, turn_tol=0.08),
}


# Эксперимент сценарийлері (тапсырма 7.2: «Навигация түрлері» жолы). Нақты роботта да, виртуалда да
# датчик деректеріне Python ішінде қосылады, сондықтан үш әдіс бірдей бастапқы деректермен салыстырылады.
SCENARIOS = {
    "S1": dict(title="S1: қалыпты қозғалыс", desc="Датчик деректері өзгертілмейді."),
    "S2": dict(title="S2: сенсорлық қателер",
               desc="Энкодер масштабы: сол +3 %, оң −2 %; гироскоп дрейфі 0.3 °/с + шу; акселерометр ығысуы 0.03 g + шу."),
    "S3": dict(title="S3: сигнал жоғалуы және тайғанау",
               desc="Бастаудан кейін 6–9 с: сол дөңгелек 30 % тайғанайды (энкодер артық санайды); 16–19 с: сол энкодер сигналы жоғалады."),
}


def set_profile(name):
    P.update(PROFILES.get(name, PROFILES["4wd"]))


STATES = {
    "idle": "Күтуде", "manual": "Қолмен басқару", "goto": "Нүктеге бара жатыр",
    "scan": "Кедергі: сканерлеу", "turn": "Бос бағытқа бұрылу", "adv": "Кедергіні айналып өту",
    "back": "Тұрып қалды: артқа шегіну", "done": "Маршрут бітті", "fail": "Жол табылмады",
}
AUTO = ("goto", "scan", "turn", "adv", "back")

# телеметрия жалаулары (ESP32 -> сайт)
F_MPU, F_TOF, F_MAGL, F_MAGR, F_BUSY = 1, 2, 4, 8, 16


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Brain:
    def __init__(self):
        self.wps = []
        self.radar = True
        self.scan_seq = 0            # ESP32-ге жіберілетін «бір рет сканерле» нөмірі
        self.scn = "S1"
        self.virtual = False
        self.runs = []
        self.runs_dirty = True
        self.rng = np.random.default_rng(1)
        self.reset()

    # ---------------- күйді нөлдеу ----------------
    def reset(self):
        self.X = self.Y = self.Xo = self.Yo = self.Xi = self.Yi = 0.0
        self.th_e = self.th_g = 0.0
        self.vi = 0.0
        self.ax_bias = None
        self.prev = None
        self.t = None
        self.t0 = None
        self.stop_t = 0.0
        self.dl = self.dr = 0.0
        self.grid = GridMap((2.0, 2.0), res=0.05, org=-3.0)   # [-3, 5] м шаршы
        self.new_pts = []
        self.dist = {a: None for a in SCAN_ANG}
        self.front = None
        self.front_t = -9.0
        self.servo = 90
        self.flags = 0
        self.state = "idle"
        self.wi = 0
        self.avoid_n = 0
        self.cmd = [0, 0]
        self.manual = [0, 0]
        self.blocked = False
        self.scan_mode = 0
        self.scan_req = None
        self.turn_target = 0.0
        self.rescan = False
        self.adv0 = (0.0, 0.0)
        self.prog = (0.0, 0.0, 0.0)
        self.why = ""
        self.run_reset()
        self.bad = []                # тіреліп қалған бағыттар (осы нүкте үшін)
        self.back_t = 0.0
        self.rot_t = None
        self.log = []
        self.map_t = -9.0
        self.n_tel = 0
        self.rate_t = None
        self.rate = 0.0
        self.grid_dirty = True

    # ---------------- көрсеткіштер (тапсырма 8-бөлім) ----------------
    def run_reset(self):
        self.run_t0 = None
        self.run_len = {"odo": 0.0, "ins": 0.0, "hyb": 0.0}
        self.min_front = None
        self.bumps = 0
        self.scans = 0
        self.plan_ms = []
        self.step_ms = []
        self.err = {k: [0.0, 0.0, 0, 0.0, 0.0] for k in ("odo", "ins", "hyb")}   # Σe², Σ|e|, n, соңғы e, θ қатесі
        self.err_hist = []
        self.new_err = []
        self.err_t = -9.0
        self.truth = None

    def run_time(self):
        return 0.0 if self.run_t0 is None or self.t is None else self.t - self.run_t0

    def set_truth(self, x, y, th):
        """Виртуал роботтың нақты орны -> әр әдістің локализация қатесі (RMSE (9), MAE (10))."""
        self.truth = (x, y, th)
        if self.run_t0 is None or self.state not in AUTO:
            return
        est = {"odo": (self.Xo, self.Yo, self.th_e), "ins": (self.Xi, self.Yi, self.th_g), "hyb": (self.X, self.Y, self.th_g)}
        cur = {}
        for k, (ex, ey, eth) in est.items():
            e = math.hypot(ex - x, ey - y)
            a = self.err[k]
            a[0] += e * e; a[1] += e; a[2] += 1; a[3] = e; a[4] = abs(wrap(eth - th))
            cur[k] = round(e, 4)
        tr = self.run_time()
        if tr - self.err_t >= 0.5:
            self.err_t = tr
            row = (round(tr, 1), cur["odo"], cur["ins"], cur["hyb"])
            self.err_hist.append(row)
            self.new_err.append(row)

    def metrics(self):
        m = dict(T=round(self.run_time(), 1), len={k: round(v, 3) for k, v in self.run_len.items()},
                 min_front=None if self.min_front is None else round(self.min_front, 3),
                 bumps=self.bumps, scans=self.scans,
                 plan_ms=round(float(np.mean(self.plan_ms)), 2) if self.plan_ms else 0.0,
                 step_ms=round(float(np.mean(self.step_ms)), 3) if self.step_ms else 0.0)
        m["load"] = round(m["step_ms"] / 50.0 * 100, 2)          # 20 Гц циклдің қанша пайызы
        if any(a[2] for a in self.err.values()):
            m["err"] = {k: dict(rmse=round(math.sqrt(a[0] / a[2]), 4), mae=round(a[1] / a[2], 4),
                                cur=round(a[3], 4), head=round(a[4], 4)) for k, a in self.err.items() if a[2]}
        return m

    def finish_run(self, ok):
        """Маршрут біткенде (немесе сәтсіз аяқталғанда) сынақты кестеге жазу."""
        m = self.metrics()
        goal = self.wps[-1] if self.wps else (0.0, 0.0)
        rec = dict(n=len(self.runs) + 1, scn=self.scn, src="виртуал" if self.virtual else "нақты", motor=P["motor"],
                   ok=ok, T=m["T"], len=m["len"], min_front=m["min_front"], bumps=m["bumps"], scans=m["scans"],
                   plan_ms=m["plan_ms"], load=m["load"], goal=[round(goal[0], 3), round(goal[1], 3)],
                   est={"odo": [round(self.Xo, 3), round(self.Yo, 3), round(math.degrees(self.th_e), 1)],
                        "ins": [round(self.Xi, 3), round(self.Yi, 3), round(math.degrees(self.th_g), 1)],
                        "hyb": [round(self.X, 3), round(self.Y, 3), round(math.degrees(self.th_g), 1)]})
        if self.virtual and self.truth is not None:
            rec["err"] = m.get("err")
            self.apply_end_truth(rec, self.truth[0], self.truth[1], math.degrees(self.truth[2]))
        self.runs.append(rec)
        self.runs_dirty = True

    @staticmethod
    def apply_end_truth(rec, x, y, th_deg):
        """Соңғы нақты орын (виртуалда — дәл, нақты роботта — рулеткамен өлшенген) бойынша:
        соңғы қате, дрейф % = соңғы қате / жол ұзындығы, бағдар қатесі, мақсатқа жету қатесі (11)."""
        rec["truth"] = [round(x, 3), round(y, 3), round(th_deg, 1)]
        fin = {}
        for k, (ex, ey, eth) in rec["est"].items():
            e = math.hypot(ex - x, ey - y)
            L = max(rec["len"][k], 1e-6)
            fin[k] = dict(final=round(e, 3), drift=round(100 * e / L, 2),
                          head=round(abs((eth - th_deg + 180) % 360 - 180), 1))
        rec["final"] = fin
        rec["goal_err"] = round(math.hypot(x - rec["goal"][0], y - rec["goal"][1]), 3)
        rec["ok"] = bool(rec["ok"]) and rec["goal_err"] < 0.15

    def runs_csv(self):
        cols = ["n", "scn", "src", "motor", "ok", "T_s", "goal_err_m", "min_front_m", "bumps", "scans", "plan_ms", "load_pct"]
        for k in ("odo", "ins", "hyb"):
            cols += [f"len_{k}_m", f"final_{k}_m", f"drift_{k}_pct", f"head_{k}_deg", f"rmse_{k}_m", f"mae_{k}_m"]
        rows = [",".join(cols)]
        for r in self.runs:
            v = [r["n"], r["scn"], r["src"], r["motor"], int(bool(r["ok"])), r["T"], r.get("goal_err", ""),
                 "" if r["min_front"] is None else r["min_front"], r["bumps"], r["scans"], r["plan_ms"], r["load"]]
            for k in ("odo", "ins", "hyb"):
                f = (r.get("final") or {}).get(k, {})
                e = (r.get("err") or {}).get(k, {})
                v += [r["len"][k], f.get("final", ""), f.get("drift", ""), f.get("head", ""), e.get("rmse", ""), e.get("mae", "")]
            rows.append(",".join(str(x) for x in v))
        return "\n".join(rows) + "\n"

    def inject(self, dL, dR, dg, a, dt):
        """Таңдалған сценарий бойынша датчик деректеріне қате қосу."""
        if self.scn == "S2":
            dL *= 1.03
            dR *= 0.98
            dg += math.radians(0.3) * dt + self.rng.normal(0, 0.003) * math.sqrt(dt / 0.05)
            a += 0.03 + self.rng.normal(0, 0.08)
        elif self.scn == "S3" and self.run_t0 is not None and self.state in AUTO:
            tr = self.run_time()
            if 6.0 <= tr < 9.0:
                dL *= 1.3                          # тайғанау: дөңгелек айналады, робот толық жылжымайды
            elif 16.0 <= tr < 19.0:
                dL = 0.0                           # сол энкодер сигналы жоғалды
        return dL, dR, dg, a

    # ---------------- телеметрияны өңдеу ----------------
    def ingest(self, m):
        """m: eL, eR (энкодер, жинақталған тик), g (гиро бұрышы, рад), ax (g), tof (мм; 0 = жаңа өлшем жоқ,
        65535 = 2 м-ден алыс), ta (серво бұрышы), fl (жалаулар), sd (аяқталған скан нөмірі), t (с)."""
        self.n_tel += 1
        if self.rate_t is None:
            self.rate_t = m["t"]
        elif m["t"] - self.rate_t >= 1.0:
            self.rate = self.n_tel / (m["t"] - self.rate_t)
            self.n_tel, self.rate_t = 0, m["t"]
        self.flags = int(m.get("fl", 0))
        if self.prev is None:
            self.prev, self.t = m, m["t"]
            if self.t0 is None:
                self.t0 = m["t"]
            return
        dt = min(0.5, max(1e-3, m["t"] - self.t))
        self.t = m["t"]
        k = 2 * math.pi * P["r"] / P["ticks"]
        eL, eR = m["eL"] - self.prev["eL"], m["eR"] - self.prev["eR"]
        if not self.virtual:                       # нақты роботтың сым ерекшеліктері (cmd_packet-пен бірдей)
            if P["swap"]:
                eL, eR = eR, eL
            if P["inv_l"]:
                eL = -eL
            if P["inv_r"]:
                eR = -eR
        dL = P["sign_l"] * eL * k
        dR = P["sign_r"] * eR * k
        dg = P["sign_g"] * (m["g"] - self.prev["g"])
        self.prev = m
        if abs(dL) > 0.3 or abs(dR) > 0.3 or abs(dg) > 1.5:   # байланыс үзілісі / ESP32 қайта жүктелуі
            dL = dR = dg = 0.0
        self.raw = dict(eL=m["eL"], eR=m["eR"], gz=round(math.degrees(dg / dt), 2), ax=round(m["ax"], 3),
                        tof=int(m.get("tof", 0)), ta=int(m.get("ta", 90)))
        a = P["sign_a"] * m["ax"]
        dL, dR, dg, a = self.inject(dL, dR, dg, a, dt)
        xo0, yo0, xi0, yi0, xh0, yh0 = self.Xo, self.Yo, self.Xi, self.Yi, self.X, self.Y
        self.dl += dL
        self.dr += dR
        ds = (dL + dR) / 2
        dth = (dR - dL) / P["b"]
        if not self.flags & F_MPU:
            dg = dth                               # гироскоп жоқ болса, энкодер бағыты

        # 1) Одометрия: жол да, бағыт та энкодерден (1)-(5)
        thm = self.th_e + dth / 2
        self.Xo += ds * math.cos(thm)
        self.Yo += ds * math.sin(thm)
        self.th_e += dth

        # 3) Гибрид: жол энкодерден, бағыт гироскоптан
        thg = self.th_g + dg / 2
        self.th_g += dg
        self.X += ds * math.cos(thg)
        self.Y += ds * math.sin(thg)

        # 2) INS: үдеуді екі рет интегралдау, бағыт гироскоптан, ZUPT
        l, r = self.cmd
        stopped = l == 0 and r == 0
        zupt = stopped or l == -r                  # тоқтап тұр немесе орнында бұрылып жатыр
        self.stop_t = self.stop_t + dt if stopped else 0.0
        if self.ax_bias is None:
            self.ax_bias = a
        if stopped and self.stop_t > 0.3:
            self.ax_bias += 0.1 * (a - self.ax_bias)
        if zupt:
            self.vi = 0.0
        else:
            self.vi += (a - self.ax_bias) * 9.81 * dt
        self.Xi += self.vi * dt * math.cos(thg)
        self.Yi += self.vi * dt * math.sin(thg)

        if self.run_t0 is not None and self.state in AUTO:       # маршрут ұзындығы (6) әр әдіс бойынша
            self.run_len["odo"] += math.hypot(self.Xo - xo0, self.Yo - yo0)
            self.run_len["ins"] += math.hypot(self.Xi - xi0, self.Yi - yi0)
            self.run_len["hyb"] += math.hypot(self.X - xh0, self.Y - yh0)

        if self.n_tel % 2 == 0:
            self.log.append((round(self.t - self.t0, 2), self.Xo, self.Yo, self.Xi, self.Yi, self.X, self.Y,
                             math.degrees(self.th_g), math.degrees(self.th_e),
                             -1 if self.front is None else round(self.front * 100)))
            if len(self.log) > 20000:
                self.log = self.log[-20000:]

        # VL53L0X өлшемі
        mm = int(m.get("tof", 0))
        if mm:
            self.on_tof(int(m.get("ta", 90)), None if mm >= 2000 else mm / 1000.0)
        if self.scan_req is not None and int(m.get("sd", -1)) == self.scan_req:
            self.scan_req = None                   # бір реттік скан аяқталды

    def on_tof(self, ang, d):
        self.servo = ang
        far = d is None or d >= RMAX
        r = RMAX if far else d
        if ang in self.dist:
            self.dist[ang] = 2.0 if d is None else d
        if ang == 90:
            self.front = 2.0 if d is None else d
            self.front_t = self.t or 0.0
        if d is not None and self.run_t0 is not None and self.state in AUTO:
            self.min_front = d if self.min_front is None else min(self.min_front, d)   # кедергіге дейінгі мин. қашықтық
        th = self.th_g
        rel = math.radians(ang - 90)
        sx = self.X + P["s_off"] * math.cos(th)
        sy = self.Y + P["s_off"] * math.sin(th)
        self.grid.update_cone(sx, sy, th + rel, r, not far, RMAX, FOV)
        self.grid_dirty = True
        if not far:
            self.new_pts.append((round(sx + d * math.cos(th + rel), 3), round(sy + d * math.sin(th + rel), 3)))

    # ---------------- командалар (сайттан) ----------------
    def command(self, a):
        op = a.get("op")
        if op == "wp" and self.state not in AUTO:
            self.wps.append((float(a["x"]), float(a["y"])))
            if self.state in ("done", "fail"):
                self.state = "idle"
        elif op == "wpclr" and self.state not in AUTO:
            self.wps, self.wi = [], 0
            self.state = "idle"
        elif op == "square" and self.state not in AUTO:
            s = float(a.get("s", 1.0))
            self.wps = [(s, 0.0), (s, s), (0.0, s), (0.0, 0.0)]
            self.state = "idle"
        elif op == "go" and self.wps:
            self.wi, self.avoid_n, self.why, self.rot_t, self.bad = 0, 0, "", None, []
            self.run_reset()
            self.run_t0 = self.t
            self.manual = [0, 0]
            self.scan_req = None
            self.reset_prog()
            self.state = "goto"
        elif op == "halt":
            self.state = "idle"
            self.cmd = [0, 0]
        elif op == "reset":
            wps, radar = self.wps, self.radar
            self.reset()
            self.wps, self.radar = wps, radar
        elif op == "manual":
            l, r = int(a.get("l", 0)), int(a.get("r", 0))
            self.manual = [max(-100, min(100, l)), max(-100, min(100, r))]
            if self.state in AUTO and (l or r):
                self.state = "manual"              # қолмен басқару автоматты тоқтатады
            elif self.state in ("idle", "done", "fail") and (l or r):
                self.state = "manual"
        elif op == "rebase":                       # қайта қосылды: жаңа телеметрияны бастапқы деп аламыз
            self.prev = None
            self.cmd = [0, 0]
            if self.state in AUTO:
                self.state = "idle"
        elif op == "radar":
            self.radar = bool(a.get("on", True))
        elif op == "scn":
            if a.get("s") in SCENARIOS and self.state not in AUTO:
                self.scn = a["s"]
        elif op == "truth_end" and self.runs:
            r = self.runs[-1]
            self.apply_end_truth(r, float(a["x"]), float(a["y"]), float(a.get("th", 0.0)))
            self.runs_dirty = True
        elif op == "runs_clear":
            self.runs = []
            self.runs_dirty = True
        elif op == "motor":
            set_profile(a.get("m", "4wd"))
            self.prev = None                       # тик бірлігі өзгерді: жаңа телеметриядан бастаймыз
        elif op == "params":
            for k, v in a.get("p", {}).items():
                if k in P and k != "motor":
                    try:
                        P[k] = type(P[k])(float(v)) if isinstance(P[k], (int, float)) else v
                    except (TypeError, ValueError):
                        pass
        return self.snapshot()

    # ---------------- басқару (20 Гц) ----------------
    def reset_prog(self):
        self.prog = (self.X, self.Y, self.t or 0.0, self.front_now())

    def stuck(self):
        """Тіреліп қалуды анықтау. Қадамдық мотор кедергіге тірелсе де қадам санай береді, сондықтан
        VL53L0X-ке қараймыз: қадам бойынша 6 см-ден көп жүрдік, ал алдыңғы қашықтық өзгермеді -> тұрмыз."""
        if (self.t or 0.0) - self.prog[2] < 2.0:
            return False
        moved = math.hypot(self.X - self.prog[0], self.Y - self.prog[1])
        f0, f1 = self.prog[3], self.front_now()
        self.reset_prog()
        if moved < 0.01:
            return True
        return f0 is not None and f1 is not None and f0 < 1.4 and f1 < 1.4 and moved > 0.06 and abs(f0 - f1) < 0.3 * moved

    def corridor_blocked(self, heading, length=0.30, half=0.11):
        """Картада алдағы дәлізде (робот енімен) бұрын көрілген кедергі бар ма.
        Серводағы VL53L0X тек алға қарайды, ал бүйірдегі кедергіні карта есте сақтайды."""
        g = self.grid
        c, s = math.cos(heading), math.sin(heading)
        f = 0.08
        while f <= 0.08 + length:
            for o in (-half, -half / 2, 0.0, half / 2, half):
                x = self.X + f * c - o * s
                y = self.Y + f * s + o * c
                ix, iy = int((x - g.org) / g.res), int((y - g.org) / g.res)
                if 0 <= ix < g.nx and 0 <= iy < g.ny and g.L[iy, ix] > 1.2:
                    return True
            f += 0.04
        return False

    def rotate(self, e):
        # мақсатқа жақындағанда (≈ 20°) ең аз күшпен бұрылады — сырғанай бұрылғанда асып кетпеу үшін
        w = P["turn_min"] if abs(e) < 0.35 else int(max(P["turn_min"], min(P["turn_max"], abs(e) * 80)))
        return [-w, w] if e > 0 else [w, -w]

    def fail(self, why):
        self.state, self.why, self.cmd = "fail", why, [0, 0]

    def enter_back(self, bump=True, dist=None):
        if bump:
            self.bumps += 1                      # соқтығысу / тіреліп қалу саны
            self.bad.append(self.th_g)           # бұл бағытта бүйірмен тіреліп қалды — енді таңдамаймыз
        self.back_len = P["back"] if dist is None else dist
        self.adv0 = (self.X, self.Y)
        self.back_t = self.t or 0.0
        self.state = "back"

    def rot_guard(self, rotating):
        """Орнында бұрылу тым ұзаққа созылса — гироскоп белгісі кері немесе дөңгелек тайып жатыр."""
        now = self.t or 0.0
        if not rotating:
            self.rot_t = None
            return False
        if self.rot_t is None:
            self.rot_t = now
        if now - self.rot_t > P["rot_limit"]:
            self.fail("Ұзақ бұрылып, қажетті бағытқа жете алмады. Гироскоп белгісін тексеріңіз (Баптау).")
            return True
        return False

    def begin_scan(self):
        self.cmd = [0, 0]
        self.scans += 1
        self.avoid_n += 1
        if self.avoid_n > P["max_avoid"]:
            self.fail("Бір нүкте үшін айналып өту әрекеттері бітті.")
            return
        for k in self.dist:
            self.dist[k] = None
        self.scan_seq = self.scan_seq % 255 + 1
        self.scan_req = self.scan_seq
        self.state = "scan"

    def front_now(self):
        """Тек соңғы 0.6 с ішінде алға қарап өлшенген мән."""
        if self.front is None or (self.t or 0.0) - self.front_t > 0.6:
            return None
        return self.front

    def plan_astar(self):
        """Жадтағы торлы карта бойынша A* (0.1 м ұяшық, робот енімен кеңейтілген кедергілер).
        Жолдың алғашқы ~0.35 м нүктесін қайтарады немесе None."""
        if self.wi >= len(self.wps):
            return None
        t_plan = time.perf_counter()
        try:
            return self._plan()
        finally:
            self.plan_ms.append((time.perf_counter() - t_plan) * 1000)

    def _plan(self):
        g = self.grid
        L = g.L
        ny, nx = L.shape[0] // 2, L.shape[1] // 2
        Lc = L[:ny * 2, :nx * 2].reshape(ny, 2, nx, 2)
        occ0 = (Lc > 1.2).any(axis=(1, 3))
        unk = (np.abs(Lc) < 0.3).all(axis=(1, 3)).astype(float)
        occ = occ0.copy()
        for dy in range(-2, 3):                    # робот радиусы ~0.13 м + қор -> 2 ұяшық кеңейту
            for dx in range(-2, 3):
                if dy * dy + dx * dx <= 5:
                    occ |= np.roll(np.roll(occ0, dy, 0), dx, 1)
        res, org = g.res * 2, g.org
        cell = lambda x, y: (min(ny - 1, max(0, int((y - org) / res))), min(nx - 1, max(0, int((x - org) / res))))
        sy, sx = cell(self.X, self.Y)
        gy, gx = cell(*self.wps[self.wi])
        occ[max(0, sy - 1):sy + 2, max(0, sx - 1):sx + 2] = False   # робот тұрған жер бос
        occ[max(0, gy - 1):gy + 2, max(0, gx - 1):gx + 2] &= occ0[max(0, gy - 1):gy + 2, max(0, gx - 1):gx + 2]
        if occ[gy, gx]:
            return None
        path = astar(occ, unk, (sy, sx), (gy, gx))
        if not path or len(path) < 2:
            return None
        pts = [(org + (j + 0.5) * res, org + (i + 0.5) * res) for i, j in path]
        acc, prev = 0.0, (self.X, self.Y)
        for q in pts[1:]:
            acc += math.hypot(q[0] - prev[0], q[1] - prev[1])
            prev = q
            if acc >= 0.35:
                break
        return prev

    def choose(self):
        th = self.th_g
        tgt = self.plan_astar()
        if tgt is not None:
            d = math.hypot(tgt[0] - self.X, tgt[1] - self.Y)
            if d > 0.05:
                self.turn_target = math.atan2(tgt[1] - self.Y, tgt[0] - self.X)
                self.adv_len = min(0.4, d)
                self.rescan = False
                self.state = "turn"
                return
        goal = math.atan2(self.wps[self.wi][1] - self.Y, self.wps[self.wi][0] - self.X) if self.wi < len(self.wps) else th
        best, best_s, left, right = None, -1e9, 0.0, 0.0
        n = len(SCAN_ANG)
        D = [2.0 if self.dist[a] is None else self.dist[a] for a in SCAN_ANG]
        miss = [self.dist[a] is None for a in SCAN_ANG]
        for i, a in enumerate(SCAN_ANG):
            d = 0.0 if miss[i] else D[i]
            rel = math.radians(a - 90)
            if rel > 0:
                left += d
            elif rel < 0:
                right += d
            dl = D[i - 1] if i > 0 else 2.0
            dr = D[i + 1] if i < n - 1 else 2.0
            if miss[i] or d < P["clear"] or dl < P["clear"] * 0.7 or dr < P["clear"] * 0.7:
                continue
            if any(abs(wrap(th + rel - b)) < 0.45 for b in self.bad):
                continue
            if self.corridor_blocked(th + rel, length=P["adv"]):
                continue
            dev = abs(wrap(goal - (th + rel)))
            s = min(d, 1.5) * 100 - 60 * dev
            if s > best_s:
                best, best_s = rel, s
        self.adv_len = P["adv"]
        if best is None:                           # бос жол жоқ: кеңірек жаққа 90°, сосын қайта скан
            self.turn_target = wrap(th + (math.pi / 2 if left >= right else -math.pi / 2))
            self.rescan = True
        else:
            extra = 0.17 if best > 0 else (-0.17 if best < 0 else 0.0)
            self.turn_target = wrap(th + best + extra)
            self.rescan = False
        self.state = "turn"

    def control(self):
        th = self.th_g
        st = self.state
        cmd = [0, 0]
        self.blocked = False
        if st == "goto":
            if self.wi >= len(self.wps):
                self.state = "done"
            else:
                gx, gy = self.wps[self.wi]
                dx, dy = gx - self.X, gy - self.Y
                dist = math.hypot(dx, dy)
                if dist < P["wp_tol"]:
                    self.wi += 1
                    self.avoid_n = 0
                    self.bad = []
                    self.reset_prog()
                else:
                    e = wrap(math.atan2(dy, dx) - th)
                    f = self.front_now()
                    if abs(e) > 0.6:
                        cmd = self.rotate(e)
                        self.reset_prog()
                        if self.rot_guard(True):
                            cmd = [0, 0]
                    elif f is not None and f < P["stop"] and f < dist + 0.15:
                        self.enter_back(bump=False, dist=0.08)   # тым жақын: бұрылуға орын қалдыру үшін аздап шегін
                    elif (f is not None and f < P["avoid"] and f < dist + 0.15) or \
                            self.corridor_blocked(th, length=min(0.25, dist)):
                        self.begin_scan()
                    else:
                        self.rot_guard(False)
                        v = P["slow"] if dist < 0.2 else P["base"]
                        c = int(P["kp"] * e)
                        cmd = [v - c, v + c]
                        if self.stuck():
                            self.enter_back()
        elif st == "scan":
            if self.scan_req is None:
                self.choose()
        elif st == "turn":
            e = wrap(self.turn_target - th)
            if abs(e) < P["turn_tol"]:
                self.rot_guard(False)
                if self.rescan:
                    self.begin_scan()
                else:
                    self.adv0 = (self.X, self.Y)
                    self.reset_prog()
                    self.state = "adv"
            else:
                cmd = self.rotate(e)
                if self.rot_guard(True):
                    cmd = [0, 0]
        elif st == "adv":
            f = self.front_now()
            if f is not None and f < P["stop"]:
                self.enter_back(bump=False, dist=0.08)
            elif math.hypot(self.X - self.adv0[0], self.Y - self.adv0[1]) >= getattr(self, "adv_len", P["adv"]):
                self.state = "goto"
                self.reset_prog()
            else:
                c = int(P["kp"] * wrap(self.turn_target - th))
                cmd = [P["base"] - c, P["base"] + c]
                if self.stuck():
                    self.enter_back()
        elif st == "back":
            if math.hypot(self.X - self.adv0[0], self.Y - self.adv0[1]) >= getattr(self, "back_len", P["back"]):
                self.begin_scan()
            elif (self.t or 0.0) - self.back_t > P["back_time"]:
                # артқа жүрсе де қадам/энкодер жылжуды көрмеді -> оларға сенуге болмайды
                if math.hypot(self.X - self.adv0[0], self.Y - self.adv0[1]) < 0.02:
                    self.fail("Моторлар айналды, бірақ энкодерлер жылжуды көрмеді. Мотор белгілерін тексеріңіз (Баптау).")
                else:
                    self.begin_scan()
            else:
                cmd = [-P["back_pct"], -P["back_pct"]]
        else:                                      # қолмен немесе күту
            cmd = list(self.manual)
            if cmd[0] > 0 and cmd[1] > 0:
                f = self.front_now()
                if f is not None and f < P["stop"]:
                    cmd, self.blocked = [0, 0], True
            if st == "manual" and not (self.manual[0] or self.manual[1]):
                self.state = "idle"
        self.cmd = [max(-100, min(100, int(cmd[0]))), max(-100, min(100, int(cmd[1])))]

        # серво: 0 = алға қара, 1 = ары-бері радар, 2 = бір рет толық скан
        if self.state == "scan" and self.scan_req is not None:
            self.scan_mode = 2
        elif self.state in AUTO:
            self.scan_mode = 0
        else:
            fwd = self.manual[0] > 0 and self.manual[1] > 0
            self.scan_mode = 1 if (self.radar and not fwd) else 0

    def cmd_packet(self, hw=True):
        """ESP32-ге жіберілетін пакет. hw=True: нақты роботтың сым ерекшеліктерін ескереді
        (мотор кері жалғанса — команданың белгісі, сол мен оң ауысса — орны ауысады)."""
        l, r = self.cmd
        if hw and not self.virtual:
            if P["inv_l"]:
                l = -l
            if P["inv_r"]:
                r = -r
            if P["swap"]:
                l, r = r, l
        return [l, r, self.scan_mode, self.scan_req or 0]

    # ---------------- бір қадам ----------------
    def step(self, tels):
        t_step = time.perf_counter()
        before = self.state
        for m in tels:
            self.ingest(m)
        if self.prev is not None:
            self.control()
        if before in AUTO and self.state in ("done", "fail"):
            self.finish_run(self.state == "done")
        if self.run_t0 is not None and self.state in AUTO:
            self.step_ms.append((time.perf_counter() - t_step) * 1000)
            if len(self.step_ms) > 4000:
                self.step_ms = self.step_ms[-4000:]
        return self.snapshot()

    def snapshot(self):
        out = dict(
            cmd=self.cmd_packet(), st=self.state, stx=STATES.get(self.state, ""),
            x=self.X, y=self.Y, th=self.th_g, xo=self.Xo, yo=self.Yo, the=self.th_e, xi=self.Xi, yi=self.Yi,
            front=self.front_now(), servo=self.servo, why=self.why,
            signs=[P["sign_l"], P["sign_r"], P["sign_g"], P["sign_a"]], motor=P["motor"], wi=self.wi, wps=self.wps, blocked=self.blocked,
            fl=self.flags, dl=self.dl, dr=self.dr, rate=round(self.rate, 1), radar=self.radar,
            dist=[self.dist[a] for a in SCAN_ANG], pts=self.new_pts, t=0.0 if self.t is None else self.t - self.t0,
            nlog=len(self.log), scn=self.scn, virtual=self.virtual, metrics=self.metrics(), errs=self.new_err,
            raw=getattr(self, "raw", None),
            params={k: P[k] for k in ("r", "b", "ticks", "base", "avoid", "clear", "wp_tol", "s_off")},
        )
        self.new_pts = []
        self.new_err = []
        if self.runs_dirty:
            out["runs"] = self.runs
            self.runs_dirty = False
        if self.grid_dirty and ((self.t or 0.0) - self.map_t > 0.8 or self.t is None):
            out["grid"] = dict(b64=self.grid.to_b64(), nx=self.grid.nx, ny=self.grid.ny, org=self.grid.org, res=self.grid.res)
            self.map_t = self.t or 0.0
            self.grid_dirty = False
        return out

    def csv(self):
        rows = ["t_s,x_odo_m,y_odo_m,x_ins_m,y_ins_m,x_hyb_m,y_hyb_m,head_gyro_deg,head_enc_deg,front_cm"]
        for r in self.log:
            rows.append(f"{r[0]:.2f},{r[1]:.3f},{r[2]:.3f},{r[3]:.3f},{r[4]:.3f},{r[5]:.3f},{r[6]:.3f},{r[7]:.1f},{r[8]:.1f},{r[9]}")
        return "\n".join(rows) + "\n"


# =====================================================================
class MockRobot:
    """Виртуал робот: нақты ESP32 көпірінің телеметриясын қайталайды. Мотор түрі P["motor"]:
    "dc" — инерция, өлі аймақ, LM393 (20 саңылау); "step" — 28BYJ-48, үдеу шегі, қадам саны = энкодер.
    Сонымен бірге гиро дрейфі, акселерометр шуы, серво + VL53L0X."""

    ROOM = dict(
        rects=[(-0.65, -1.65, 3.65, -1.6), (-0.65, 1.6, 3.65, 1.65), (-0.65, -1.6, -0.6, 1.6), (3.6, -1.6, 3.65, 1.6),
               (0.45, -0.22, 0.62, 0.2), (2.15, -1.1, 2.45, 0.35), (-0.6, 1.38, 0.2, 1.48)],
        circles=[(1.02, 0.55, 0.12), (2.9, 0.95, 0.2), (1.6, -1.0, 0.15)],
    )

    def __init__(self, seed=7):
        self.rng = np.random.default_rng(seed)
        self.world = World(self.ROOM)
        self.x = self.y = self.th = 0.0
        self.wl = self.wr = 0.0                    # дөңгелектердің сызықтық жылдамдығы, м/с
        self.eL = self.eR = 0.0
        self.g = 0.0
        self.gbias = self.rng.normal(0, 0.002)     # калибрлеуден кейінгі қалдық, рад/с
        self.abias = 0.012
        self.v = 0.0
        self.t = 0.0
        self.servo, self.settle, self.mode = 90, 0.0, 0
        self.scan_i, self.started, self.done = 0, 0, 0
        self.meas_t = 0.0
        self.trail = []

    def _pct2v(self, p):
        if P["motor"] in ("dc", "4wd"):
            if abs(p) < 18:                        # DC моторлардың өлі аймағы
                return 0.0
            return math.copysign(0.05 + 0.21 * (abs(p) - 18) / 82, p)
        return P["vmax"] * max(-100, min(100, p)) / 100.0

    def _servo_to(self, a, extra=0.0):
        self.servo = a
        self.settle = self.t + 0.10 + extra

    def step(self, cmd, dt=0.05):
        l, r, mode, seq = cmd
        if mode == 2 and seq and seq != self.started:
            self.started = seq
            self.mode = 2
            self.scan_i = 0
            self._servo_to(SCAN_ANG[0], 0.25)
        elif mode in (0, 1) and self.mode != 2:
            self.mode = mode
        n, h = 10, dt / 10
        asum, tof, ta = 0.0, 0, 90
        for _ in range(n):
            self.t += h
            tl, tr = self._pct2v(l), self._pct2v(r)
            if P["motor"] in ("dc", "4wd"):        # DC мотор инерциясы
                a = 1 - math.exp(-h / 0.08)
                self.wl += (tl - self.wl) * a
                self.wr += (tr - self.wr) * a
            else:                                  # қадамдық мотор: ESP32-дегі үдеу шегі
                dv = 2500.0 / 4096 * 2 * math.pi * P["r"] * h
                self.wl += max(-dv, min(dv, tl - self.wl))
                self.wr += max(-dv, min(dv, tr - self.wr))
            v = (self.wl + self.wr) / 2
            if P["motor"] == "4wd":                # сырғанай бұрылу: дөңгелектер тайғанайды, нақты бұрылу баяу
                turn = self.wl * self.wr < 0
                w = (self.wr - self.wl) * (0.62 if turn else 0.9) / 0.20 * (0.20 / 0.21)
            else:
                w = (self.wr - self.wl) / P["b"]
            nx = self.x + v * math.cos(self.th) * h
            ny = self.y + v * math.sin(self.th) * h
            nth = self.th + w * h
            c_new = self.world.robot_clearance(nx, ny, nth)
            moved = c_new > 0 or c_new > self.world.robot_clearance(self.x, self.y, self.th)
            v_old = self.v
            k = P["ticks"] / (2 * math.pi * P["r"])
            if moved or P["motor"] == "step":          # қадамдық мотор тіреліп тұрса да қадам санай береді
                self.eL += self.wl * h * k
                self.eR += self.wr * h * k
            if moved:
                slip = 1 + self.rng.normal(0, 0.01)    # дөңгелектің аздап таюы
                self.x += (nx - self.x) * slip
                self.y += (ny - self.y) * slip
                self.th = nth
                self.v = v
                wt = w
            else:                                  # тіреліп тұр
                self.v, wt = 0.0, 0.0
                if P["motor"] in ("dc", "4wd"):
                    self.wl = self.wr = 0.0
            self.g += (wt + self.gbias) * h + self.rng.normal(0, 0.0008)
            asum += (self.v - v_old) / h / 9.81 + self.abias + self.rng.normal(0, 0.03)
            # серво + VL53L0X (бір өлшем ~35 мс)
            if self.mode == 0 and self.servo != 90:
                self._servo_to(90, 0.08)
            if self.t >= self.settle and self.t - self.meas_t >= 0.035:
                self.meas_t = self.t
                th = self.th + math.radians(self.servo - 90)
                sx, sy = self.x + P["s_off"] * math.cos(self.th), self.y + P["s_off"] * math.sin(self.th)
                d = float(self.world.raycast(sx, sy, th + np.linspace(-FOV / 2, FOV / 2, 7), 2.0).min())
                if d < 1.99:
                    d = max(0.03, d + self.rng.normal(0, 0.005 + 0.03 * d))
                    tof = int(d * 1000)
                else:
                    tof = 65535
                ta = self.servo
                if self.mode == 2:
                    if self.scan_i >= len(SCAN_ANG) - 1:
                        self.done, self.mode = self.started, 0
                        self._servo_to(90, 0.1)
                    else:
                        self.scan_i += 1
                        self._servo_to(SCAN_ANG[self.scan_i])
                elif self.mode == 1:
                    i = SCAN_ANG.index(self.servo) if self.servo in SCAN_ANG else 6
                    if not hasattr(self, "sdir"):
                        self.sdir = 1
                    if i + self.sdir >= len(SCAN_ANG) or i + self.sdir < 0:
                        self.sdir = -self.sdir
                    self._servo_to(SCAN_ANG[i + self.sdir])
        if not self.trail or math.hypot(self.trail[-1][0] - self.x, self.trail[-1][1] - self.y) > 0.01:
            self.trail.append((round(self.x, 3), round(self.y, 3)))
        return dict(eL=math.floor(self.eL), eR=math.floor(self.eR), g=self.g, ax=asum / n, tof=tof, ta=ta,
                    fl=F_MPU | F_TOF | F_MAGL | F_MAGR | (F_BUSY if self.mode == 2 else 0), sd=self.done, t=self.t)

    def truth(self):
        return dict(x=self.x, y=self.y, th=self.th)
