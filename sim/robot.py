"""
Роботтың нақты қозғалысы (ground truth) және сенсорлар моделі:
энкодерлер (LM393, 20 тесік), IMU (MPU-9250: гироскоп + акселерометр).
"""
import math

from .config import ROBOT, DT


class Robot:
    def __init__(self, start, sc, rng):
        self.rng, self.sc = rng, sc
        self.r_nom, self.b_nom, self.N = ROBOT["r"], ROBOT["b"], ROBOT["N"]
        # нақты r және b номиналдан сәл ерекшеленеді (S2-де әдейі қате)
        self.r_true = self.r_nom * (1 + sc["r_err"] + rng.normal(0, 0.005))
        self.b_true = self.b_nom * (1 + sc["b_err"] + rng.normal(0, 0.01))
        self.x, self.y, self.th = start
        self.wl = self.wr = 0.0            # дөңгелектердің бұрыштық жылдамдығы
        self.angL = self.angR = 0.0        # дөңгелектердің бұрылу бұрышы (сурет үшін)
        self.phL = self.phR = 0.0
        self.cL = self.cR = 0
        self.encL = self.encR = 0
        self.dirL = self.dirR = 1
        self.v = self.w = 0.0
        self.v_prev = 0.0
        self.L = 0.0
        self.stop_time = 0.0
        self.zupt_time = 0.0
        self.bg = rng.normal(0, sc["gyro_bias"])   # калибровкадан кейінгі гироскоп ығысуы
        self.ba = rng.normal(0, sc["acc_bias"])    # акселерометр ығысуы
        self.gz = self.af = 0.0
        self.w_cmd_age = 0.0     # бір бағыттағы бұрылу командасының ұзақтығы, с
        self._wc_prev = 0.0

    def step(self, t, v_c, w_c, world=None):
        sc, rng, dt = self.sc, self.rng, DT
        # --- контроллер: дөңгелектің мақсатты жылдамдықтары (номинал геометриямен) ---
        wlc = (v_c - w_c * self.b_nom / 2) / self.r_nom
        wrc = (v_c + w_c * self.b_nom / 2) / self.r_nom
        if wlc:
            self.dirL = 1 if wlc > 0 else -1
        if wrc:
            self.dirR = 1 if wrc > 0 else -1
        self.stop_time = self.stop_time + dt if (v_c == 0 and w_c == 0) else 0.0   # толық тоқтау
        self.zupt_time = self.zupt_time + dt if v_c == 0 else 0.0                  # алға жүрмейді (орнында айналса да)
        same = abs(w_c) > 0.4 and (w_c > 0) == (self._wc_prev > 0) and abs(self._wc_prev) > 0.4
        self.w_cmd_age = self.w_cmd_age + dt if same else 0.0
        self._wc_prev = w_c

        # --- мотор инерциясы ---
        da = ROBOT["alpha"] * dt
        self.wl += max(-da, min(da, wlc - self.wl))
        self.wr += max(-da, min(da, wrc - self.wr))

        # --- нақты қозғалыс: тайғанау, нақты r және b ---
        kl = kr = 1.0
        sl = sc["slip"]
        if sl and sl["t0"] <= t < sl["t1"]:
            if sl["wheel"] == "L":
                kl = 1 - sl["s"]
            else:
                kr = 1 - sl["s"]
        vl, vr = self.wl * self.r_true * kl, self.wr * self.r_true * kr
        v, w = 0.5 * (vl + vr), (vr - vl) / self.b_true
        nx = self.x + v * math.cos(self.th + 0.5 * w * dt) * dt
        ny = self.y + v * math.sin(self.th + 0.5 * w * dt) * dt
        nth = self.th + w * dt
        if world is not None and world.robot_clearance(nx, ny, nth) < 0:
            # кедергіге тірелді: дөңгелектер айналады, бірақ робот жылжымайды
            if world.robot_clearance(self.x, self.y, nth) >= 0:
                nx, ny, v = self.x, self.y, 0.0
            else:
                nx, ny, nth, v, w = self.x, self.y, self.th, 0.0, 0.0
        self.x, self.y, self.th = nx, ny, nth
        self.L += abs(v) * dt
        a_true = (v - self.v_prev) / dt
        self.v_prev, self.v, self.w = v, v, w

        # --- энкодерлер: дөңгелектің айналуын санайды, тайғанауды сезбейді ---
        ta = 2 * math.pi / self.N
        self.angL += self.wl * dt
        self.angR += self.wr * dt
        self.phL += abs(self.wl) * dt
        self.phR += abs(self.wr) * dt
        nl = int(self.phL // ta) - self.cL
        self.cL += nl
        nr = int(self.phR // ta) - self.cR
        self.cR += nr
        if sc["tick_err"]:
            if nl and rng.random() < sc["tick_err"]:
                nl += 1 if rng.random() < 0.5 else -1
            if nr and rng.random() < sc["tick_err"]:
                nr += 1 if rng.random() < 0.5 else -1
        dr = sc["dropout"]
        if dr and dr["t0"] <= t < dr["t1"]:
            if dr["wheel"] == "L":
                nl = 0
            else:
                nr = 0
        self.encL += nl
        self.encR += nr

        # --- IMU ---
        self.bg += rng.normal(0, sc["gyro_rw"])
        self.gz = w + self.bg + rng.normal(0, sc["gyro_noise"])
        self.af = a_true - w * w * ROBOT["imu_dx"] + self.ba + rng.normal(0, sc["acc_noise"])
        return nl, nr
