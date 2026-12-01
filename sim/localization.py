"""
Үш локализация әдісі (1-нұсқаның негізгі зерттеу нысаны):
  odo - энкодер одометриясы
  ins - тек IMU: гироскоп + акселерометр, ZUPT және тоқтаған кезде ығысуды қайта бағалау
  hyb - жол энкодерден, бағыт гироскоптан
"""
import math

from .config import ROBOT, DT

ZUPT_DELAY = 0.25


class Localizer:
    def __init__(self, start):
        x, y, th = start
        self.p = {k: [x, y, th] for k in ("odo", "ins", "hyb")}
        self.L = {k: 0.0 for k in self.p}
        self.ins_v = 0.0
        self.ba_est = 0.0      # акселерометр ығысуының бағасы (ZUPT кезінде жаңарады)
        self.enc_v = 0.0       # энкодер бойынша жылдамдық (тірелуді анықтау үшін)
        self.dpt = 2 * math.pi * ROBOT["r"] / ROBOT["N"]   # бір импульске келетін жол

    def update(self, nl, nr, dirL, dirR, gz, af, stop_time, zupt_time=0.0):
        dt = DT
        # 1) Одометрия: (14)-(16)
        dL = nl * self.dpt * dirL
        dR = nr * self.dpt * dirR
        ds = 0.5 * (dL + dR)
        dth = (dR - dL) / ROBOT["b"]
        o = self.p["odo"]
        o[0] += ds * math.cos(o[2] + 0.5 * dth)
        o[1] += ds * math.sin(o[2] + 0.5 * dth)
        o[2] += dth
        self.L["odo"] += abs(ds)
        self.enc_v += 0.05 * (ds / dt - self.enc_v)
        # 2) INS: (17)-(18)
        i = self.p["ins"]
        th_mid = i[2] + 0.5 * gz * dt
        i[2] += gz * dt
        if zupt_time > ZUPT_DELAY:
            # ZUPT: робот алға жүрмейді (тұр немесе орнында айналады) -> сызықтық жылдамдық 0
            self.ins_v = 0.0
            if stop_time > ZUPT_DELAY:
                # толық тоқтаса, нақты үдеу 0 -> өлшенген мән акселерометр ығысуының өзі
                self.ba_est += 0.01 * (af - self.ba_est)
        else:
            self.ins_v += (af - self.ba_est) * dt
        i[0] += self.ins_v * math.cos(th_mid) * dt
        i[1] += self.ins_v * math.sin(th_mid) * dt
        self.L["ins"] += abs(self.ins_v) * dt
        # 3) Біріктірілген: (20)
        h = self.p["hyb"]
        h[0] += ds * math.cos(th_mid)
        h[1] += ds * math.sin(th_mid)
        h[2] = i[2]
        self.L["hyb"] += abs(ds)

    def belief(self):
        """Робот навигация үшін өзінің орны деп санайтын баға (біріктірілген әдіс)."""
        return tuple(self.p["hyb"])
