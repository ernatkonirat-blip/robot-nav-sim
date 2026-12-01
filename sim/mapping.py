"""
Ықтималдық торлы карта (Occupancy Grid Mapping), log-odds түрінде:
    l_t(m) = l_{t-1}(m) + log( p(m|z) / (1 - p(m|z)) ),   p(m) = 1 - 1 / (1 + e^l)
Бір мезгілде төрт карта құрылады: нақты орын, одометрия, INS және біріктірілген әдіс бойынша.
Осылайша локализация қатесінің картаға әсері көрінеді.
"""
import base64
import math

import numpy as np

from .config import ROBOT

L_OCC, L_FREE, L_MAX = 0.85, -0.40, 5.0


class GridMap:
    def __init__(self, size, res=0.05, org=-0.1):
        self.res, self.org = res, org          # тордың бас нүктесі қабырғалар сыртында
        self.W, self.H = size
        self.nx, self.ny = int(math.ceil((self.W - 2 * org) / res)), int(math.ceil((self.H - 2 * org) / res))
        self.L = np.zeros((self.ny, self.nx), np.float32)
        self.S = None

    def update_rays(self, ox, oy, ang, rng, rmax, occ_mask=None):
        """
        Сәулелер бойынша жаңарту (әлем координаталарында): сәуле өткен ұяшықтар бос,
        тиген ұяшық бос емес. occ_mask=False болған сәуле тек бос кеңістікті тазалайды
        (мысалы, қозғалатын кедергіге тиген сәуле).
        """
        ang = np.atleast_1d(np.asarray(ang, float))
        rng = np.atleast_1d(np.asarray(rng, float))
        ox = np.broadcast_to(np.asarray(ox, float), ang.shape)
        oy = np.broadcast_to(np.asarray(oy, float), ang.shape)
        res = self.res
        if self.S is None or self.S[-1] < rmax - res:
            self.S = np.arange(0.0, rmax, res * 0.5)
        S = self.S
        px = ox[:, None] + np.cos(ang)[:, None] * S
        py = oy[:, None] + np.sin(ang)[:, None] * S
        m = S[None, :] < (rng[:, None] - res * 0.75)
        ix = np.floor((px[m] - self.org) / res).astype(int)
        iy = np.floor((py[m] - self.org) / res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        free = np.unique(iy[ok] * self.nx + ix[ok])
        hit = rng < rmax * 0.99
        if occ_mask is not None:
            hit = hit & np.asarray(occ_mask, bool)
        hx = ox[hit] + np.cos(ang[hit]) * rng[hit]
        hy = oy[hit] + np.sin(ang[hit]) * rng[hit]
        ix = np.floor((hx - self.org) / res).astype(int)
        iy = np.floor((hy - self.org) / res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        occ = np.unique(iy[ok] * self.nx + ix[ok])
        free = np.setdiff1d(free, occ, assume_unique=True)   # сәуле тиген ұяшық бос деп саналмайды
        self.L.flat[free] += L_FREE
        self.L.flat[occ] += L_OCC
        np.clip(self.L, -L_MAX, L_MAX, out=self.L)

    def update_cone(self, ox, oy, a, r, hit, rmax, fov, occupy=True):
        """
        VL53L0X конустық моделі (Elfes): конус ішінде r-ге дейін бос, r қашықтықтағы доға бос емес.
        """
        ang = a + np.linspace(-fov / 2, fov / 2, 7)
        rng = np.full(7, r if hit else rmax)
        # бос кеңістік бүкіл конуспен, ал «бос емес» тек ортаңғы үш сәулемен белгіленеді (доғаның ортасы ықтималырақ)
        occ = np.array([False, False, True, True, True, False, False]) & bool(hit and occupy)
        self.update_rays(ox, oy, ang, rng, rmax, occ_mask=occ)

    def occupied_points(self, x, y, radius, thr=0.4):
        """(x, y) нүктесінен radius ішіндегі бос емес ұяшықтардың центрлері (әлем координаталары)."""
        res = self.res
        i0 = max(0, int((x - radius - self.org) / res)); i1 = min(self.nx, int((x + radius - self.org) / res) + 1)
        j0 = max(0, int((y - radius - self.org) / res)); j1 = min(self.ny, int((y + radius - self.org) / res) + 1)
        if i1 <= i0 or j1 <= j0:
            return np.zeros((0, 2))
        sub = self.L[j0:j1, i0:i1]
        jj, ii = np.nonzero(sub > thr)
        px = self.org + (ii + i0 + 0.5) * res
        py = self.org + (jj + j0 + 0.5) * res
        keep = np.hypot(px - x, py - y) < radius
        return np.stack([px[keep], py[keep]], axis=1)

    def is_unknown(self, x, y):
        ix = np.floor((np.asarray(x) - self.org) / self.res).astype(int)
        iy = np.floor((np.asarray(y) - self.org) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.ones(ix.shape, bool)
        out[ok] = np.abs(self.L[iy[ok], ix[ok]]) < 0.05
        return out

    def prob(self):
        return 1.0 - 1.0 / (1.0 + np.exp(self.L))

    def to_b64(self):
        """Ықтималдық 0..255 байт ретінде (белгісіз ұяшық = 128)."""
        u8 = np.clip(self.prob() * 255.0, 0, 255).astype(np.uint8)
        return base64.b64encode(u8.tobytes()).decode("ascii")


def grid_b64(mask):
    return base64.b64encode((mask.astype(np.uint8) * 255).tobytes()).decode("ascii")


def _dilate(m):
    d = m.copy()
    d[1:, :] |= m[:-1, :]; d[:-1, :] |= m[1:, :]
    d[:, 1:] |= m[:, :-1]; d[:, :-1] |= m[:, 1:]
    return d


def iou(gt, gm, known, tol=False):
    """
    IoU (12): эталон картадағы кедергі ұяшықтары (тек көрінген аймақта) мен алгоритм
    тапқан кедергі ұяшықтарының сәйкестігі. tol=True: ±1 ұяшық (5 см) ауытқуға рұқсат.
    """
    A = gt & _dilate(known)
    B = gm.prob() > 0.65
    if tol:
        A2, B2 = _dilate(A), _dilate(B)
        inter = np.count_nonzero(A2 & B2)
        union = np.count_nonzero(A2 | B2)
    else:
        inter = np.count_nonzero(A & B)
        union = np.count_nonzero(A | B)
    return 100.0 * inter / union if union else 0.0
