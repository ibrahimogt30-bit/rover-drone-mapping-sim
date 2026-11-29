"""Derinlik görüntüsünden yükseklik ve engel ızgarası."""
import math
import numpy as np
from scipy import ndimage
from . import ayar as A

ENGEL_YUK = 0.35        # komşu zemine göre engel sayılan yükselti (m)
EGIM_SINIR = math.tan(math.radians(25))
KENAR = 1.5             # harita kenarında yasak şerit (m)
SISIRME = 1.15          # rover yarı köşegeni + pay (m)


def donus(roll, pitch, yon):
    """Gövde (x ileri, y sol, z yukarı) -> ENU. roll/pitch: MAVLink (FRD) açıları."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(-pitch), math.sin(-pitch)     # burun yukarı + -> FLU'da -pitch
    cy, sy = math.cos(yon), math.sin(yon)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


_isin = None


def kamera_isinlari():
    """Derinlik pikselleri için gövde çerçevesinde birim-derinlik ışınları (aşağı bakan)."""
    global _isin
    if _isin is None:
        f = A.DERIN_GEN / 2 / math.tan(A.DERIN_HFOV / 2)
        u, v = np.meshgrid(np.arange(A.DERIN_GEN) + .5, np.arange(A.DERIN_YUK) + .5)
        ileri = (A.DERIN_YUK / 2 - v) / f
        sol = (A.DERIN_GEN / 2 - u) / f
        _isin = np.c_[ileri.ravel(), sol.ravel(), -np.ones(u.size)]
    return _isin


def derinlik_noktalari(d, poz):
    """poz: (x, y, z, roll, pitch, yon) ENU. Dönen: Nx3 ENU nokta."""
    x, y, z, r, p, yon = poz
    d = np.asarray(d, np.float32).ravel()
    ok = np.isfinite(d) & (d > 1.0) & (d < 40)
    g = kamera_isinlari()[ok] * d[ok, None] + [0, 0, A.KAMERA_Z]
    return g @ donus(r, p, yon).T + [x, y, z]


class Izgara:
    def __init__(self, alan=A.ALAN, hucre=A.HUCRE):
        self.alan, self.h = alan, hucre
        self.n = int(round(2 * alan / hucre))
        self.enaz = np.full((self.n, self.n), np.inf)
        self.encok = np.full((self.n, self.n), -np.inf)
        self.say = np.zeros((self.n, self.n), np.int32)
        self._onbellek = None
        self.kayma = 0.0

    # dizin: [satır=y, sütun=x]
    def hucre(self, x, y):
        return int((y + self.alan) / self.h), int((x + self.alan) / self.h)

    def icinde(self, x, y):
        return abs(x) < self.alan and abs(y) < self.alan

    def merkez(self, j, i):
        return (i + .5) * self.h - self.alan, (j + .5) * self.h - self.alan

    def ekle(self, p, hizala=False):
        """hizala: otopilot irtifasındaki yavaş kaymayı, bilinen düz hücrelere göre gider."""
        p = np.asarray(p, float)
        m = (np.abs(p[:, 0]) < self.alan) & (np.abs(p[:, 1]) < self.alan)
        p = p[m]
        j = ((p[:, 1] + self.alan) / self.h).astype(int)
        i = ((p[:, 0] + self.alan) / self.h).astype(int)
        z = p[:, 2]
        if hizala and len(z):
            duz = (self.say[j, i] >= 3) & (self.encok[j, i] - self.enaz[j, i] < 0.3)
            if duz.sum() > 300:
                fark = np.median(z[duz] - (self.enaz[j, i][duz] + self.encok[j, i][duz]) / 2)
                self.kayma = float(fark)
                z = z - fark
        np.minimum.at(self.enaz, (j, i), z)
        np.maximum.at(self.encok, (j, i), z)
        np.add.at(self.say, (j, i), 1)
        self._onbellek = None

    def maskele(self, x, y, r, z):
        """Rover'ın üstünde durduğu alanı düz zemin say (kendini engel görmesin)."""
        c = (np.arange(self.n) + .5) * self.h - self.alan
        X, Y = np.meshgrid(c, c)
        m = np.hypot(X - x, Y - y) < r
        self.enaz[m] = self.encok[m] = z
        self.say[m] = np.maximum(self.say[m], 5)
        self._onbellek = None

    @property
    def bilinen(self):
        return self.say >= 1

    def kapsama(self):
        return float(self.bilinen.mean())

    def _hesapla(self):
        if self._onbellek is not None:
            return self._onbellek
        b = self.bilinen
        if not b.any():
            s = (np.zeros_like(b), np.zeros_like(b, float), np.zeros_like(b))
            self._onbellek = s
            return s
        yer = np.where(b, self.enaz, np.inf)
        tepe = np.where(b, self.encok, -np.inf)
        # Zemin: 2.5 m komşuluktaki en küçüklerin yumuşatılmışı. Engel üstü geniş olsa da bulunur.
        acik = ndimage.grey_opening(np.where(b, yer, np.nanmax(np.where(b, yer, np.nan))), size=(9, 9))
        eg_y, eg_x = np.gradient(ndimage.gaussian_filter(acik, 1.2), self.h)
        egim = np.hypot(eg_x, eg_y)
        esik = ENGEL_YUK + 1.5 * self.h * np.minimum(egim, 1.0)
        engel = b & ((tepe - acik) > esik)
        # Ham zemin eğimi (tümsek açılmayla silinebilir)
        ham = ndimage.median_filter(np.where(b, yer, acik), 3)
        hy, hx = np.gradient(ham, self.h)
        engel |= b & ((np.hypot(hx, hy) > EGIM_SINIR) & (np.hypot(*np.gradient(ndimage.gaussian_filter(ham, 1), self.h)) > EGIM_SINIR))
        uzak = ndimage.distance_transform_edt(~engel) * self.h if engel.any() else np.full(b.shape, 99.0)
        gec = b & (uzak > SISIRME)
        k = max(1, int(round(KENAR / self.h)))
        gec[:k] = gec[-k:] = gec[:, :k] = gec[:, -k:] = False
        self._onbellek = (engel, egim + 1.5 * np.exp(-np.maximum(uzak - SISIRME, 0) / 1.0), gec)
        return self._onbellek

    def engel(self):
        return self._hesapla()[0]

    def maliyet(self):
        return self._hesapla()[1]

    def gecilebilir(self):
        return self._hesapla()[2]

    def doluluk(self):
        """OccupancyGrid verisi: -1 bilinmeyen, 100 engel, 60 şişme payı, 0-40 eğim."""
        b, e, g, m = self.bilinen, self.engel(), self.gecilebilir(), self.maliyet()
        o = np.where(g, np.clip(m * 40, 0, 40), 60)
        o = np.where(e, 100, o)
        return np.where(b, o, -1).astype(np.int8)
