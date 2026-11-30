"""Dünyanın görsel parçaları: doğal dokular ve örgüler (ağaç tacı, gövde, kaya, çim). Hepsi üretilir."""
import math
import cv2
import numpy as np
from . import ayar as A

X0, X1, Y0, Y1 = -55.0, 45.0, -45.0, 45.0      # arazi örgüsünün sınırı (m)
TAC_RENK = ((52, 98, 40), (74, 108, 44), (38, 80, 36), (92, 112, 52))     # RGB


def dere_x(y):
    """Kuru dere yatağının ekseni."""
    return -12 + 5 * np.sin(y / 10.0)


def dere_gucu(x, y):
    """0-1: dere yatağında 1; güneye (giriş yoluna) doğru söner."""
    return np.exp(-((x - dere_x(y)) / 1.6) ** 2 / 2) * np.clip((y + 10) / 8, 0, 1)


def gurultu(r, en, boy, hucre, oktav=4):
    """0-1 arası çok ölçekli pürüz."""
    t, agirlik = np.zeros((boy, en), np.float32), 0.0
    for o in range(oktav):
        h = max(2.0, hucre / 2 ** o)
        k = r.random((int(boy / h) + 3, int(en / h) + 3)).astype(np.float32)
        t += cv2.resize(k, (en, boy), interpolation=cv2.INTER_CUBIC) * 0.55 ** o
        agirlik += 0.55 ** o
    t /= agirlik
    return np.clip((t - t.mean()) / (t.std() * 4) + .5, 0, 1)


def karistir(im, renk, m):
    return im + (np.array(renk, np.float32) - im) * m[..., None]


def zemin_png(yol, en=2560):
    boy = int(en * (Y1 - Y0) / (X1 - X0))
    r, o = np.random.default_rng(3), en / (X1 - X0)
    X, Y = np.meshgrid(X0 + (np.arange(en) + .5) / o, Y1 - (np.arange(boy) + .5) / o)
    genis, orta, ince = gurultu(r, en, boy, 14 * o), gurultu(r, en, boy, 4 * o), gurultu(r, en, boy, .5 * o, 3)
    im = np.full((boy, en, 3), (104, 112, 62), np.float32)
    im = karistir(im, (70, 92, 46), np.clip((genis - .45) * 3, 0, 1) * .9)         # gür ot
    im = karistir(im, (142, 132, 84), np.clip((orta - .6) * 4, 0, 1) * .6)         # kuru ot
    im = karistir(im, (150, 102, 70), np.clip((gurultu(r, en, boy, 6 * o) - .68) * 6, 0, 1) * .5)  # kızıl toprak
    d = dere_gucu(X, Y)
    im = karistir(im, (58, 80, 40), np.clip(np.exp(-((X - dere_x(Y)) / 3.4) ** 2 / 2) * np.clip((Y + 10) / 8, 0, 1) + (orta - .5) * .4, 0, 1) * .7)
    im = karistir(im, (128, 108, 82), np.clip(d * 1.6 - .5 + (ince - .5) * .5, 0, 1) * .9)
    yol_u = np.where(X < A.BASLANGIC[0], np.abs(Y - A.BASLANGIC[1]), A.yola_uzaklik(X, Y)) + (orta - .5) * .9
    im = karistir(im, (158, 124, 92), np.clip((1.9 - yol_u) / .5, 0, 1) * .9)
    sag = np.abs(np.abs(Y - A.GIRIS[1]) - .55)
    im = karistir(im, (126, 94, 68), np.clip((.22 - sag) / .12, 0, 1) * (yol_u < 1.7) * .7)        # teker izi
    im *= (.8 + .4 * ince)[..., None]
    im += r.normal(0, 5, (boy, en, 1)).astype(np.float32)
    cv2.imwrite(yol, np.clip(im, 0, 255).astype(np.uint8)[:, :, ::-1])


def leke_png(yol, renk, tohum, px=256, sert=.55):
    r = np.random.default_rng(tohum)
    g = gurultu(r, px, px, 26, 4)[..., None]
    im = np.array(renk, np.float32) * (1 - sert / 2 + sert * g) + r.normal(0, 6, (px, px, 1))
    cv2.imwrite(yol, np.clip(im, 0, 255).astype(np.uint8)[:, :, ::-1])


def kure(bolme=2):
    t = (1 + 5 ** .5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
         (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
         (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(p) / math.hypot(*p) for p in v]
    for _ in range(bolme):
        orta, yeni = {}, []

        def ara(a, b):
            k = (min(a, b), max(a, b))
            if k not in orta:
                p = v[a] + v[b]
                v.append(p / np.linalg.norm(p))
                orta[k] = len(v) - 1
            return orta[k]
        for a, b, c in f:
            x, y, z = ara(a, b), ara(b, c), ara(c, a)
            yeni += [(a, x, z), (b, y, x), (c, z, y), (x, y, z)]
        f = yeni
    return np.array(v), np.array(f)


def obj_yaz(yol, v, f, uv, malzeme, mtl):
    n = np.zeros_like(v)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    fn = np.cross(b - a, c - a)
    for k in range(3):
        np.add.at(n, f[:, k], fn)
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-9)[:, None]
    with open(yol, "w") as d:
        d.write(f"mtllib {mtl}\n")
        d.writelines(f"v {x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in v)
        d.writelines(f"vt {x:.4f} {y:.4f}\n" for x, y in uv)
        d.writelines(f"vn {x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in n)
        d.write(f"usemtl {malzeme}\n")
        d.writelines(f"f {i}/{i}/{i} {j}/{j}/{j} {k}/{k}/{k}\n" for i, j, k in f + 1)


def mtl_yaz(yol, ad, png):
    with open(yol, "w") as d:
        d.write(f"newmtl {ad}\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd {png}\n")


def kutup_uv(v, tekrar=2.0):
    return np.c_[np.arctan2(v[:, 1], v[:, 0]) / (2 * math.pi) * tekrar * 2, v[:, 2] * tekrar]


def tac(tohum):
    """Birim yarıçaplı, öbekli yaprak kütlesi; merkez z=0."""
    r = np.random.default_rng(tohum)
    k, f0 = kure(2)
    V, F, UV, n = [], [], [], 0
    obek = [(0, 0, 0, .74)]
    for i in range(7):
        a = i * 2 * math.pi / 7 + r.uniform(-.3, .3)
        obek.append((.5 * math.cos(a), .5 * math.sin(a), r.uniform(-.3, .25), r.uniform(.36, .48)))
    for i in range(4):
        a = r.uniform(0, 2 * math.pi)
        obek.append((.28 * math.cos(a), .28 * math.sin(a), r.uniform(.45, .7), r.uniform(.34, .46)))
    for x, y, z, b in obek:
        p = k * (b * (1 + r.uniform(-.13, .10, len(k))))[:, None] * [1, 1, .88] + [x, y, z]
        V.append(p), F.append(f0 + n), UV.append(kutup_uv(k) + r.random(2))
        n += len(k)
    return np.vstack(V), np.vstack(F), np.vstack(UV)


def govde(dilim=9):
    """Birim boy, taban yarıçapı 0,24 m, yukarı incelir."""
    V, F, UV = [], [], []
    halka = ((-.12, .30), (.04, .23), (.45, .17), (1.0, .10))
    for z, b in halka:
        for i in range(dilim + 1):
            a = 2 * math.pi * i / dilim
            V.append((b * math.cos(a), b * math.sin(a), z))
            UV.append((i / dilim, z * 2))
    for h in range(len(halka) - 1):
        for i in range(dilim):
            p, q = h * (dilim + 1) + i, (h + 1) * (dilim + 1) + i
            F += [(p, p + 1, q + 1), (p, q + 1, q)]
    return np.array(V), np.array(F), np.array(UV)


def kaya(tohum):
    """Birim yarıçap, z -0,3..1: silindir çarpışmayı doldurur, dışına taşmaz."""
    r = np.random.default_rng(tohum)
    k, f = kure(3)
    us = 1 / (np.abs(np.hypot(k[:, 0], k[:, 1])) ** 4 + np.abs(k[:, 2]) ** 4) ** .25
    p = k * us[:, None]
    yon = r.normal(size=(6, 3))
    dalga = sum(np.sin(p @ w * 2.2 + r.uniform(0, 6)) for w in yon) / 6
    p = p * (1 - .10 + .16 * np.clip(dalga, -1, .6))[:, None]
    p[:, :2] /= max(1.0, np.hypot(p[:, 0], p[:, 1]).max())
    p[:, 2] = p[:, 2] * .65 + .35
    return p, f, kutup_uv(k, 1.2)


def cim(yukseklik, engel, adet=1800, tohum=5):
    """Arazi içine serpilmiş alçak ot kümeleri (14 cm altı, engel sayılmaz); tek örgü."""
    r = np.random.default_rng(tohum)
    V, F, UV = [], [], []
    while len(V) < adet * 15:
        x, y = r.uniform(-34, 34, 2)
        if A.yola_uzaklik(x, y) < 2.3 or any(math.hypot(x - e[1], y - e[2]) < e[3] for e in engel if e[0] == "kaya"):
            continue
        z = float(yukseklik(x, y))
        for _ in range(5):
            a, e, h = r.uniform(0, 6.28), r.uniform(.02, .035), r.uniform(.07, .14)
            ox, oy = x + r.uniform(-.12, .12), y + r.uniform(-.12, .12)
            n = len(V)
            V += [(ox + e * math.cos(a), oy + e * math.sin(a), z - .02), (ox - e * math.cos(a), oy - e * math.sin(a), z - .02),
                  (ox + r.uniform(-.06, .06), oy + r.uniform(-.06, .06), z + h)]
            UV += [(0, 0), (.3, 0), (.15, r.uniform(.4, 1))]
            F += [(n, n + 1, n + 2), (n, n + 2, n + 1)]
    return np.array(V), np.array(F), np.array(UV)


def ufuk(u=300.0, parca=6.0):
    """Arazi örgüsünün dışındaki düz zemin (ortası delik)."""
    V, F, UV = [], [], []
    for x0, x1, y0, y1 in ((-u, u, Y1, u), (-u, u, -u, Y0), (-u, X0, Y0, Y1), (X1, u, Y0, Y1)):
        n = len(V)
        V += [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]
        UV += [(x / parca, y / parca) for x, y, _ in V[n:]]
        F += [(n, n + 1, n + 2), (n, n + 2, n + 3)]
    return np.array(V), np.array(F), np.array(UV)


def uret(klasor, yukseklik, engel):
    """Dokular ve örgüler -> klasor (models/dogal)."""
    zemin_png(f"{klasor}/zemin.png")
    mtl_yaz(f"{klasor}/zemin.mtl", "zemin", "zemin.png")
    for i, c in enumerate(TAC_RENK):
        leke_png(f"{klasor}/yaprak{i}.png", c, 20 + i, sert=.8)
        mtl_yaz(f"{klasor}/tac{i}.mtl", f"yaprak{i}", f"yaprak{i}.png")
        obj_yaz(f"{klasor}/tac{i}.obj", *tac(30 + i), f"yaprak{i}", f"tac{i}.mtl")
    z = cv2.imread(f"{klasor}/zemin.png")
    leke_png(f"{klasor}/ufuk.png", z.reshape(-1, 3).mean(0)[::-1], 43, 256, .35)
    mtl_yaz(f"{klasor}/ufuk.mtl", "ufuk", "ufuk.png")
    obj_yaz(f"{klasor}/ufuk.obj", *ufuk(), "ufuk", "ufuk.mtl")
    leke_png(f"{klasor}/kabuk.png", (92, 74, 58), 40)
    mtl_yaz(f"{klasor}/govde.mtl", "kabuk", "kabuk.png")
    obj_yaz(f"{klasor}/govde.obj", *govde(), "kabuk", "govde.mtl")
    leke_png(f"{klasor}/kaya.png", (138, 124, 108), 41, sert=.7)
    mtl_yaz(f"{klasor}/kaya.mtl", "kaya", "kaya.png")
    for i in range(3):
        obj_yaz(f"{klasor}/kaya{i}.obj", *kaya(50 + i), "kaya", "kaya.mtl")
    leke_png(f"{klasor}/ot.png", (104, 124, 60), 42, 64)
    mtl_yaz(f"{klasor}/cim.mtl", "ot", "ot.png")
    obj_yaz(f"{klasor}/cim.obj", *cim(yukseklik, engel), "ot", "cim.mtl")
