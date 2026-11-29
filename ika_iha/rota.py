"""Izgara üzerinde A* ve rota takip yardımcıları."""
import heapq
import math
import numpy as np


def _cikis(gec, bil_engel, j, i, r=4):
    """Başlangıç şişme payındaysa en yakın geçilebilir hücre."""
    if gec[j, i]:
        return j, i
    n, en = gec.shape[0], None
    for dj in range(-r, r + 1):
        for di in range(-r, r + 1):
            a, b = j + dj, i + di
            if 0 <= a < n and 0 <= b < n and gec[a, b]:
                d = dj * dj + di * di
                if en is None or d < en[0]:
                    en = (d, a, b)
    return None if en is None else en[1:]


def a_yildiz(g, bas, hedef):
    """(x, y) listesi ya da rota yoksa None."""
    if not (g.icinde(*bas) and g.icinde(*hedef)):
        return None
    gec, mal = g.gecilebilir(), g.maliyet()
    s, h = _cikis(gec, None, *g.hucre(*bas)), g.hucre(*hedef)
    if s is None or not gec[h]:
        return None
    n = g.n
    maliyet, onceki, kapali = {s: 0.0}, {}, set()
    kuyruk = [(math.dist(s, h), s)]
    while kuyruk:
        _, c = heapq.heappop(kuyruk)
        if c in kapali:
            continue
        kapali.add(c)
        if c == h:
            break
        for dj in (-1, 0, 1):
            for di in (-1, 0, 1):
                a, b = c[0] + dj, c[1] + di
                if (dj == 0 and di == 0) or not (0 <= a < n and 0 <= b < n) or not gec[a, b]:
                    continue
                if dj and di and not (gec[a, c[1]] and gec[c[0], b]):
                    continue
                y = maliyet[c] + math.hypot(dj, di) * (1 + 2.0 * mal[a, b])
                if y < maliyet.get((a, b), 1e18):
                    maliyet[(a, b)] = y
                    onceki[(a, b)] = c
                    heapq.heappush(kuyruk, (y + math.dist((a, b), h), (a, b)))
    if h not in kapali:
        return None
    yol = [h]
    while yol[-1] != s:
        yol.append(onceki[yol[-1]])
    return [g.merkez(*c) for c in _sadelestir(gec, mal, yol[::-1])]


def _cizgi(a, b):
    n = max(1, int(math.dist(a, b) * 3))
    return [(int(round(a[0] + (b[0] - a[0]) * t / n)), int(round(a[1] + (b[1] - a[1]) * t / n))) for t in range(n + 1)]


def _sadelestir(gec, mal, yol):
    cikti, i = [yol[0]], 0
    while i < len(yol) - 1:
        j = i + 1
        for k in range(min(len(yol) - 1, i + 16), i + 1, -1):
            c = _cizgi(yol[i], yol[k])
            ort = np.mean([mal[p] for p in yol[i:k + 1]])
            if all(gec[p] for p in c) and np.mean([mal[p] for p in c]) <= ort * 1.15 + .03:
                j = k
                break
        cikti.append(yol[j])
        i = j
    return cikti


def rota_engelli(g, rota):
    gec = g.gecilebilir()
    h = [g.hucre(*p) for p in rota]
    return any(not gec[p] for a, b in zip(h, h[1:]) for p in _cizgi(a, b))


def havuc(rota, x, y, i0, ileri):
    """Rota üzerinde en yakın noktadan `ileri` metre sonrası. (nokta, parça dizini)"""
    en = None
    for i in range(i0, len(rota) - 1):
        (ax, ay), (bx, by) = rota[i], rota[i + 1]
        L2 = (bx - ax) ** 2 + (by - ay) ** 2 or 1e-9
        t = min(1, max(0, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / L2))
        d = math.hypot(ax + t * (bx - ax) - x, ay + t * (by - ay) - y)
        if en is None or d < en[0] - 1e-6:
            en = (d, i, t)
        if i > i0 + 3:
            break
    if en is None:
        return rota[-1], i0
    _, i, t = en
    kalan = ileri
    ilk = i
    while True:
        (ax, ay), (bx, by) = rota[i], rota[i + 1]
        L = math.hypot(bx - ax, by - ay)
        if t * L + kalan <= L or i == len(rota) - 2:
            t2 = min(1, t + kalan / max(L, 1e-9))
            return (ax + t2 * (bx - ax), ay + t2 * (by - ay)), ilk
        kalan -= L - t * L
        i, t = i + 1, 0.0
