"""Aşağı bakan kamerada ArUco tahtasından platform konumu."""
import math
import cv2
import numpy as np
from . import ayar as A

_S = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
_P = cv2.aruco.DetectorParameters_create()
_P.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
_P.minMarkerPerimeterRate = 0.02
_F = A.KAMERA_GEN / 2 / math.tan(A.KAMERA_HFOV / 2)
_K = np.array([[_F, 0, A.KAMERA_GEN / 2], [0, _F, A.KAMERA_YUK / 2], [0, 0, 1]])


def _gecerli(nolar):
    return nolar is not None and any(int(n) in A.ISARETLER for n in nolar.ravel())


def _ara(gri):
    kose, nolar, _ = cv2.aruco.detectMarkers(gri, _S, parameters=_P)
    if not _gecerli(nolar):
        # Gölgede kalan beyaz hücreler: logaritma gölgeyi siyahtan ayırır.
        f = np.log1p(gri.astype(np.float32))
        f = (f / max(f.max(), 1e-3) * 255).astype(np.uint8)
        kose, nolar, _ = cv2.aruco.detectMarkers(f, _S, parameters=_P)
    return kose, (nolar if _gecerli(nolar) else None)


def platform_bul(gri):
    """(ileri, sol, aşağı, işaret sayısı) gövde çerçevesinde metre ya da None."""
    kose, nolar = _ara(gri)
    if nolar is None:
        return None
    obj, im = [], []
    for c, no in zip(kose, nolar.ravel()):
        if int(no) not in A.ISARETLER:
            continue
        x, y, k = A.ISARETLER[int(no)]
        k /= 2
        # köşe sırası: sol-üst, sağ-üst, sağ-alt, sol-alt; üst=+x, sağ=-y
        obj += [(x + k, y + k, 0), (x + k, y - k, 0), (x - k, y - k, 0), (x - k, y + k, 0)]
        im += list(c[0])
    if not obj:
        return None
    obj, im = np.float64(obj), np.float64(im)
    ok, rv, tv = cv2.solvePnP(obj, im, _K, None, flags=cv2.SOLVEPNP_IPPE if len(obj) >= 4 else cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    u, v, z = tv.ravel()               # kamera: x sağ, y aşağı(görüntü), z ileri(yere)
    if not 0.05 < z < 40:
        return None
    return -v, -u, z, len(obj) // 4
