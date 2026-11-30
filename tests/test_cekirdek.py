import math
import cv2
import numpy as np
import pytest
from ika_iha import ayar as A, geo
from ika_iha.izgara import Izgara, derinlik_noktalari
from ika_iha.rota import a_yildiz, havuc, rota_engelli
from ika_iha.isaret import platform_bul
from ika_iha.dunya_uret import platform_png


def duz_izgara():
    g = Izgara()
    xs = np.arange(-30, 30, .25) + .1
    X, Y = np.meshgrid(xs, xs)
    g.ekle(np.c_[X.ravel(), Y.ravel(), np.zeros(X.size)])
    return g


def test_geo_gidis_donus():
    assert geo.enu(*geo.lla(12.3, -20.1)) == pytest.approx((12.3, -20.1), abs=1e-6)


def test_bilinmeyen_bos_izgara():
    g = Izgara()
    assert g.kapsama() == 0 and not g.gecilebilir().any()


def test_engel_ve_sisirme():
    g = duz_izgara()
    assert g.kapsama() > .99
    g.ekle(np.array([[5.1, 5.1, 1.0]] * 3))
    gec = g.gecilebilir()
    assert not gec[g.hucre(5.1, 5.1)]
    assert not gec[g.hucre(5.1 + .8, 5.1)]      # araç yarıçapı kadar şişirilir
    assert gec[g.hucre(5.1 + 3, 5.1)]


def test_dik_egim_gecilmez():
    g = Izgara()
    xs = np.arange(-30, 30, .25) + .1
    X, Y = np.meshgrid(xs, xs)
    g.ekle(np.c_[X.ravel(), Y.ravel(), np.where(X > 0, X * 1.0, 0).ravel()])
    assert not g.gecilebilir()[g.hucre(10, 0)]
    assert g.gecilebilir()[g.hucre(-10, 0)]


def test_rota_engeli_dolanir():
    g = duz_izgara()
    ys = np.arange(-10, 10, .25)
    g.ekle(np.c_[np.zeros_like(ys) + .1, ys, np.ones_like(ys)].repeat(3, 0))
    r = a_yildiz(g, (-10, 0), (10, 0))
    assert r and np.hypot(r[-1][0] - 10, r[-1][1]) < .6
    assert max(abs(y) for _, y in r) > 10
    assert not rota_engelli(g, r)


def test_hedef_engelde_veya_bilinmeyende_yok():
    g = duz_izgara()
    g.ekle(np.array([[5.1, 5.1, 1.0]] * 3))
    assert a_yildiz(g, (-10, 0), (5.1, 5.1)) is None
    assert a_yildiz(Izgara(), (-10, 0), (5, 5)) is None
    assert a_yildiz(g, (-10, 0), (99, 0)) is None


def test_rover_sismis_engel_icindeyse_cikabilir():
    g = duz_izgara()
    g.ekle(np.array([[0.1, .1, 1.0]] * 3))
    assert a_yildiz(g, (0.9, .1), (10, 0))


def test_havuc_rota_uzerinde_ilerler():
    r = [(0, 0), (10, 0), (10, 10)]
    p, i = havuc(r, 2, .3, 0, 4)
    assert p == pytest.approx((6, 0), abs=.2)
    p, _ = havuc(r, 9, 0, i, 4)
    assert p == pytest.approx((10, 3), abs=.3)


def test_derinlik_noktalari_duz_zemin():
    d = np.full((A.DERIN_YUK, A.DERIN_GEN), 10.0, np.float32)
    p = derinlik_noktalari(d, (3, 4, 10 - A.KAMERA_Z, 0, 0, 0.5))
    assert abs(p[:, 2]).max() < .01
    assert p[:, :2].mean(0) == pytest.approx((3, 4), abs=.2)


def test_derinlik_egik_dron():
    # dron burnu 10° yukarıda: yere dik derinlik sabit değil, düzleme kestirilir
    from ika_iha.izgara import donus, kamera_isinlari
    R = donus(0.05, math.radians(10), 1.0)
    I = kamera_isinlari() @ R.T
    h = 10 + (R @ [0, 0, A.KAMERA_Z])[2]
    d = (h / -I[:, 2]).reshape(A.DERIN_YUK, A.DERIN_GEN)
    p = derinlik_noktalari(d, (0, 0, 10, 0.05, math.radians(10), 1.0))
    assert abs(p[:, 2]).max() < .02


@pytest.mark.parametrize("h,ox,oy,aci", [(8, 1, -.5, 30), (3, .2, .3, 100), (.6, .03, -.02, 0), (.25, 0.01, 0, 10)])
def test_platform_bulma(tmp_path, h, ox, oy, aci):
    """Platform, dron gövdesinde (ox ileri, oy sol), h m aşağıda; gövdeye göre aci kadar dönük."""
    im = platform_png(str(tmp_path / "p.png"))
    f = A.KAMERA_GEN / 2 / math.tan(A.KAMERA_HFOV / 2)
    c, s = math.cos(math.radians(aci)), math.sin(math.radians(aci))
    k = A.PLATFORM_KENAR / 2
    kaynak, hedef = [], []
    for px, py, u, v in ((k, k, 0, 0), (k, -k, 1000, 0), (-k, -k, 1000, 1000), (-k, k, 0, 1000)):
        gx, gy = ox + c * px - s * py, oy + s * px + c * py
        kaynak.append((u, v))
        hedef.append((A.KAMERA_GEN / 2 - gy / h * f, A.KAMERA_YUK / 2 - gx / h * f))
    H = cv2.getPerspectiveTransform(np.float32(kaynak), np.float32(hedef))
    g = cv2.warpPerspective(im, H, (A.KAMERA_GEN, A.KAMERA_YUK), borderValue=110, flags=cv2.INTER_AREA)
    s_ = platform_bul(g)
    assert s_ is not None
    assert s_[0] == pytest.approx(ox, abs=.06) and s_[1] == pytest.approx(oy, abs=.06)
    assert s_[2] == pytest.approx(h, rel=.06)


def test_platform_yok():
    assert platform_bul(np.full((A.KAMERA_YUK, A.KAMERA_GEN), 128, np.uint8)) is None


@pytest.mark.parametrize("ad", ["golge1", "golge2"])
def test_golgeli_isaret(ad):
    """Dronun kendi gölgesi orta işarete düşmüş gerçek Gazebo kareleri."""
    import os
    g = cv2.imread(os.path.join(os.path.dirname(__file__), "veri", ad + ".png"), 0)
    s = platform_bul(g)
    assert s is not None and abs(s[0]) < .06 and abs(s[1]) < .06


def test_ikinci_ucusta_irtifa_kaymasi_sahte_engel_yapmaz():
    g = duz_izgara()
    xs = np.arange(-8, 8, .12)
    X, Y = np.meshgrid(xs, xs)
    g.ekle(np.c_[X.ravel(), Y.ravel(), np.full(X.size, 0.7)], hizala=True)
    assert not g.engel().any()


def test_hizalama_yeni_engeli_silmez():
    g = duz_izgara()
    xs = np.arange(-8, 8, .12)
    X, Y = np.meshgrid(xs, xs)
    Z = np.where(np.hypot(X - 3, Y - 3) < 1, 1.2, 0.0) + 0.5
    g.ekle(np.c_[X.ravel(), Y.ravel(), Z.ravel()], hizala=True)
    assert g.engel()[g.hucre(3, 3)] and not g.engel()[g.hucre(-5, -5)]


def test_rover_yolda_baslar_giriste_icerde():
    assert not A.icerde(*A.BASLANGIC) and A.icerde(*A.GIRIS)
    assert not A.icerde(-28, 0) and A.icerde(-24.5, 0)


def test_giris_yolu_acik_ve_duz():
    from ika_iha.dunya_uret import engeller, yukseklik
    xs = np.linspace(A.BASLANGIC[0], A.GIRIS[0], 80)
    assert np.ptp(yukseklik(xs, np.full_like(xs, A.GIRIS[1]))) < 0.05
    assert min(A.yola_uzaklik(e[1], e[2]) - e[3] for e in engeller()) > 3


def test_tarama_seritleri_sik_ve_alani_kaplar():
    from ika_iha.gorev_dugumu import serpantin
    n = serpantin()
    ys = sorted({y for _, y in n})
    assert len(ys) == 11 and max(np.diff(ys)) <= 5.01 and ys[0] == -25 and ys[-1] == 25
    assert all(a[0] != b[0] or a[1] != b[1] for a, b in zip(n, n[1:]))
    assert all(y1 == y2 for (_, y1), (_, y2) in zip(n[::2], n[1::2]))      # şeritler düz
