"""Ortak sabitler. Yerel çerçeve: ENU, merkez dünya başlangıcı (Gazebo ile aynı)."""
ENLEM0, BOYLAM0, YUKSEKLIK0 = 36.2133333, -96.0048611, 230.0   # 36°12'48.0"N 96°00'17.5"W
ALAN = 30.0            # haritalanacak kare: [-ALAN, ALAN] m
HUCRE = 0.5            # ızgara çözünürlüğü (m)
BASLANGIC = (-45.0, -22.0)     # rover arazinin dışında, yolun başında
GIRIS = (-23.0, -22.0)         # yolun arazi içindeki ucu
GIRIS_PAY = 5.0                # sınırdan bu kadar içeri girince dron kalkar (m)


def icerde(x, y):
    """Rover haritalanacak araziye girdi mi?"""
    return max(abs(x), abs(y)) < ALAN - GIRIS_PAY


def yola_uzaklik(x, y):
    """Giriş yoluna (BASLANGIC-GIRIS doğrusu) uzaklık; sayı ya da dizi."""
    import numpy as np
    (ax, ay), (bx, by) = BASLANGIC, GIRIS
    t = np.clip(((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2), 0, 1)
    return np.hypot(x - ax - t * (bx - ax), y - ay - t * (by - ay))


TARAMA_IRTIFA = 14.0   # rover'ın bulunduğu zemine göre (m)
TARAMA_HIZ = 4.0
SERIT_ARALIK = 5.0     # kamera 23 m genişlik görür: komşu şeritler ~%78 örtüşür
TARAMA_VARIS = 0.8     # şerit ucuna bu kadar yaklaşınca dönülür (m)
BATARYA_ESIK = 30.0    # %

DRON_SYSID, ROVER_SYSID = 1, 2
DRON_PORT, ROVER_PORT, YER_PORT = 14561, 14562, 14550

# Platform (rover gövde çerçevesi: x ileri, y sol)
PLATFORM_Z = 0.64      # zeminden platform üstüne (m)
DRON_AYAK = 0.195      # dron merkezinden ayak altına (m)
KAMERA_Z = -0.03       # kameranın dron merkezine göre yüksekliği
KAMERA_GEN, KAMERA_YUK, KAMERA_HFOV = 1280, 960, 1.0472
DERIN_GEN, DERIN_YUK, DERIN_HFOV = 160, 120, 1.3963

# ArUco işaretleri (DICT_4X4_50): id -> (x, y, kenar) platform merkezine göre, metre
ISARETLER = {0: (0.0, 0.0, 0.14),
             1: (0.34, 0.34, 0.36), 2: (0.34, -0.34, 0.36),
             3: (-0.34, 0.34, 0.36), 4: (-0.34, -0.34, 0.36)}
PLATFORM_KENAR = 1.2
