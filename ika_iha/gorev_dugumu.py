"""Görev yöneticisi: dronu uçurur, rover'a ne zaman duracağını söyler."""
import json
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from . import ayar as A
from .arac import Arac, M

ROVER_BEKLE = os.environ.get("ROVER_BEKLE", "0") == "1"


def serpantin():
    if os.environ.get("TARAMA_LISTE"):               # deneme: "x,y;x,y"
        return [tuple(map(float, p.split(","))) for p in os.environ["TARAMA_LISTE"].split(";")]
    n, d, yol = A.ALAN - 5, A.SERIT_ARALIK, []
    y, yon = -n, 1
    while y <= n + .1:
        yol += [(-n * yon, y), (n * yon, y)]
        y, yon = y + d, -yon
    return yol



class Gorev(Node):
    def __init__(self):
        super().__init__("gorev")
        self.d = Arac("dron", A.DRON_PORT, A.DRON_SYSID, self.olay)
        self.d.poz_geldi = self.poz_yay
        self.durum, self.t0, self.mesaj = "BEKLE", time.time(), "Hedef seçip görevi başlat"
        self.hedef = None
        self.noktalar, self.sira = serpantin(), 0
        self.rover, self.rover_d = None, {}
        self.isaret, self.isaret_t, self.isaret_n = None, 0.0, 0
        self.kapsama = 0.0
        self.zemin = None
        self.deneme = 0
        self.son_h, self.son_hata = 99.0, 99.0
        self.son_nokta = None
        self.kilitli = True
        self.iptal = False
        self.son_olaylar = []
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/gorev/komut", self.komut_al, 10)
        self.create_subscription(Float64MultiArray, "/rover/poz", lambda m: setattr(self, "rover", list(m.data)), 10)
        self.create_subscription(String, "/rover/durum", lambda m: setattr(self, "rover_d", json.loads(m.data)), 10)
        self.create_subscription(Float64MultiArray, "/inis_isareti", self.isaret_al, 10)
        self.create_subscription(OccupancyGrid, "/harita", self.harita_al, kalici)
        self.y_poz = self.create_publisher(Float64MultiArray, "/dron/poz", 50)
        self.y_durum = self.create_publisher(String, "/gorev/durum", 10)
        self.y_rover = self.create_publisher(String, "/rover/komut", 10)
        self.y_harita = self.create_publisher(Bool, "/haritala", 10)
        self.y_ayir = self.create_publisher(Empty, "/platform/ayir", 5)
        self.y_kilit = self.create_publisher(Empty, "/platform/kilitle", 5)
        self.create_timer(0.1, self.adim)
        self.create_timer(0.5, self.durum_yay)

    # ---- veri ----
    def olay(self, s):
        self.get_logger().info(s)
        self.son_olaylar = (self.son_olaylar + [s])[-5:]

    def poz_yay(self, p):
        self.y_poz.publish(Float64MultiArray(data=[float(v) for v in p]))

    def harita_al(self, m):
        self.kapsama = sum(1 for v in m.data if v >= 0) / len(m.data)

    def isaret_al(self, m):
        x, y, z, n = m.data
        t = time.time()
        if self.isaret and t - self.isaret_t < 1.0:
            a = 0.4
            e = self.isaret
            self.isaret = (e[0] + a * (x - e[0]), e[1] + a * (y - e[1]), e[2] + a * (z - e[2]))
        else:
            self.isaret = (x, y, z)
        self.isaret_t, self.isaret_n = t, int(n)

    def komut_al(self, m):
        try:
            k = json.loads(m.data)
        except ValueError:
            return
        if "hedef" in k:
            x, y = k["hedef"]
            if max(abs(x), abs(y)) > A.ALAN - 2:
                self.mesaj = "Hedef haritalanacak alanın dışında"
                return
            self.hedef = [float(x), float(y)]
            self.mesaj = f"Hedef: {x:.1f}, {y:.1f}"
        if k.get("k") == "baslat" and self.durum in ("BEKLE", "TAMAM", "HATA"):
            if self.hedef is None:
                self.mesaj = "Önce haritadan hedef seç"
            elif not self.kilitli:
                self.mesaj = "Dron platformda kilitli değil, görev başlatılamaz"
            else:
                self.noktalar, self.sira = serpantin(), 0
                self.deneme, self.iptal, self.son_nokta = 0, False, None
                if self.rover and not A.icerde(*self.rover[:2]):
                    self.gec("YOL")
                else:
                    self.gec("HAZIRLIK")
        elif k.get("k") == "git" and self.durum in ("BEKLE", "TAMAM", "HATA"):
            if self.hedef is None or self.kapsama < 0.05:
                self.mesaj = "Önce hedef ve harita gerekli"
            elif not self.kilitli:
                self.mesaj = "Dron platformda kilitli değil, rover sürülemez"
            else:
                self.iptal = False
                self.gec("ROVER_GIDIYOR")
        elif k.get("k") == "inis_dene" and self.durum == "HATA" and not self.kilitli and self.d.arm:
            self.deneme = 0
            self.gec("DONUS")
        elif k.get("k") == "iptal":
            self.iptal = True
            self.olay("Görev iptal edildi")
            if self.durum in ("TARAMA", "KALKIS"):
                self.gec("DONUS")
            elif self.durum in ("YOL", "ROVER_GIDIYOR", "HAZIRLIK", "SARJ"):
                self.gec("BEKLE")

    # ---- yardımcı ----
    def gec(self, s):
        self.olay(f"durum: {self.durum} -> {s}")
        self.durum, self.t0 = s, time.time()

    def hata(self, s):
        self.mesaj = s
        self.olay("HATA: " + s)
        self.gec("HATA")

    @property
    def gecen(self):
        return time.time() - self.t0

    def rover_emir(self, e):
        self.y_rover.publish(String(data=json.dumps({"emir": e, "hedef": self.hedef})))

    def durum_yay(self):
        d = self.d
        self.y_durum.publish(String(data=json.dumps({
            "durum": self.durum, "mesaj": self.mesaj, "hedef": self.hedef, "kapsama": self.kapsama,
            "tarama": [self.sira, len(self.noktalar)], "kilitli": self.kilitli, "tarama_yolu": [[round(v, 1) for v in q] for q in self.noktalar],
            "dron": {"x": d.x, "y": d.y, "z": d.z, "yon": d.yon, "mod": d.mod, "arm": d.arm,
                     "bat": d.batarya, "hazir": d.hazir},
            "yol": [A.BASLANGIC, A.GIRIS], "rover": self.rover, "rover_d": self.rover_d, "olaylar": self.son_olaylar})))

    def rover_durdu(self):
        return self.rover_d.get("durum") == "DURUYOR" and self.rover and self.rover[4] < 0.1

    # ---- durum makinesi ----
    def adim(self):
        self.y_harita.publish(Bool(data=self.durum == "TARAMA" and self.d.z is not None
                                   and self.zemin is not None and self.d.z - self.zemin > 6))
        f = getattr(self, "s_" + self.durum.lower())
        if self.durum not in ("BEKLE", "TAMAM", "HATA", "YOL", "HAZIRLIK", "SARJ", "ROVER_GIDIYOR") and not self.d.bagli:
            self.mesaj = "Dron telemetrisi kesildi, bekleniyor"
            return
        f()

    def s_bekle(self):
        self.rover_emir("dur")

    s_hata = s_bekle

    def s_tamam(self):
        self.rover_emir("dur")

    def s_yol(self):
        """Rover yoldan araziye yürür; sınırı geçince durur, dron kendiliğinden kalkar."""
        if self.rover and A.icerde(*self.rover[:2]):
            self.rover_emir("dur")
            self.olay("Araziye girildi, rover duruyor, dron kalkacak")
            return self.gec("HAZIRLIK")
        self.rover_emir("yol")
        if self.rover:
            kalan = max(0.0, max(abs(v) for v in self.rover[:2]) - (A.ALAN - A.GIRIS_PAY))
            self.mesaj = f"Rover araziye gidiyor, girişe {kalan:.0f} m"
        if self.gecen > 150:
            self.hata("Rover 150 sn içinde araziye giremedi")

    def s_hazirlik(self):
        self.rover_emir("dur")
        self.mesaj = "Araçlar hazırlanıyor"
        if self.d.hazir and self.rover_durdu():
            if self.d.arm and self.d.mod == "GUIDED":
                self.zemin = self.d.z - A.PLATFORM_Z - A.DRON_AYAK
                self.kilitli = False
                for _ in range(3):
                    self.y_ayir.publish(Empty())
                return self.gec("KALKIS")
            if not hasattr(self, "_arm_t") or time.time() - self._arm_t > 1.5:
                self._arm_t = time.time()
                if self.d.mod != "GUIDED":
                    self.d.mod_iste("GUIDED")
                else:
                    self.d.arm_iste()
        if self.gecen > 90:
            self.hata("Dron 90 sn içinde kalkışa hazır olmadı")

    def s_kalkis(self):
        self.rover_emir("dur")
        self.mesaj = "Kalkış, rover bekliyor"
        h = self.d.z - self.zemin
        if self.gecen < 1.0:
            return
        if h < 2 and (not hasattr(self, "_kalk_t") or time.time() - self._kalk_t > 4):
            self._kalk_t = time.time()
            if not self.d.arm:
                if self.gecen > 20:
                    return self.hata("Kalkış başarısız, dron disarm oldu")
                self.d.arm_iste()
            self.d.kalkis(A.TARAMA_IRTIFA)
        if h > A.TARAMA_IRTIFA - 1.5:
            self.d.komut(M.MAV_CMD_DO_CHANGE_SPEED, 1, A.TARAMA_HIZ, -1)
            self.son_nokta = None
            self.gec("TARAMA")
        elif self.gecen > 45:
            self.hata("Kalkış irtifasına çıkılamadı")

    def s_tarama(self):
        self.rover_emir("dur" if ROVER_BEKLE or self.iptal else "kesif")
        if self.d.batarya is not None and self.d.batarya < A.BATARYA_ESIK:
            self.olay(f"Şarj %{self.d.batarya}, dönülüyor")
            if 0 < self.sira < len(self.noktalar):      # dönünce şeride kaldığı yerden girsin
                self.noktalar.insert(self.sira, (self.d.x, self.d.y))
            return self.gec("DONUS")
        if self.sira >= len(self.noktalar):
            return self.gec("DONUS")
        x, y = self.noktalar[self.sira]
        self.mesaj = f"Haritalanıyor: nokta {self.sira + 1}/{len(self.noktalar)}"
        if math.dist((x, y), (self.d.x, self.d.y)) < A.TARAMA_VARIS:
            self.sira += 1
            return
        # Hedef bir kez verilir: her yinelemede otopilot hattı yeniden kurar, şerit eğrilir.
        t = time.time()
        durgun = math.hypot(self.d.vx, self.d.vy) < 0.3
        if self.d.mod != "GUIDED" or self.son_nokta != (x, y) or (durgun and t - self._git_t > 2.5):
            if self.d.mod != "GUIDED":
                if t - getattr(self, "_mod_t", 0) < 1:
                    return
                self._mod_t = t
                self.d.mod_iste("GUIDED")
            self._git_t, self.son_nokta = t, (x, y)
            self.d.git(x, y, self.zemin + A.TARAMA_IRTIFA)

    def s_donus(self):
        """Rover durur, dron üstüne gelir."""
        self.rover_emir("dur")
        self.mesaj = "Rover duruyor, dron dönüyor"
        rx, ry = self.rover[0], self.rover[1]
        ust = self.rover[2] + 10.0
        if not hasattr(self, "_git_t") or time.time() - self._git_t > 1.0:
            self._git_t = time.time()
            uzak = math.dist((rx, ry), (self.d.x, self.d.y)) > 4
            # alçalmayı rover'ın üstünde yap (ağaçlara karşı)
            self.d.git(rx, ry, max(ust, self.zemin + A.TARAMA_IRTIFA) if uzak else ust)
        if math.dist((rx, ry), (self.d.x, self.d.y)) < 1.2 and abs(self.d.z - ust) < 1.0 and self.rover_durdu():
            self.gec("INIS")

    def s_inis(self):
        self.rover_emir("dur")
        if not self.rover_durdu():
            self.mesaj = "Rover hareket etti, iniş bekletiliyor"
            return self.d.hiz(0, 0, 0)
        t = time.time()
        if self.isaret is None or t - self.isaret_t > 1.2:
            if self.isaret and self.son_h < 0.5 and self.son_hata < 0.12 and t - self.isaret_t < 2.5:
                self.olay("İşaret son anda kayboldu, hizalı olduğu için inişe devam")
                self.d.mod_iste("LAND")
                return self.gec("TEMAS")
            self.mesaj = "Platform işareti aranıyor"
            ust = self.rover[2] + 10
            if self.gecen > 25:
                self.deneme += 1
                if self.deneme >= 4:
                    self.d.hiz(0, 0, 0)
                    return self.hata("İşaret bulunamadı, dron havada bekliyor")
                return self.gec("DONUS")
            if t - self.isaret_t < 3 or self.d.z < ust:
                return self.d.hiz(0, 0, 0.5 if self.d.z < ust else 0)
            return self.d.hiz(0, 0, 0)
        ix, iy, iz = self.isaret
        ex, ey = ix - self.d.x, iy - self.d.y
        hata = math.hypot(ex, ey)
        h = self.d.z - iz - A.DRON_AYAK
        self.son_h, self.son_hata = h, hata
        self.mesaj = f"İniş: yükseklik {h:.1f} m, sapma {hata:.2f} m"
        v = min(0.8 * hata, 1.2)
        vx, vy = (v * ex / hata, v * ey / hata) if hata > 1e-3 else (0, 0)
        vz = 0.0
        if hata < 0.10 + 0.10 * max(h, 0):
            vz = -min(1.2, max(0.22, 0.3 * h))
        if h < 0.18 and hata < 0.15:
            self.son_sapma = hata
            self.d.mod_iste("LAND")
            return self.gec("TEMAS")
        self.d.hiz(vx, vy, vz)

    def s_temas(self):
        self.rover_emir("dur")
        self.mesaj = "Platforma temas"
        if self.d.mod != "LAND" and self.d.arm:
            self.d.mod_iste("LAND")
        if not self.d.arm:
            sapma = math.dist((self.d.x, self.d.y), self.isaret[:2])
            if sapma > 0.45:
                return self.hata(f"Dron platformun dışında olabilir (sapma {sapma:.2f} m)")
            self.olay(f"İniş tamam, sapma {sapma:.2f} m")
            for _ in range(2):
                self.y_kilit.publish(Empty())
            self.kilitli = True
            if self.iptal:
                return self.gec("BEKLE")
            self.gec("SARJ" if self.sira < len(self.noktalar) else "ROVER_GIDIYOR")
        elif self.gecen > 40:
            self.hata("İniş 40 sn içinde tamamlanmadı")

    def s_sarj(self):
        self.rover_emir("dur")
        self.mesaj = "Dron platformda şarj oluyor (simüle)"
        if self.gecen > 10:
            self.d.batarya_sifirla()
            if (self.d.batarya or 0) > 90:
                self.gec("HAZIRLIK")
            elif self.gecen > 30:
                self.hata("Şarj tamamlanamadı")

    def s_rover_gidiyor(self):
        self.rover_emir("hedef")
        r = self.rover_d.get("durum")
        self.mesaj = f"Rover hedefe gidiyor ({r})"
        if self.gecen > 2 and r == "VARDI":
            self.mesaj = "Rover hedefe vardı"
            self.gec("TAMAM")
        elif r == "ROTA_YOK" and self.gecen > 15:
            self.hata("Hedefe güvenli rota yok")
        elif self.gecen > 300:
            self.hata("Rover 5 dakikada hedefe varamadı")


def main():
    rclpy.init()
    d = Gorev()
    try:
        rclpy.spin(d)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
