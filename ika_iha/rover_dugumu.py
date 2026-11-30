"""Rover: haritayı alır, rotayı kendi hesaplar ve ArduRover'ı sürer."""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from scipy import ndimage
from std_msgs.msg import Float64MultiArray, String
from . import ayar as A
from .arac import Arac
from .rota import a_yildiz, havuc, rota_engelli, _cikis


class HaritaGorunumu:
    """OccupancyGrid mesajını A*'ın beklediği arayüze çevirir."""

    def __init__(self, m):
        self.n, self.h = m.info.width, m.info.resolution
        self.alan = -m.info.origin.position.x
        self.o = np.array(m.data, np.int16).reshape(self.n, self.n)

    def icinde(self, x, y):
        return abs(x) < self.alan and abs(y) < self.alan

    def hucre(self, x, y):
        return (min(self.n - 1, max(0, int((y + self.alan) / self.h))),
                min(self.n - 1, max(0, int((x + self.alan) / self.h))))

    def merkez(self, j, i):
        return (i + .5) * self.h - self.alan, (j + .5) * self.h - self.alan

    def gecilebilir(self):
        return (self.o >= 0) & (self.o <= 50)

    def maliyet(self):
        return np.clip(self.o, 0, 50) / 40.0

    def ara_hedef(self, bas, hedef):
        """Ulaşılabilir bilinen hücrelerden hedefe en yakını."""
        gec = self.gecilebilir()
        s = _cikis(gec, None, *self.hucre(*bas))
        if s is None:
            return None
        et, _ = ndimage.label(gec)
        J, I = np.nonzero(et == et[s])
        X, Y = (I + .5) * self.h - self.alan, (J + .5) * self.h - self.alan
        k = int(np.argmin(np.hypot(X - hedef[0], Y - hedef[1])))
        return float(X[k]), float(Y[k])


class Rover(Node):
    def __init__(self):
        super().__init__("rover")
        self.a = Arac("rover", A.ROVER_PORT, A.ROVER_SYSID, lambda s: self.get_logger().info(s))
        self.g = None
        self.hedef = None
        self.emir = "dur"            # dur | yol | kesif | hedef
        self.durum = "BEKLIYOR"
        self.rota, self.parca, self.plan_z = None, 0, 0.0
        self.kesif_hedef = None
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/harita", self.harita_al, kalici)
        self.create_subscription(String, "/rover/komut", self.komut_al, 10)
        self.y_rota = self.create_publisher(Path, "/rota", kalici)
        self.y_poz = self.create_publisher(Float64MultiArray, "/rover/poz", 10)
        self.y_durum = self.create_publisher(String, "/rover/durum", 10)
        self.create_timer(0.1, self.poz_yay)
        self.create_timer(0.25, self.adim)

    def harita_al(self, m):
        self.g = HaritaGorunumu(m)

    def komut_al(self, m):
        k = json.loads(m.data)
        if "hedef" in k:
            if k["hedef"] != self.hedef:
                self.hedef, self.rota = k["hedef"], None
        if k.get("emir") and k["emir"] != self.emir:
            self.get_logger().info(f"emir: {k['emir']}")
            self.emir, self.rota, self.kesif_hedef = k["emir"], None, None

    def poz_yay(self):
        a = self.a
        if a.x is not None and a.yon is not None:
            self.y_poz.publish(Float64MultiArray(data=[a.x, a.y, a.z, a.yon, math.hypot(a.vx, a.vy)]))

    def rota_yay(self):
        p = Path()
        p.header.frame_id = "map"
        for x, y in self.rota or []:
            s = PoseStamped()
            s.pose.position.x, s.pose.position.y = float(x), float(y)
            p.poses.append(s)
        self.y_rota.publish(p)

    def dur(self):
        if self.a.mod != "HOLD":
            self.a.mod_iste("HOLD")

    def planla(self):
        a, t = self.a, time.time()
        if self.rota and t - self.plan_z < 2.0:
            return
        if self.rota and not rota_engelli(self.g, self.rota[self.parca:]) and self.emir == "hedef":
            self.plan_z = t
            return
        self.plan_z = t
        bas = (a.x, a.y)
        yeni = a_yildiz(self.g, bas, self.hedef)
        if yeni is None and self.emir == "kesif":
            h = self.g.ara_hedef(bas, self.hedef)
            # yalnız belirgin kazanç varsa ilerle
            if h and math.dist(h, self.hedef) < math.dist(bas, self.hedef) - 2.0:
                yeni = a_yildiz(self.g, bas, h)
        if yeni and len(yeni) == 1:
            yeni = [bas, yeni[0]]
        self.rota, self.parca = yeni, 0
        self.rota_yay()

    def adim(self):
        a = self.a
        self.y_durum.publish(String(data=json.dumps({
            "durum": self.durum, "hazir": a.hazir, "mod": a.mod, "arm": a.arm,
            "hiz": math.hypot(a.vx, a.vy), "hedef": self.hedef})))
        if not a.hazir:
            self.durum = "BAGLANTI_YOK"
            return
        if self.emir == "yol":
            return self.yolda()
        if self.emir == "dur" or self.hedef is None:
            self.dur()
            self.durum = "DURUYOR"
            return
        if self.emir == "hedef" and math.dist((a.x, a.y), self.hedef) < 0.9:
            self.dur()
            self.durum = "VARDI"
            return
        if self.g is None:
            self.dur()
            self.durum = "HARITA_YOK"
            return
        self.planla()
        if not self.rota:
            self.dur()
            self.durum = "ROTA_YOK" if self.emir == "hedef" else "HARITA_BEKLIYOR"
            return
        if math.dist((a.x, a.y), self.rota[-1]) < 0.8:
            if self.emir == "hedef":
                self.durum = "VARDI" if math.dist((a.x, a.y), self.hedef) < 1.2 else "ROTA_YOK"
            else:
                self.durum = "HARITA_BEKLIYOR"
            self.dur()
            return
        if a.mod != "GUIDED":
            a.mod_iste("GUIDED")
        if not a.arm:
            a.arm_iste()
            return
        self.surdur("ILERLIYOR")

    def surdur(self, durum):
        p, self.parca = havuc(self.rota, self.a.x, self.a.y, self.parca, 2.0)
        self.a.git(*p, self.a.z)
        self.durum = durum

    def yolda(self):
        """Haritasız, bilinen giriş yolunu izler."""
        a = self.a
        if math.dist((a.x, a.y), A.GIRIS) < 0.8:
            self.dur()
            self.durum = "GIRISTE"
            return
        if not self.rota:
            self.rota, self.parca = [A.BASLANGIC, A.GIRIS], 0
            self.rota_yay()
        if a.mod != "GUIDED":
            a.mod_iste("GUIDED")
        if not a.arm:
            a.arm_iste()
            return
        self.surdur("YOLDA")


def main():
    rclpy.init()
    d = Rover()
    try:
        rclpy.spin(d)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
