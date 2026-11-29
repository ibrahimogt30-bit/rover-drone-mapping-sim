"""Algılama: derinlik -> harita, kamera -> platform konumu."""
import math
import os
import statistics
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64MultiArray
from . import ayar as A
from .izgara import Izgara, derinlik_noktalari, donus
from .isaret import platform_bul

YON_HIZI_SINIRI = 0.15   # rad/s; daha hızlı dönerken kare haritaya eklenmez


class Algi(Node):
    def __init__(self):
        super().__init__("algi")
        self.g = Izgara()
        self.pozlar = deque(maxlen=400)
        self.farklar = deque(maxlen=200)
        self.bekleyen = deque(maxlen=8)     # pozu henüz gelmemiş derinlik kareleri
        self.saat = None
        self.rover = None
        self.haritala = False
        self.create_subscription(Clock, "/clock", self.saat_al, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, "/dron/poz", self.poz_al, 50)
        self.create_subscription(Float64MultiArray, "/rover/poz", self.rover_al, 10)
        self.create_subscription(Bool, "/haritala", lambda m: setattr(self, "haritala", m.data), 10)
        self.create_subscription(Image, "/dron/derinlik", self.derinlik_al, qos_profile_sensor_data)
        self.create_subscription(Image, "/dron/kamera", self.kamera_al, qos_profile_sensor_data)
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.y_harita = self.create_publisher(OccupancyGrid, "/harita", kalici)
        self.y_isaret = self.create_publisher(Float64MultiArray, "/inis_isareti", 10)
        self.create_timer(1.0, self.yayinla)

    def saat_al(self, m):
        self.saat = m.clock.sec + m.clock.nanosec * 1e-9

    def poz_al(self, m):
        self.pozlar.append(tuple(m.data))
        if self.saat is not None:
            self.farklar.append(self.saat - m.data[0])
        self.bekleyeni_isle()

    def rover_al(self, m):
        self.rover = m.data

    def poz(self, stamp):
        """Görüntü anındaki dron pozu (telemetri arası doğrusal)."""
        if len(self.farklar) < 10 or len(self.pozlar) < 2:
            return None
        t = stamp.sec + stamp.nanosec * 1e-9 - statistics.median(self.farklar)
        p = self.pozlar
        if t < p[0][0] or t - p[-1][0] > 0.4:
            return None
        if t >= p[-1][0]:
            return p[-1][1:]
        for i in range(len(p) - 1, 0, -1):
            if p[i - 1][0] <= t:
                a, b = p[i - 1], p[i]
                k = (t - a[0]) / max(b[0] - a[0], 1e-6)
                s = [a[n] + k * (b[n] - a[n]) for n in range(1, 6)]
                d = math.atan2(math.sin(b[6] - a[6]), math.cos(b[6] - a[6]))
                return (*s, a[6] + k * d)
        return None

    def yon_hizi(self, t):
        """t anındaki dönüş hızı (rad/s); t iki yanından 0,25 s."""
        q = [z for z in self.pozlar if abs(z[0] - t) < 0.25]
        if len(q) < 2:
            return None
        acilar = np.unwrap([z[6] for z in q])
        return float(np.ptp(acilar)) / max(q[-1][0] - q[0][0], 0.05)

    def derinlik_al(self, m):
        if self.haritala:
            self.bekleyen.append(m)
            self.bekleyeni_isle()

    def bekleyeni_isle(self):
        """Kareyi, o andan sonraki poz gelince işle; bayat poz engelleri haritada kaydırır."""
        while self.bekleyen and len(self.farklar) >= 10:
            s = self.bekleyen[0].header.stamp
            t = s.sec + s.nanosec * 1e-9 - statistics.median(self.farklar)
            if t > self.pozlar[-1][0] - 0.1:
                return
            m = self.bekleyen.popleft()
            w = self.yon_hizi(t)
            if self.haritala and w is not None and w < YON_HIZI_SINIRI:
                self.kareyi_ekle(m)

    def kareyi_ekle(self, m):
        z = self.poz(m.header.stamp)
        if z is None or max(abs(z[3]), abs(z[4])) > 0.12:
            return
        p = derinlik_noktalari(np.frombuffer(m.data, np.float32), z)
        if self.rover is not None:
            p = p[np.hypot(p[:, 0] - self.rover[0], p[:, 1] - self.rover[1]) > 1.4]
        self.g.ekle(p, hizala=True)
        if abs(self.g.kayma) > 0.25:
            self.get_logger().info(f'irtifa kayması {self.g.kayma:+.2f} m düzeltildi', throttle_duration_sec=5)

    def kamera_al(self, m):
        gri = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, 0]
        s = platform_bul(np.ascontiguousarray(gri))
        if s is None:
            if os.environ.get('KARE_KAYIT') and self.saat:
                import cv2
                cv2.imwrite(f'run/kare_{self.saat:.1f}.png', gri)
            return
        z = self.poz(m.header.stamp)
        if z is None:
            return
        v = donus(z[3], z[4], z[5]) @ np.array([s[0], s[1], A.KAMERA_Z - s[2]])
        self.y_isaret.publish(Float64MultiArray(data=[z[0] + v[0], z[1] + v[1], z[2] + v[2], float(s[3])]))

    def rover_altini_doldur(self):
        if self.rover is None:
            return
        x, y = self.rover[0], self.rover[1]
        c = (np.arange(self.g.n) + .5) * self.g.h - self.g.alan
        X, Y = np.meshgrid(c, c)
        d = np.hypot(X - x, Y - y)
        halka = (d > 1.7) & (d < 2.6) & self.g.bilinen
        if halka.sum() > 8:
            bos = (d < 1.7) & ~self.g.bilinen
            if bos.any():
                self.g.enaz[bos] = self.g.encok[bos] = np.median(self.g.enaz[halka])
                self.g.say[bos] = 1
                self.g._onbellek = None

    def yayinla(self):
        if not self.g.bilinen.any():
            return
        self.rover_altini_doldur()
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.g.h
        m.info.width = m.info.height = self.g.n
        m.info.origin.position.x = m.info.origin.position.y = -self.g.alan
        m.info.origin.orientation.w = 1.0
        m.data = self.g.doluluk().ravel().tolist()
        self.y_harita.publish(m)


def main():
    rclpy.init()
    d = Algi()
    try:
        rclpy.spin(d)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
