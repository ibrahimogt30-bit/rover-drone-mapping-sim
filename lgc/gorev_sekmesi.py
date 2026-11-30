"""LGC Görev sekmesi: İKA + İHA ortak görevinin canlı haritası ve komutları (ROS 2 üzerinden)."""
import json
import math
import time
import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QGridLayout, QGroupBox, QHBoxLayout, QLabel, QMessageBox,
                             QProgressBar, QPushButton, QVBoxLayout, QWidget)
try:
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from nav_msgs.msg import OccupancyGrid, Path
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    ROS_VAR = True
except ImportError:
    ROS_VAR = False
from kamera import KAYNAKLAR, KameraKutusu

DURUMLAR = {"BEKLE": "Beklemede", "YOL": "Araziye gidiş", "HAZIRLIK": "Hazırlık", "KALKIS": "Kalkış", "TARAMA": "Haritalama",
            "DONUS": "Rover'a dönüş", "INIS": "Platforma iniş", "TEMAS": "Temas ve kilit", "SARJ": "Şarj",
            "ROVER_GIDIYOR": "Rover hedefe gidiyor", "TAMAM": "Tamamlandı", "HATA": "Hata"}
BOSTA = ("BEKLE", "TAMAM", "HATA")


class RosKopru(QThread):
    durum = pyqtSignal(dict)
    harita = pyqtSignal(object, float)
    rota = pyqtSignal(list)
    kamera = pyqtSignal(QImage)
    kamera_secildi = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.calisiyor = True
        self.yayin = None
        self.kamera_istenen = "renkli"

    def kamera_sec(self, k):
        self.kamera_istenen = k
        self.kamera_secildi.emit(k)

    def run(self):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # kapanışı Qt yönetsin
        n = rclpy.create_node("lgc")
        kalici = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(String, "/gorev/durum", self._durum, 10)
        n.create_subscription(OccupancyGrid, "/harita", self._harita, kalici)
        n.create_subscription(Path, "/rota", lambda m: self.rota.emit(
            [(p.pose.position.x, p.pose.position.y) for p in m.poses]), kalici)
        self.yayin = n.create_publisher(String, "/gorev/komut", 10)
        abone, acik = None, None
        while self.calisiyor and rclpy.ok():
            if self.kamera_istenen != acik:         # yalnız seçili kamera dinlenir
                if abone is not None:
                    n.destroy_subscription(abone)
                acik = self.kamera_istenen
                abone = n.create_subscription(Image, KAYNAKLAR[acik][1], lambda m, k=acik: self._kare(m, k), qos_profile_sensor_data)
            rclpy.spin_once(n, timeout_sec=0.2)
        self.yayin = None
        n.destroy_node()
        rclpy.try_shutdown()

    def _durum(self, m):
        try:
            self.durum.emit(json.loads(m.data))
        except ValueError:
            pass

    def _kare(self, m, k):
        if k != self.kamera_istenen:
            return
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)
        if m.encoding == "rgb8":
            r = QImage(a.data, m.width, m.height, m.step, QImage.Format_RGB888).copy()
        elif m.encoding in ("mono8", "8UC1"):
            a = np.ascontiguousarray(a[::2, ::2])
            r = QImage(a.data, a.shape[1], a.shape[0], a.shape[1], QImage.Format_Grayscale8).copy()
        else:
            return
        self.kamera.emit(r)

    def _harita(self, m):
        a = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        self.harita.emit(a, -m.info.origin.position.x)

    def gonder(self, d):
        if self.yayin is None:
            return False
        self.yayin.publish(String(data=json.dumps(d)))
        return True


class GorevHaritasi(QWidget):
    secildi = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 420)
        self.setCursor(Qt.CrossCursor)
        self.alan, self.izgara, self.resim = 30.0, None, None
        self.rota, self.dron, self.rover = [], None, None
        self.hedef = self.aday = self.yol = None
        self.tarama, self.tarama_sira = [], 0
        self.izler = {"dron": [], "rover": []}

    def harita_al(self, a, alan):
        self.izgara, self.alan = a, alan
        rgb = np.empty((*a.shape, 3), np.uint8)
        rgb[:] = (38, 42, 48)
        acik = (a >= 0) & (a <= 50)
        t = np.clip(a, 0, 40)[..., None] / 40.0
        rgb[acik] = ((1 - t) * np.array([143, 176, 122]) + t * np.array([214, 190, 110])).astype(np.uint8)[acik]
        rgb[a == 60] = (196, 130, 70)
        rgb[a == 100] = (150, 40, 36)
        rgb = np.ascontiguousarray(rgb[::-1])
        self.resim = QImage(rgb.data, a.shape[1], a.shape[0], a.shape[1] * 3, QImage.Format_RGB888).copy()
        self.update()

    def hucre(self, x, y):
        if self.izgara is None or max(abs(x), abs(y)) >= self.alan:
            return None
        n = self.izgara.shape[0]
        return int(self.izgara[int((y + self.alan) / (2 * self.alan) * n), int((x + self.alan) / (2 * self.alan) * n)])

    def konum_al(self, ad, p):
        setattr(self, ad, p)
        iz = self.izler[ad]
        if not iz or math.dist(iz[-1], p[:2]) > 0.3:
            iz.append(p[:2])
            del iz[:-3000]

    def _olcek(self):
        k = min(self.width(), self.height()) - 16
        return k / (2 * self.alan), self.width() - k - 8, (self.height() - k) / 2, k      # sağa yaslı: sol boşluk yol ve kamera için

    def px(self, x, y):
        o, sx, sy, _ = self._olcek()
        return QPointF(sx + (x + self.alan) * o, sy + (self.alan - y) * o)

    def mousePressEvent(self, e):
        o, sx, sy, _ = self._olcek()
        x, y = (e.x() - sx) / o - self.alan, self.alan - (e.y() - sy) / o
        if e.button() == Qt.LeftButton and max(abs(x), abs(y)) < self.alan - 2:
            self.secildi.emit(x, y)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#1b1e22"))
        o, sx, sy, k = self._olcek()
        kare = QRectF(sx, sy, k, k)
        p.fillRect(kare, QColor(38, 42, 48))
        if self.resim is not None:
            p.drawImage(kare, self.resim)
        p.setFont(QFont("Arial", 8))
        for m in range(-int(self.alan // 10) * 10, int(self.alan) + 1, 10):
            p.setPen(QPen(QColor(255, 255, 255, 40), 1))
            p.drawLine(self.px(m, -self.alan), self.px(m, self.alan))
            p.drawLine(self.px(-self.alan, m), self.px(self.alan, m))
            p.setPen(QColor(255, 255, 255, 150))
            p.drawText(self.px(m, -self.alan) + QPointF(2, -3), f"{m} m")
        p.setPen(QPen(QColor(255, 255, 255, 120), 1))
        p.drawRect(kare)
        if self.yol:
            p.setPen(QPen(QColor(190, 160, 110, 160), max(4, 3 * o), Qt.SolidLine, Qt.FlatCap))
            p.drawLine(self.px(*self.yol[0]), self.px(-self.alan, self.yol[1][1]))
        for ad, renk in (("dron", "#ff6b6b"), ("rover", "#ffb74d")):
            if len(self.izler[ad]) > 1:
                p.setPen(QPen(QColor(renk), 1.5, Qt.DotLine))
                p.drawPolyline(QPolygonF([self.px(*q) for q in self.izler[ad]]))
        for i in range(len(self.tarama) - 1):        # tarama şeritleri: uçulan parlak, kalan soluk
            p.setPen(QPen(QColor(120, 200, 255, 150 if i + 1 < self.tarama_sira else 55), 1, Qt.DashLine))
            p.drawLine(self.px(*self.tarama[i]), self.px(*self.tarama[i + 1]))
        if len(self.rota) > 1:
            p.setPen(QPen(QColor("#00e5ff"), 3))
            p.drawPolyline(QPolygonF([self.px(*q) for q in self.rota]))
        for h, renk, ad in ((self.hedef, "#8e24aa", "HEDEF"), (self.aday, "#ffffff", "SEÇİLEN")):
            if h:
                q = self.px(*h)
                p.setPen(QPen(QColor(renk), 3))
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(q, 9, 9)
                p.drawLine(q + QPointF(-13, 0), q + QPointF(13, 0))
                p.drawLine(q + QPointF(0, -13), q + QPointF(0, 13))
                p.drawText(q + QPointF(12, -10), ad)
        if self.rover:
            x, y, yon = self.rover
            p.setPen(QPen(Qt.white, 1.5))
            p.setBrush(QColor("#ef6c00"))
            c, s = math.cos(yon), math.sin(yon)
            b = max(0.7, 7 / o)
            p.drawPolygon(QPolygonF([self.px(x + c * u - s * v, y + s * u + c * v)
                                     for u, v in ((b, 0), (.5 * b, .7 * b), (-b, .7 * b), (-b, -.7 * b), (.5 * b, -.7 * b))]))
        if self.dron:
            x, y, yon = self.dron
            q, r = self.px(x, y), 7
            p.setPen(QPen(Qt.white, 1.5))
            p.setBrush(QColor("#d32f2f"))
            for a in (45, 135, 225, 315):
                t = yon + math.radians(a)
                p.drawEllipse(q + QPointF(r * math.cos(t), -r * math.sin(t)), 4, 4)
            p.drawLine(q, q + QPointF(14 * math.cos(yon), -14 * math.sin(yon)))


class GorevSekmesi(QWidget):
    def __init__(self, log):
        super().__init__()
        self.log = log
        self.son, self.son_t, self.eski_durum = {}, 0.0, None
        duzen = QHBoxLayout(self)
        self.harita = GorevHaritasi()
        self.harita.secildi.connect(self.hedef_sec)
        duzen.addWidget(self.harita, stretch=1)

        sag = QVBoxLayout()
        kutu = QGroupBox("Görev durumu")
        g = QGridLayout(kutu)
        self.et = {}
        for i, (a, ad) in enumerate((("durum", "Aşama"), ("mesaj", "Bilgi"), ("dron", "Dron"), ("bat", "Dron bataryası"),
                                     ("rover", "Rover"), ("platform", "Platform"), ("hedef", "Hedef"))):
            g.addWidget(QLabel(ad + ":"), i, 0, Qt.AlignTop)
            e = QLabel("—")
            e.setWordWrap(True)
            e.setStyleSheet("font-weight: bold;")
            g.addWidget(e, i, 1)
            self.et[a] = e
        g.setColumnStretch(1, 1)
        self.kapsama = QProgressBar()
        self.kapsama.setFormat("Haritalanan alan %p%")
        g.addWidget(self.kapsama, 7, 0, 1, 2)
        sag.addWidget(kutu)

        self.secim = QLabel("Haritaya tıklayıp hedef seç.")
        self.secim.setWordWrap(True)
        sag.addWidget(self.secim)
        self.b_basla = QPushButton("GÖREVİ BAŞLAT")
        self.b_basla.setStyleSheet("background:#2e7d32; color:white; font-weight:bold; padding:8px;")
        self.b_git = QPushButton("Eldeki haritayla hedefe git")
        self.b_iptal = QPushButton("İPTAL: dron dönsün, rover dursun")
        self.b_iptal.setStyleSheet("background:#c62828; color:white; font-weight:bold; padding:8px;")
        self.b_inis = QPushButton("İnişi yeniden dene")
        self.b_basla.clicked.connect(self.baslat)
        self.b_git.clicked.connect(lambda: self.hedefle_gonder("git"))
        self.b_iptal.clicked.connect(lambda: self.komut({"k": "iptal"}))
        self.b_inis.clicked.connect(lambda: self.komut({"k": "inis_dene"}))
        for b in (self.b_basla, self.b_git, self.b_iptal, self.b_inis):
            sag.addWidget(b)
        acik = QLabel("<span style='color:#8fb07a'>■</span> geçilebilir &nbsp; <span style='color:#d6be6e'>■</span> maliyetli<br>"
                      "<span style='color:#c48246'>■</span> güvenlik payı &nbsp; <span style='color:#962824'>■</span> engel &nbsp; "
                      "<span style='color:#555'>■</span> bilinmeyen<br>"
                      "<span style='color:#00b8d4'>━</span> rover rotası")
        sag.addWidget(acik)
        sag.addStretch()
        w = QWidget()
        w.setLayout(sag)
        w.setFixedWidth(330)
        duzen.addWidget(w)

        self.kopru = None
        if ROS_VAR:
            self.kopru = RosKopru()
            self.kopru.durum.connect(self.durum_al)
            self.kopru.harita.connect(self.harita.harita_al)
            self.kopru.rota.connect(self.rota_al)
            self.kopru.start()
            self.kamera = KameraKutusu(self.harita, self.kopru, "sol_ust")
        else:
            self.et["mesaj"].setText("ROS 2 ortamı yok. LGC'yi baslat.sh ile aç.")
        self.zaman = QTimer(self)
        self.zaman.timeout.connect(self.tazele)
        self.zaman.start(500)
        self.tazele()

    def canli(self):
        return time.time() - self.son_t < 3

    def gorev_suruyor(self):
        return self.canli() and self.son.get("durum") not in BOSTA

    def rota_al(self, r):
        self.harita.rota = r
        self.harita.update()

    def hedef_sec(self, x, y):
        self.harita.aday = (x, y)
        self.tazele()
        self.harita.update()

    def secimi_yaz(self):
        """Harita ilerledikçe seçili noktanın durumu da güncellenir."""
        nokta = self.harita.aday or self.harita.hedef
        if not nokta:
            return
        x, y = nokta
        h = self.harita.hucre(x, y)
        ek = ("henüz haritalanmadı" if h is None or h < 0 else "ENGEL, rover gidemez" if h == 100
              else "güvenlik payı içinde, rover gidemez" if h > 50 else "geçilebilir")
        self.secim.setText(f"{'Seçilen' if self.harita.aday else 'Hedef'}: {x:.1f}, {y:.1f} m ({ek})")

    def komut(self, d):
        if not self.kopru or not self.kopru.gonder(d):
            self.log("Görev komutu gönderilemedi: ROS bağlantısı yok")
            return
        self.log(f"Görev komutu → {d}")

    def hedefle_gonder(self, k):
        d = {"k": k}
        if self.harita.aday:
            d["hedef"] = [round(v, 2) for v in self.harita.aday]
        self.komut(d)
        self.harita.aday = None

    def baslat(self):
        if QMessageBox.question(self, "Görevi başlat", "Rover araziye girecek, durunca dron kalkıp haritalamaya başlayacak.\n"
                                "Emin misin?") == QMessageBox.Yes:
            self.hedefle_gonder("baslat")

    def durum_al(self, d):
        self.son, self.son_t = d, time.time()
        if d["durum"] != self.eski_durum:
            self.eski_durum = d["durum"]
            self.log(f"Görev: {DURUMLAR.get(d['durum'], d['durum'])}. {d['mesaj']}")
        dr, e = d["dron"], self.et
        e["durum"].setText(DURUMLAR.get(d["durum"], d["durum"]))
        e["durum"].setStyleSheet("font-weight:bold; color:" + {"HATA": "#c62828", "TAMAM": "#2e7d32"}.get(d["durum"], "#1565c0"))
        e["mesaj"].setText(d["mesaj"])
        if dr["x"] is not None:
            e["dron"].setText(f"{dr['mod']}, {'ARMED' if dr['arm'] else 'DISARMED'}\n{dr['x']:.1f}, {dr['y']:.1f}, {dr['z']:.1f} m")
            if dr["yon"] is not None:
                self.harita.konum_al("dron", (dr["x"], dr["y"], dr["yon"]))
        e["bat"].setText("—" if dr["bat"] is None else f"%{dr['bat']}")
        r = d.get("rover")
        if r:
            e["rover"].setText(f"{d['rover_d'].get('durum', '—')}\n{r[0]:.1f}, {r[1]:.1f} m, {r[4]:.1f} m/s")
            self.harita.konum_al("rover", (r[0], r[1], r[3]))
        e["platform"].setText("Dron kilitli" if d["kilitli"] else "Boş")
        self.harita.hedef = d["hedef"]
        self.harita.yol = d.get("yol")
        self.harita.tarama, self.harita.tarama_sira = d.get("tarama_yolu", []), d["tarama"][0]
        e["hedef"].setText("—" if not d["hedef"] else f"{d['hedef'][0]:.1f}, {d['hedef'][1]:.1f} m")
        self.kapsama.setValue(int(round(d["kapsama"] * 100)))
        self.harita.update()
        self.tazele()

    def tazele(self):
        self.secimi_yaz()
        c, d = self.canli(), self.son
        bos = c and d.get("durum") in BOSTA
        hedef = bool(self.harita.aday or d.get("hedef"))
        kilit = bool(d.get("kilitli"))
        self.b_basla.setEnabled(bool(bos and hedef and kilit))
        self.b_git.setEnabled(bool(bos and hedef and kilit and d.get("kapsama", 0) > .05))
        self.b_iptal.setEnabled(bool(c and not bos))
        self.b_inis.setVisible(bool(c and d.get("durum") == "HATA" and not kilit and d["dron"]["arm"]))
        if self.kopru and not c:
            self.et["durum"].setText("Görev düğümü bekleniyor")

    def kapat(self):
        if self.kopru:
            self.kopru.calisiyor = False
            self.kopru.wait(1500)
