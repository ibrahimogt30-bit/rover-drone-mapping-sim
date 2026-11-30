"""Dronun canlı kamerası: haritanın köşesinde duran, büyüyüp küçülebilen pencere."""
import time
from PyQt5.QtCore import QEvent, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

KAYNAKLAR = {"renkli": ("Renkli", "/dron/renkli_kamera"), "inis": ("İniş", "/dron/kamera")}     # ikisi de 90° aşağı bakar
KUCUK, BASLIK, PAY = 320, 26, 10


class Goruntu(QWidget):
    tiklandi = pyqtSignal()

    def __init__(self):
        super().__init__()
        self.resim, self.t = None, 0.0
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip("Büyütmek / küçültmek için tıkla")

    def canli(self):
        return self.resim is not None and time.time() - self.t < 2

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.tiklandi.emit()

    def paintEvent(self, _):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#0d0f12"))
        if self.canli():
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            b = self.resim.size().scaled(self.size(), Qt.KeepAspectRatio)
            p.drawImage(self.rect().adjusted((self.width() - b.width()) // 2, (self.height() - b.height()) // 2,
                                             -((self.width() - b.width() + 1) // 2), -((self.height() - b.height() + 1) // 2)), self.resim)
        else:
            p.setPen(QColor("#9aa4ad"))
            p.setFont(QFont("Arial", 10))
            p.drawText(self.rect(), Qt.AlignCenter, "Kamera görüntüsü yok")


class KameraKutusu(QFrame):
    """`ust` pencere parçasının köşesine yerleşir. kose: 'sol_ust' | 'sol_alt'."""

    def __init__(self, ust, kopru, kose):
        super().__init__(ust)
        self.kopru, self.kose, self.buyuk, self.acik = kopru, kose, False, True
        self.setStyleSheet("KameraKutusu{background:#14181d;border:1px solid #58636d;} QLabel{color:#e6edf3;font-weight:bold;}"
                           "QPushButton{color:#e6edf3;background:#2a323a;border:none;padding:2px 8px;}"
                           "QPushButton:checked{background:#1565c0;}")
        d = QVBoxLayout(self)
        d.setContentsMargins(1, 1, 1, 1)
        d.setSpacing(0)
        bas = QWidget()
        bas.setFixedHeight(BASLIK)
        h = QHBoxLayout(bas)
        h.setContentsMargins(6, 2, 4, 2)
        self.et = QLabel("Dron kamerası")
        h.addWidget(self.et, 1)
        self.dugme = {}
        for k, (ad, _) in KAYNAKLAR.items():
            b = QPushButton(ad)
            b.setCheckable(True)
            b.clicked.connect(lambda _, k=k: self.kopru.kamera_sec(k))
            h.addWidget(b)
            self.dugme[k] = b
        self.kapa = QPushButton("–")
        self.kapa.setToolTip("Kamerayı gizle / göster")
        self.kapa.clicked.connect(self.ac_kapa)
        h.addWidget(self.kapa)
        d.addWidget(bas)
        self.goruntu = Goruntu()
        self.goruntu.tiklandi.connect(self.boyut_degistir)
        d.addWidget(self.goruntu, 1)
        kopru.kamera.connect(self.kare_al)
        kopru.kamera_secildi.connect(self.secim_goster)
        self.secim_goster(kopru.kamera_istenen)
        self.z = QTimer(self)
        self.z.timeout.connect(self.tazele)
        self.z.start(500)
        ust.installEventFilter(self)
        self.yerles()
        self.show()

    def secim_goster(self, k):
        for a, b in self.dugme.items():
            b.setChecked(a == k)
        self.goruntu.resim = None
        self.goruntu.update()

    def kare_al(self, resim):
        self.goruntu.resim, self.goruntu.t = resim, time.time()
        if self.isVisible() and self.acik:
            self.goruntu.update()

    def tazele(self):
        c = self.goruntu.canli()
        self.et.setText("● CANLI" if c else "Dron kamerası")
        self.et.setStyleSheet("color:#ff5252;" if c else "")
        if not c:
            self.goruntu.update()

    def boyut_degistir(self):
        self.buyuk = not self.buyuk
        self.yerles()

    def ac_kapa(self):
        self.acik = not self.acik
        self.goruntu.setVisible(self.acik)
        self.kapa.setText("–" if self.acik else "▢")
        self.yerles()

    def yerles(self):
        u = self.parentWidget()
        en = int(min(u.width() - 2 * PAY, (u.height() - BASLIK - 2 * PAY) * 4 / 3)) if self.buyuk else \
            int(min(KUCUK, u.width() * .45))
        if not self.acik:
            en = min(KUCUK, u.width() - 2 * PAY)
        boy = BASLIK + 2 + (int(en * 3 / 4) if self.acik else 0)
        y = PAY if self.kose == "sol_ust" else u.height() - boy - PAY
        self.setGeometry(PAY, max(0, y), max(60, en), boy)
        self.raise_()

    def eventFilter(self, nesne, e):
        if e.type() in (QEvent.Resize, QEvent.Show):
            self.yerles()
        return False
