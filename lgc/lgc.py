"""
Local Ground Control (LGC)
ArduPilot tabanlı İHA ve İKA'lar için PyQt5 yer kontrol istasyonu (çoklu araç + ortak görev).

Kurulum:
    pip install pyqt5 PyQtWebEngine pymavlink pyserial pyqtgraph
"""

import os
import signal
import sys
import subprocess
import csv
import math
import time
import queue
import random
from datetime import datetime
from collections import deque

from PyQt5.QtCore import QTimer, QThread, pyqtSignal, Qt, QPointF, QRectF, QUrl, QSettings
from PyQt5.QtGui import QPainter, QColor, QPen, QFont, QPolygonF, QPixmap, QIcon
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QComboBox,
    QLineEdit, QGroupBox, QGridLayout, QHBoxLayout, QVBoxLayout,
    QPlainTextEdit, QProgressBar, QDoubleSpinBox, QMessageBox,
    QTabWidget, QFileDialog, QCheckBox, QSpinBox, QFormLayout,
    QDialog, QTableWidget, QTableWidgetItem, QTreeWidget, QTreeWidgetItem,
    QHeaderView, QSplitter, QAbstractItemView,
)
from pymavlink import mavutil

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gorev_sekmesi import GorevSekmesi
from kamera import KameraKutusu

try:
    from serial.tools import list_ports
    PORT_LISTESI_VAR = True
except ImportError:
    PORT_LISTESI_VAR = False

OTOPILOT_VID = {0x1209, 0x2DAE, 0x26AC, 0x3162}
TELEMETRI_VID = {0x0403, 0x10C4}

try:
    import pyqtgraph as pg
    GRAFIK_VAR = True
except ImportError:
    GRAFIK_VAR = False

KAYIT_KLASORU = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ucus_kayitlari")

try:
    from PyQt5.QtWebEngineWidgets import QWebEngineView, QWebEnginePage
    HARITA_VAR = True
except ImportError:
    HARITA_VAR = False

PROGRAM_ADI = "Local Ground Control"
SURUM = "0.9.0"

COPTER_MODLARI = {
    "STABILIZE": 0, "ACRO": 1, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4,
    "LOITER": 5, "RTL": 6, "CIRCLE": 7, "LAND": 9, "BRAKE": 17,
}

ROVER_MODLARI = {
    "MANUAL": 0, "ACRO": 1, "STEERING": 3, "HOLD": 4, "LOITER": 5,
    "AUTO": 10, "RTL": 11, "SMART_RTL": 12, "GUIDED": 15,
}
ROVER_TIPLERI = {mavutil.mavlink.MAV_TYPE_GROUND_ROVER, mavutil.mavlink.MAV_TYPE_SURFACE_BOAT}


def arac_adi(sysid, tip):
    return f"{'İKA (rover)' if tip in ROVER_TIPLERI else 'İHA (dron)'} #{sysid}"


PILOT_MODLARI = {"STABILIZE", "ACRO", "ALT_HOLD", "LOITER", "CIRCLE"}

GPS_DURUMLARI = {
    0: "GPS Yok", 1: "Fix Yok", 2: "2D Fix", 3: "3D Fix",
    4: "DGPS", 5: "RTK Float", 6: "RTK Fixed",
}

SONUC_ACIKLAMA = {
    0: "KABUL EDİLDİ ✔", 1: "ŞU AN YAPILAMIYOR", 2: "REDDEDİLDİ ✘",
    3: "DESTEKLENMİYOR", 4: "BAŞARISIZ ✘", 5: "SÜRÜYOR...",
}

KOMUT_ISIMLERI = {
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM: "ARM/DISARM",
    mavutil.mavlink.MAV_CMD_DO_SET_MODE: "MOD DEĞİŞTİR",
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF: "KALKIŞ",
    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE: "MESAJ İSTEĞİ",
    mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION: "KALİBRASYON",
    mavutil.mavlink.MAV_CMD_ACCELCAL_VEHICLE_POS: "İVME KONUMU",
    mavutil.mavlink.MAV_CMD_DO_START_MAG_CAL: "PUSULA KAL. BAŞLAT",
    mavutil.mavlink.MAV_CMD_DO_CANCEL_MAG_CAL: "PUSULA KAL. İPTAL",
    mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN: "YENİDEN BAŞLAT",
}

KALIBRASYON_MESAJLARI = {"COMMAND_LONG", "MAG_CAL_PROGRESS", "MAG_CAL_REPORT",
                         "RC_CHANNELS", "PARAM_VALUE", "LOG_ENTRY"}
LOG_PARCA = 90


def klasor_ac(yol):
    os.makedirs(yol, exist_ok=True)
    if sys.platform.startswith("win"):
        os.startfile(yol)
    elif sys.platform == "darwin":
        subprocess.Popen(["open", yol])
    else:
        subprocess.Popen(["xdg-open", yol])


def mesafe_hesapla(enlem1, boylam1, enlem2, boylam2):
    R = 6371000
    f1, f2 = math.radians(enlem1), math.radians(enlem2)
    df = math.radians(enlem2 - enlem1)
    dl = math.radians(boylam2 - boylam1)
    a = math.sin(df / 2) ** 2 + math.cos(f1) * math.cos(f2) * math.sin(dl / 2) ** 2
    return 2 * R * math.asin(math.sqrt(a))


def bos_veri():
    return {
        "mod": None, "arm": None, "irtifa": None, "yer_hizi": None,
        "dikey_hiz": None, "yonelim": None, "roll": None, "pitch": None,
        "gps_fix": None, "uydu": None, "enlem": None, "boylam": None,
        "voltaj": None, "akim": None, "batarya_yuzde": None,
        "ev_enlem": None, "ev_boylam": None,
        "paket_kaybi": None, "rssi": None, "uzak_rssi": None,
    }


def portlari_bul():
    if not PORT_LISTESI_VAR:
        return []
    sonuc = []
    for p in list_ports.comports():
        aciklama = p.description or ""
        metin = (aciklama + " " + (p.manufacturer or "")).lower()
        if p.vid in OTOPILOT_VID or any(k in metin for k in ("ardupilot", "px4", "pixhawk", "cube", "fmu")):
            tur, baud = "Pixhawk USB", 115200
        elif p.vid in TELEMETRI_VID:
            tur, baud = "Telemetri radyosu", 57600
        else:
            tur, baud = aciklama, 57600
        sonuc.append((p.device, tur, baud))
    return sorted(sonuc, key=lambda x: int("".join(c for c in x[0] if c.isdigit()) or 0))


class YapayUfuk(QWidget):
    def __init__(self):
        super().__init__()
        self.roll = self.pitch = self.yonelim = 0.0
        self.irtifa = self.hiz = 0.0
        self.arm = "—"
        self.setMinimumSize(300, 230)

    def guncelle(self, roll, pitch, yonelim, irtifa, hiz, arm):
        self.roll, self.pitch, self.yonelim = roll, pitch, yonelim
        self.irtifa, self.hiz, self.arm = irtifa, hiz, arm
        self.update()

    def paintEvent(self, olay):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        cx, cy = w / 2, h / 2
# ekranda ±30° pitch görünsün
        derece_basina_piksel = h / 60

        p.save()
        p.translate(cx, cy)
        p.rotate(-self.roll)
        p.translate(0, self.pitch * derece_basina_piksel)
        b = max(w, h) * 2
        p.fillRect(QRectF(-b, -b, 2 * b, b), QColor("#3d8fd6"))
        p.fillRect(QRectF(-b, 0, 2 * b, b), QColor("#8b5a2b"))
        p.setPen(QPen(Qt.white, 2))
        p.drawLine(QPointF(-b, 0), QPointF(b, 0))

        p.setFont(QFont("Arial", 8))
        for aci in range(-30, 31, 5):
            if aci == 0:
                continue
            y = -aci * derece_basina_piksel
            uzunluk = w * 0.12 if aci % 10 == 0 else w * 0.05
            p.drawLine(QPointF(-uzunluk, y), QPointF(uzunluk, y))
            if aci % 10 == 0:
                p.drawText(QPointF(uzunluk + 4, y + 4), str(aci))
        p.restore()

        p.setPen(QPen(QColor("yellow"), 4))
        p.drawLine(QPointF(cx - 60, cy), QPointF(cx - 20, cy))
        p.drawLine(QPointF(cx + 20, cy), QPointF(cx + 60, cy))
        p.drawEllipse(QPointF(cx, cy), 4, 4)

        p.save()
        p.translate(cx, cy)
        p.rotate(-self.roll)
        p.setBrush(QColor("white"))
        p.setPen(Qt.NoPen)
        r = h * 0.42
        p.drawPolygon(QPolygonF([QPointF(0, -r), QPointF(-7, -r + 12), QPointF(7, -r + 12)]))
        p.restore()

        p.setPen(Qt.white)
        p.setFont(QFont("Arial", 11, QFont.Bold))
        p.drawText(QRectF(0, 4, w, 20), Qt.AlignCenter, f"YÖN {self.yonelim:03.0f}°")
        p.drawText(QRectF(6, cy - 30, 110, 20), Qt.AlignLeft, f"HIZ {self.hiz:.1f} m/s")
        p.drawText(QRectF(w - 116, cy - 30, 110, 20), Qt.AlignRight, f"İRT {self.irtifa:.1f} m")
        renk = QColor("#ff5252") if self.arm == "ARMED" else QColor("#b9f6ca")
        p.setPen(renk)
        p.setFont(QFont("Arial", 14, QFont.Bold))
        p.drawText(QRectF(0, cy + 25, w, 24), Qt.AlignCenter, self.arm)


HARITA_HTML = """<!DOCTYPE html>
<html><head><meta charset="utf-8">
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<style>html,body,#map{height:100%;margin:0;background:#222}</style>
</head><body><div id="map"></div>
<script>
var map = L.map('map').setView([39.0, 35.0], 6);
var uydu = L.tileLayer(
  'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
  {maxZoom: 19, attribution: 'Tiles © Esri'});
var osm = L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',
  {maxZoom: 19, attribution: '© OpenStreetMap'});
uydu.addTo(map);
L.control.layers({'Uydu': uydu, 'Sokak': osm}).addTo(map);
L.control.scale({imperial: false}).addTo(map);

var araclar = {}, ev = null, takip = true;
map.on('dragstart', function () { takip = false; });

function ikonYap(id, renk) {
  return L.divIcon({className: '', iconSize: [34, 34], iconAnchor: [17, 17],
    html: '<div id="ok' + id + '" style="width:34px;height:34px"><svg width="34" height="34" viewBox="0 0 34 34">' +
          '<polygon points="17,2 29,31 17,24 5,31" fill="' + renk + '" stroke="white" stroke-width="2"/></svg></div>'});
}
function guncelle(id, ad, renk, enlem, boylam, yon, secili) {
  var nokta = L.latLng(enlem, boylam);
  var a = araclar[id];
  if (!a) {
    a = araclar[id] = {isaret: L.marker(nokta, {icon: ikonYap(id, renk)}).addTo(map).bindTooltip(ad),
                       iz: L.polyline([], {color: renk, weight: 3}).addTo(map)};
    if (Object.keys(araclar).length == 1) map.setView(nokta, 18);
  } else a.isaret.setLatLng(nokta);
  var ok = document.getElementById('ok' + id);
  if (ok) ok.style.transform = 'rotate(' + yon + 'deg)';
  var noktalar = a.iz.getLatLngs(), son = noktalar[noktalar.length - 1];
  if (!son || son.distanceTo(nokta) > 0.5) a.iz.addLatLng(nokta);
  if (takip && secili) map.panTo(nokta, {animate: false});
}
function evAyarla(enlem, boylam) {
  if (ev) ev.setLatLng([enlem, boylam]);
  else ev = L.circleMarker([enlem, boylam], {radius: 9, color: 'white', weight: 2,
              fillColor: '#2e7d32', fillOpacity: 1}).addTo(map).bindTooltip('EV (H)', {permanent: true});
}
function izTemizle() { for (var k in araclar) araclar[k].iz.setLatLngs([]); }
function takipAc() { takip = true; }

var hedef = null;
map.on('contextmenu', function (e) {
  var lat = e.latlng.lat.toFixed(7), lon = e.latlng.lng.toFixed(7);
  L.popup().setLatLng(e.latlng).setContent(
    '<b>Hedef nokta</b><br>' + lat + ', ' + lon + '<br><br>' +
    '<button style="font-size:14px;padding:4px 12px;background:#6a1b9a;color:white;border:0;' +
    'border-radius:4px;cursor:pointer" onclick="gonder(' + lat + ',' + lon + ')">➤ Buraya Git</button>'
  ).openOn(map);
});
function gonder(lat, lon) {
  map.closePopup();

  console.log('HEDEF|' + lat + '|' + lon);
}
function hedefGoster(lat, lon) {
  if (hedef) hedef.setLatLng([lat, lon]);
  else hedef = L.circleMarker([lat, lon], {radius: 9, color: 'white', weight: 2,
               fillColor: '#8e24aa', fillOpacity: 1}).addTo(map)
               .bindTooltip('HEDEF', {permanent: true});
}
</script></body></html>"""


if HARITA_VAR:
    class HaritaSayfasi(QWebEnginePage):
        hedef_secildi = pyqtSignal(float, float)
        def javaScriptConsoleMessage(self, seviye, mesaj, satir, kaynak):
            if mesaj.startswith("HEDEF|"):
                _, enlem, boylam = mesaj.split("|")
                self.hedef_secildi.emit(float(enlem), float(boylam))
            else:
                if not hasattr(self, "gorulenler"):
                    self.gorulenler = set()
                if mesaj not in self.gorulenler:
                    self.gorulenler.add(mesaj)
                    print("Harita JS:", mesaj)


class Harita(QWidget):
    hedef_secildi = pyqtSignal(float, float)
    def __init__(self):
        super().__init__()
        duzen = QVBoxLayout(self)
        duzen.setContentsMargins(0, 0, 0, 0)
        self.hazir = False
        self.son_ev = None

        if HARITA_VAR:
            self.web = QWebEngineView()
            self.sayfa = HaritaSayfasi(self.web)
            self.sayfa.hedef_secildi.connect(self.hedef_secildi)
            self.web.setPage(self.sayfa)
    # sağ tık menüsünü Leaflet yönetsin
            self.web.setContextMenuPolicy(Qt.NoContextMenu)   # sağ tıkı Leaflet yönetsin
            self.web.loadFinished.connect(self.yuklendi)
            self.web.setHtml(HARITA_HTML, QUrl("https://localhost/"))
            duzen.addWidget(self.web, stretch=1)

            butonlar = QHBoxLayout()
            takip = QPushButton("Seçili Aracı Takip Et")
            temizle = QPushButton("İzi Temizle")
            takip.clicked.connect(lambda: self.js("takipAc()"))
            temizle.clicked.connect(lambda: self.js("izTemizle()"))
            butonlar.addWidget(takip)
            butonlar.addWidget(temizle)
            duzen.addLayout(butonlar)
        else:
            uyari = QLabel("Harita için web motoru kurulu değil.\n\n"
                           "cmd'de şunu çalıştır:\n  python -m pip install PyQtWebEngine\n"
                           "sonra programı yeniden başlat.")
            uyari.setAlignment(Qt.AlignCenter)
            uyari.setStyleSheet("font-size: 14px; color: #555;")
            duzen.addWidget(uyari)

    def yuklendi(self, basarili):
        self.hazir = basarili

    def js(self, kod):
        if HARITA_VAR and self.hazir:
            self.web.page().runJavaScript(kod)

    def hedef_goster(self, enlem, boylam):
        self.js(f"hedefGoster({enlem}, {boylam})")

    def guncelle(self, sysid, tip, v, secili):
        if v["enlem"] is None or not self.hazir:
            return
        renk = "orange" if tip in ROVER_TIPLERI else "red"
        self.js(f"guncelle({sysid}, '{arac_adi(sysid, tip)}', '{renk}', {v['enlem']}, {v['boylam']}, "
                f"{v['yonelim'] or 0}, {str(secili).lower()})")
        if not secili:
            return
        ev = (v["ev_enlem"], v["ev_boylam"])
        if ev[0] is not None and ev != self.son_ev:
            self.son_ev = ev
            self.js(f"evAyarla({ev[0]}, {ev[1]})")


class UcusKaydedici:
    ALANLAR = ["zaman_s", "saat", "mod", "arm", "enlem", "boylam", "irtifa",
               "yer_hizi", "dikey_hiz", "yonelim", "roll", "pitch", "gps_fix",
               "uydu", "voltaj", "akim", "batarya_yuzde", "ev_uzaklik", "paket_kaybi"]

    def __init__(self):
        self.dosya = None
        self.yazici = None
        self.yol = None
        self.t0 = 0
        self.satir_sayisi = 0

    @property
    def kayitta(self):
        return self.dosya is not None

    def baslat(self):
        os.makedirs(KAYIT_KLASORU, exist_ok=True)
        ad = datetime.now().strftime("ucus_%Y%m%d_%H%M%S.csv")
        self.yol = os.path.join(KAYIT_KLASORU, ad)
        self.dosya = open(self.yol, "w", newline="", encoding="utf-8-sig")
        self.yazici = csv.DictWriter(self.dosya, fieldnames=self.ALANLAR)
        self.yazici.writeheader()
        self.t0 = time.time()
        self.satir_sayisi = 0
        return self.yol

    def yaz(self, v, ev_uzaklik):
        if not self.kayitta:
            return
        satir = {k: v.get(k) for k in self.ALANLAR if k in v}
        satir["zaman_s"] = round(time.time() - self.t0, 2)
        satir["saat"] = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        satir["ev_uzaklik"] = None if ev_uzaklik is None else round(ev_uzaklik, 1)
        for k in ("roll", "pitch", "irtifa", "yer_hizi", "dikey_hiz", "voltaj"):
            if satir.get(k) is not None:
                satir[k] = round(satir[k], 2)
        self.yazici.writerow(satir)
        self.satir_sayisi += 1
        if self.satir_sayisi % 20 == 0:
            self.dosya.flush()

    def durdur(self):
        if not self.kayitta:
            return None
        self.dosya.close()
        self.dosya = None
        return self.yol


class GrafikSayfasi(QWidget):
    PENCERE_SANIYE = 120

    def __init__(self):
        super().__init__()
        duzen = QVBoxLayout(self)

        if not GRAFIK_VAR:
            uyari = QLabel("Grafikler için pyqtgraph kurulu değil.\n\n"
                           "cmd'de:  python -m pip install pyqtgraph\n"
                           "sonra programı yeniden başlat.")
            uyari.setAlignment(Qt.AlignCenter)
            uyari.setStyleSheet("font-size: 14px; color: #555;")
            duzen.addWidget(uyari)
            return

        ust = QHBoxLayout()
        self.durum = QLabel("Gösterilen: CANLI veri (son 2 dk)")
        self.durum.setStyleSheet("font-weight: bold;")
        ac = QPushButton("Kayıtlı Uçuşu Aç (CSV)...")
        canli = QPushButton("Canlıya Dön")
        klasor = QPushButton("Kayıt Klasörünü Aç")
        ac.clicked.connect(self.csv_ac)
        canli.clicked.connect(self.canliya_don)
        klasor.clicked.connect(self.klasoru_ac)
        ust.addWidget(self.durum, stretch=1)
        for b in (ac, canli, klasor):
            ust.addWidget(b)
        duzen.addLayout(ust)

        pg.setConfigOptions(antialias=True)
        self.grafikler = {}
        tanimlar = [("irtifa", "İrtifa (m)", "#1565c0"),
                    ("yer_hizi", "Yer Hızı (m/s)", "#2e7d32"),
                    ("voltaj", "Batarya (V)", "#c62828")]
        ilk = None
        for anahtar, baslik, renk in tanimlar:
            g = pg.PlotWidget(background="w")
            g.setLabel("left", baslik)
            g.getAxis("left").enableAutoSIPrefix(False)
            g.setLabel("bottom", "Zaman (s)")
            g.showGrid(x=True, y=True, alpha=0.3)
            if ilk is not None:
                g.setXLink(ilk)
            ilk = ilk or g
            egri = g.plot(pen=pg.mkPen(renk, width=2))
            self.grafikler[anahtar] = egri
            duzen.addWidget(g)

        self.t0 = None
        self.zamanlar = deque(maxlen=self.PENCERE_SANIYE * 10)
        self.tampon = {k: deque(maxlen=self.PENCERE_SANIYE * 10) for k in self.grafikler}
        self.canli_mi = True

        self.zamanlayici = QTimer()
        self.zamanlayici.timeout.connect(self.ciz)
        self.zamanlayici.start(200)

    def ekle(self, v):
        if not GRAFIK_VAR:
            return
        simdi = time.time()
        if self.t0 is None:
            self.t0 = simdi
        t = simdi - self.t0
        if self.zamanlar and t - self.zamanlar[-1] > 1.0:
            self.zamanlar.append(t - 0.5)
            for k in self.tampon:
                self.tampon[k].append(float("nan"))
        self.zamanlar.append(t)
        for k in self.tampon:
            self.tampon[k].append(v[k] if v[k] is not None else float("nan"))

    def ciz(self):
        if self.canli_mi and self.zamanlar:
            x = list(self.zamanlar)
            for k, egri in self.grafikler.items():
                egri.setData(x, list(self.tampon[k]), connect="finite")

    def csv_ac(self):
        yol, _ = QFileDialog.getOpenFileName(
            self, "Uçuş kaydı seç", KAYIT_KLASORU, "CSV dosyaları (*.csv)")
        if not yol:
            return
        x = []
        y = {k: [] for k in self.grafikler}

        def sayi(metin):
            try:
                return float(metin)
            except (TypeError, ValueError):
                return float("nan")

        with open(yol, newline="", encoding="utf-8-sig") as f:
            for satir in csv.DictReader(f):
                x.append(sayi(satir["zaman_s"]))
                for k in y:
                    y[k].append(sayi(satir.get(k)))
        self.canli_mi = False
        for k, egri in self.grafikler.items():
            egri.setData(x, y[k], connect="finite")
        sure = x[-1] if x else 0
        self.durum.setText(f"Gösterilen: {os.path.basename(yol)}  "
                           f"({len(x)} satır, {sure:.0f} s)")

    def canliya_don(self):
        self.canli_mi = True
        self.durum.setText("Gösterilen: CANLI veri (son 2 dk)")
        self.ciz()

    def klasoru_ac(self):
        klasor_ac(KAYIT_KLASORU)


class AyarlarSayfasi(QWidget):
    def __init__(self, ayarlar):
        super().__init__()
        self.ayarlar = ayarlar
        dis = QVBoxLayout(self)

        kutu = QGroupBox("Batarya Koruması (yer istasyonu tarafı)")
        kutu.setMaximumWidth(620)
        form = QFormLayout(kutu)
        self.aktif = QCheckBox("Etkin")
        self.uyari = QSpinBox()
        self.uyari.setRange(10, 60)
        self.uyari.setSuffix(" %")
        self.kritik = QSpinBox()
        self.kritik.setRange(5, 40)
        self.kritik.setSuffix(" %")
        self.eylem = QComboBox()
        self.eylem.addItems(["LAND", "RTL"])

        self.aktif.setChecked(ayarlar.value("bat/aktif", True, type=bool))
        self.uyari.setValue(ayarlar.value("bat/uyari", 30, type=int))
        self.kritik.setValue(ayarlar.value("bat/kritik", 15, type=int))
        self.eylem.setCurrentText(ayarlar.value("bat/eylem", "LAND"))

        form.addRow("Koruma:", self.aktif)
        form.addRow("Uyarı seviyesi:", self.uyari)
        form.addRow("Kritik seviye:", self.kritik)
        form.addRow("Kritik seviyede:", self.eylem)
        bilgi = QLabel(
            "Batarya yüzdesi uyarı seviyesinin altına inince log'a uyarı yazılır ve bip sesi çalar.\n"
            "Kritik seviyenin altına inince İHA havadaysa seçilen mod (LAND/RTL) otomatik gönderilir.\n\n"
            "Önemli: Bu koruma telemetri bağlantısı varken çalışır. Bağlantı koparsa yer\n"
            "istasyonu hiçbir şey yapamaz. Bu yüzden Pixhawk'ın kendi batarya failsafe'i de\n"
            "ayarlı olmalı: BATT_LOW_VOLT, BATT_CRT_VOLT, BATT_FS_LOW_ACT, BATT_FS_CRT_ACT.")
        bilgi.setStyleSheet("color: #555;")
        form.addRow(bilgi)
        dis.addWidget(kutu)
        dis.addStretch()

        self.aktif.toggled.connect(lambda d: ayarlar.setValue("bat/aktif", d))
        self.uyari.valueChanged.connect(lambda d: ayarlar.setValue("bat/uyari", d))
        self.kritik.valueChanged.connect(lambda d: ayarlar.setValue("bat/kritik", d))
        self.eylem.currentTextChanged.connect(lambda d: ayarlar.setValue("bat/eylem", d))


def logo_ciz(boyut):
    pm = QPixmap(boyut, boyut)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QColor("#1565c0"))
    p.setPen(Qt.NoPen)
    p.drawRoundedRect(QRectF(0, 0, boyut, boyut), boyut * 0.2, boyut * 0.2)
    s = boyut / 100
    p.setBrush(QColor("white"))
    p.drawPolygon(QPolygonF([QPointF(50 * s, 14 * s), QPointF(78 * s, 82 * s),
                             QPointF(50 * s, 66 * s), QPointF(22 * s, 82 * s)]))
    p.end()
    return pm


class GirisEkrani(QDialog):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(PROGRAM_ADI)
        self.setWindowIcon(QIcon(logo_ciz(64)))
        self.setFixedSize(460, 330)
        self.setStyleSheet("QDialog { background: white; }")

        duzen = QVBoxLayout(self)
        duzen.setContentsMargins(40, 30, 40, 24)

        logo = QLabel()
        logo.setPixmap(logo_ciz(84))
        logo.setAlignment(Qt.AlignCenter)
        baslik = QLabel(PROGRAM_ADI)
        baslik.setAlignment(Qt.AlignCenter)
        baslik.setStyleSheet("font-size: 26px; font-weight: bold; color: #1a237e;")
        alt = QLabel(f"İHA Yer Kontrol İstasyonu  •  v{SURUM}")
        alt.setAlignment(Qt.AlignCenter)
        alt.setStyleSheet("font-size: 13px; color: #666;")


        basla = QPushButton("Başla")
        basla.setMinimumHeight(40)
        basla.setDefault(True)
        basla.setStyleSheet("QPushButton { background: #1565c0; color: white; font-size: 15px;"
                            " font-weight: bold; border-radius: 6px; }"
                            "QPushButton:hover { background: #0d47a1; }")
        basla.clicked.connect(self.accept)
        cikis = QPushButton("Çıkış")
        cikis.setFlat(True)
        cikis.clicked.connect(self.reject)

        duzen.addWidget(logo)
        duzen.addWidget(baslik)
        duzen.addWidget(alt)
        duzen.addStretch()
        duzen.addWidget(basla)
        duzen.addWidget(cikis, alignment=Qt.AlignCenter)

IVME_KONUMLARI = {
    1: ("DÜZ", "İHA'yı düz bir zemine, normal duruşunda koy."),
    2: ("SOLA YATIK", "Sol tarafı yere gelecek şekilde yan yatır."),
    3: ("SAĞA YATIK", "Sağ tarafı yere gelecek şekilde yan yatır."),
    4: ("BURUN AŞAĞI", "Burnu dik aşağı bakacak şekilde tut."),
    5: ("BURUN YUKARI", "Burnu dik yukarı bakacak şekilde tut."),
    6: ("SIRT ÜSTÜ", "Ters çevir (üstü yere gelsin)."),
}
RC_ISIMLERI = {1: "Roll", 2: "Pitch", 3: "Gaz", 4: "Yaw", 5: "Mod", 6: "Aux 6", 7: "Aux 7", 8: "Aux 8"}


class KalibrasyonSayfasi(QWidget):
    def __init__(self, komut_gonder, log, durum_al):
        super().__init__()
        self.komut_gonder = komut_gonder
        self.log = log
        self.durum_al = durum_al
        self.ivme_konum = None
        self.rc_kayit = False
        self.rc_min, self.rc_max, self.rc_son = {}, {}, {}

        self.setStyleSheet("QProgressBar { text-align: center; border: 1px solid #bbb; border-radius: 3px; }"
                           "QProgressBar::chunk { background: #90caf9; }")
        izgara = QGridLayout(self)
        izgara.addWidget(self.ivme_kutusu(), 0, 0)
        izgara.addWidget(self.seviye_kutusu(), 1, 0)
        izgara.addWidget(self.pusula_kutusu(), 2, 0)
        izgara.addWidget(self.rc_kutusu(), 0, 1, 3, 1)
        izgara.setColumnStretch(0, 1)
        izgara.setColumnStretch(1, 1)
        izgara.setRowStretch(3, 1)

    def ivme_kutusu(self):
        kutu = QGroupBox("1) İvmeölçer kalibrasyonu (6 yön)")
        d = QVBoxLayout(kutu)
        self.ivme_yazi = QLabel("Başlat'a bas. Pixhawk sırayla 6 farklı konum isteyecek.")
        self.ivme_yazi.setWordWrap(True)
        self.ivme_yazi.setMinimumHeight(44)
        self.ivme_yazi.setStyleSheet("font-size: 14px;")
        satir = QHBoxLayout()
        self.ivme_basla = QPushButton("Başlat")
        self.ivme_devam = QPushButton("Konumda, devam ▶")
        self.ivme_devam.setEnabled(False)
        self.ivme_devam.setStyleSheet("font-weight: bold;")
        self.ivme_basla.clicked.connect(self.ivme_baslat)
        self.ivme_devam.clicked.connect(self.ivme_onayla)
        satir.addWidget(self.ivme_basla)
        satir.addWidget(self.ivme_devam)
        d.addWidget(self.ivme_yazi)
        d.addLayout(satir)
        return kutu

    def seviye_kutusu(self):
        kutu = QGroupBox("2) Seviye (Level) kalibrasyonu")
        d = QVBoxLayout(kutu)
        y = QLabel("İHA'yı uçuştaki duruşunda tamamen düz bir zemine koy ve bas. "
                   "Havada bir yöne kayıyorsa bu kalibrasyonu tekrarla.")
        y.setWordWrap(True)
        b = QPushButton("Seviyeyi Kaydet")
        b.clicked.connect(lambda: self.gonder("KAL_SEVIYE"))
        d.addWidget(y)
        d.addWidget(b)
        return kutu

    def pusula_kutusu(self):
        kutu = QGroupBox("3) Pusula kalibrasyonu")
        d = QVBoxLayout(kutu)
        y = QLabel("Başlat'a bas ve İHA'yı her eksende yavaşça döndür (tüm yüzleri bir kez "
                   "yere bakacak şekilde). Metal eşyalardan ve araçlardan uzak dur.")
        y.setWordWrap(True)
        d.addWidget(y)
        self.pusula_cubuklari = {}
        self.pusula_alani = QVBoxLayout()
        d.addLayout(self.pusula_alani)
        satir = QHBoxLayout()
        basla = QPushButton("Başlat")
        iptal = QPushButton("İptal")
        self.yeniden_baslat = QPushButton("Pixhawk'ı Yeniden Başlat")
        self.yeniden_baslat.setEnabled(False)
        basla.clicked.connect(self.pusula_baslat)
        iptal.clicked.connect(lambda: self.gonder("KAL_PUSULA_IPTAL", kontrol=False))
        self.yeniden_baslat.clicked.connect(self.pixhawk_yeniden_baslat)
        for b in (basla, iptal, self.yeniden_baslat):
            satir.addWidget(b)
        d.addLayout(satir)
        return kutu

    def rc_kutusu(self):
        kutu = QGroupBox("4) Kumanda (RC)")
        d = QVBoxLayout(kutu)
        self.rc_durum = QLabel("Kumanda sinyali: —")
        self.rc_durum.setStyleSheet("font-size: 14px; font-weight: bold;")
        d.addWidget(self.rc_durum)
        self.rc_cubuklari = {}
        for kanal in range(1, 9):
            c = QProgressBar()
            c.setRange(800, 2200)
            c.setValue(800)
            c.setFormat(f"CH{kanal} {RC_ISIMLERI[kanal]}: —")
            c.setTextVisible(True)
            self.rc_cubuklari[kanal] = c
            d.addWidget(c)
        aciklama = QLabel(
            "Kalibrasyon: \"Başlat\"a bas, tüm çubukları ve anahtarları birkaç kez en uçlara "
            "kadar götür. Sonra çubukları ortala, gazı en alta indir ve \"Bitir\"e bas.\n"
            "Not: Kumanda ile alıcının eşleştirilmesi (bind) kumandanın kendi menüsünden yapılır.")
        aciklama.setWordWrap(True)
        aciklama.setStyleSheet("color: #555;")
        d.addWidget(aciklama)
        satir = QHBoxLayout()
        self.rc_basla = QPushButton("Kalibrasyonu Başlat")
        self.rc_bitir = QPushButton("Bitir ve Kaydet")
        self.rc_bitir.setEnabled(False)
        self.rc_basla.clicked.connect(self.rc_baslat)
        self.rc_bitir.clicked.connect(self.rc_bitir_kaydet)
        satir.addWidget(self.rc_basla)
        satir.addWidget(self.rc_bitir)
        d.addLayout(satir)
        d.addStretch()
        return kutu

    def gonder(self, ad, deger=None, kontrol=True):
        if kontrol and self.durum_al()["arm"] == "ARMED":
            QMessageBox.warning(self, "Kalibrasyon", "İHA ARMED durumda. Önce disarm et.")
            return False
        return self.komut_gonder(ad, deger)

    def baglanti_kuruldu(self):
        self.komut_gonder("RC_AKIS", 10)

    def ivme_baslat(self):
        if self.gonder("KAL_IVME"):
            self.ivme_yazi.setText("Pixhawk'tan ilk konum bekleniyor...")

    def ivme_onayla(self):
        if self.ivme_konum:
            self.komut_gonder("KAL_IVME_POZ", self.ivme_konum)
            self.ivme_devam.setEnabled(False)
            self.ivme_yazi.setText(f"{self.ivme_konum}/6 ölçülüyor, İHA'yı kıpırdatma...")

    def pusula_baslat(self):
        if self.gonder("KAL_PUSULA"):
            for c in self.pusula_cubuklari.values():
                c.setValue(0)
            self.yeniden_baslat.setEnabled(False)

    def pusula_cubugu(self, pusula_id):
        if pusula_id not in self.pusula_cubuklari:
            c = QProgressBar()
            c.setFormat(f"Pusula {pusula_id + 1}: %p%")
            self.pusula_cubuklari[pusula_id] = c
            self.pusula_alani.addWidget(c)
        return self.pusula_cubuklari[pusula_id]

    def pixhawk_yeniden_baslat(self):
        if QMessageBox.question(self, "Yeniden başlat",
                                "Pixhawk yeniden başlatılsın mı? Bağlantı birkaç saniye kopacak.") \
                == QMessageBox.Yes:
            self.gonder("YENIDEN_BASLAT")

    def rc_baslat(self):
        if not self.rc_son:
            QMessageBox.warning(self, "Kumanda", "Kumanda sinyali yok. Kumandayı aç ve alıcının bağlı olduğundan emin ol.")
            return
        if not self.gonder("RC_AKIS", 10):
            return
        self.rc_min = dict(self.rc_son)
        self.rc_max = dict(self.rc_son)
        self.rc_kayit = True
        self.rc_basla.setEnabled(False)
        self.rc_bitir.setEnabled(True)
        self.log("RC kalibrasyonu: çubukları ve anahtarları uçlara kadar hareket ettir...")

    def rc_bitir_kaydet(self):
        self.rc_kayit = False
        self.rc_basla.setEnabled(True)
        self.rc_bitir.setEnabled(False)
        yazilacak, ozet = [], []
        for k in range(1, 9):
            mn, mx = self.rc_min.get(k), self.rc_max.get(k)
            if mn is None or mx is None or mx - mn < 300:
                continue
            orta = (mn + mx) // 2
            if k == 3:
# gazın trim değeri en alt nokta
                trim = mn
            elif k in (1, 2, 4):
                trim = self.rc_son.get(k, orta)
                if abs(trim - orta) > 0.2 * (mx - mn):
                    self.log(f"Uyarı: CH{k} {RC_ISIMLERI[k]} ortada değildi ({trim}); "
                             f"trim olarak aralığın ortası ({orta}) kullanıldı")
                    trim = orta
            else:
                trim = orta
            yazilacak += [(f"RC{k}_MIN", mn), (f"RC{k}_MAX", mx), (f"RC{k}_TRIM", trim)]
            ozet.append(f"CH{k} {RC_ISIMLERI[k]}: {mn}–{trim}–{mx}")
        if not yazilacak:
            QMessageBox.warning(self, "Kumanda", "Hiçbir kanal yeterince hareket ettirilmedi.")
            return
        metin = "\n".join(ozet)
        if QMessageBox.question(self, "Kumanda kalibrasyonu",
                                f"Şu değerler Pixhawk'a yazılsın mı?\n\n{metin}") != QMessageBox.Yes:
            self.log("RC kalibrasyonu iptal edildi")
            return
        for isim, deger in yazilacak:
            self.komut_gonder("PARAM_YAZ", (isim, deger))
        self.log(f"RC kalibrasyonu: {len(yazilacak)} parametre gönderildi")

    def mesaj_al(self, m):
        tip = m["mavpackettype"]
        M = mavutil.mavlink

        if tip == "COMMAND_LONG" and m["command"] == M.MAV_CMD_ACCELCAL_VEHICLE_POS:
            konum = int(m["param1"])
            if konum == M.ACCELCAL_VEHICLE_POS_SUCCESS:
                self.ivme_konum = None
                self.ivme_devam.setEnabled(False)
                self.ivme_yazi.setText("✔ İvmeölçer kalibrasyonu BAŞARILI.")
                self.log("İvmeölçer kalibrasyonu başarılı")
            elif konum == M.ACCELCAL_VEHICLE_POS_FAILED:
                self.ivme_konum = None
                self.ivme_devam.setEnabled(False)
                self.ivme_yazi.setText("✘ İvmeölçer kalibrasyonu BAŞARISIZ. Tekrar dene.")
            elif konum in IVME_KONUMLARI:
                self.ivme_konum = konum
                ad, tarif = IVME_KONUMLARI[konum]
                self.ivme_yazi.setText(f"<b>{konum}/6 — {ad}</b><br>{tarif} Hazır olunca devam'a bas.")
                self.ivme_devam.setEnabled(True)

        elif tip == "MAG_CAL_PROGRESS":
            self.pusula_cubugu(m["compass_id"]).setValue(m["completion_pct"])

        elif tip == "MAG_CAL_REPORT":
            c = self.pusula_cubugu(m["compass_id"])
            if m["cal_status"] == M.MAG_CAL_SUCCESS:
                c.setValue(100)
                c.setFormat(f"Pusula {m['compass_id'] + 1}: ✔ BAŞARILI (uyum {m['fitness']:.1f})")
                self.yeniden_baslat.setEnabled(True)
                self.log(f"Pusula {m['compass_id'] + 1} kalibrasyonu başarılı. Yeniden başlatma gerekli.")
            else:
                c.setFormat(f"Pusula {m['compass_id'] + 1}: ✘ BAŞARISIZ")
                self.log(f"Pusula {m['compass_id'] + 1} kalibrasyonu başarısız (durum {m['cal_status']})")

        elif tip == "RC_CHANNELS":
            kanal_sayisi = m["chancount"]
            for k in range(1, 9):
                deger = m[f"chan{k}_raw"]
                c = self.rc_cubuklari[k]
                if k > kanal_sayisi or deger in (0, 65535):
                    c.setFormat(f"CH{k} {RC_ISIMLERI[k]}: —")
                    c.setValue(800)
                    self.rc_son.pop(k, None)
                    continue
                self.rc_son[k] = deger
                c.setValue(max(800, min(2200, deger)))
                ek = ""
                if self.rc_kayit:
                    self.rc_min[k] = min(self.rc_min.get(k, deger), deger)
                    self.rc_max[k] = max(self.rc_max.get(k, deger), deger)
                    ek = f"   [{self.rc_min[k]}–{self.rc_max[k]}]"
                c.setFormat(f"CH{k} {RC_ISIMLERI[k]}: {deger}{ek}")
            if kanal_sayisi > 0 and self.rc_son:
                rssi = m["rssi"]
                rssi_yazi = "" if rssi == 255 else f", sinyal %{rssi * 100 // 254}"
                self.rc_durum.setText(f"Kumanda sinyali: VAR ({kanal_sayisi} kanal{rssi_yazi})")
                self.rc_durum.setStyleSheet("font-size:14px; font-weight:bold; color:#2e7d32;")
            else:
                self.rc_durum.setText("Kumanda sinyali: YOK")
                self.rc_durum.setStyleSheet("font-size:14px; font-weight:bold; color:#c62828;")


LOG_KLASORU = os.path.join(os.path.dirname(os.path.abspath(__file__)), "loglar")

HAZIR_GRAFIKLER = [
    ("Roll: istenen / gerçek", [("ATT", "DesRoll"), ("ATT", "Roll")],
     "İki çizgi üst üste olmalı. Ayrışma varsa PID ayarı ya da mekanik sorun olabilir."),
    ("Pitch: istenen / gerçek", [("ATT", "DesPitch"), ("ATT", "Pitch")],
     "İki çizgi üst üste olmalı."),
    ("Yaw: istenen / gerçek", [("ATT", "DesYaw"), ("ATT", "Yaw")],
     "Yaw'da sürekli fark varsa motorlar eğik ya da yaw gücü yetersiz olabilir."),
    ("Titreşim (VIBE)", [("VIBE", "VibeX"), ("VIBE", "VibeY"), ("VIBE", "VibeZ")],
     "30'un altı iyi, 30-60 sınırda, 60'ın üstü kötü (m/s²)."),
    ("İrtifa: hedef / gerçek", [("CTUN", "DAlt"), ("CTUN", "Alt")],
     "Hedef ve gerçek irtifa. Büyük fark: gaz ayarı / itki sorunu."),
    ("Motor çıkışları (RCOU)", [("RCOU", "C1"), ("RCOU", "C2"), ("RCOU", "C3"), ("RCOU", "C4")],
     "Motorlar birbirine yakın olmalı. Biri sürekli yüksekse ağırlık merkezi kaymış ya da motor zayıf."),
    ("Batarya", [("BAT", "Volt"), ("BAT", "Curr")],
     "Voltaj (V) ve akım (A)."),
    ("GPS kalitesi", [("GPS", "NSats"), ("GPS", "HDop")],
     "Uydu sayısı 8+ ve HDop 1.5 altı iyi."),
]


def anahtar_bul(veriler, mesaj):
    if mesaj in veriler:
        return mesaj
    for k in sorted(veriler):
        if k.startswith(mesaj + "["):
            return k
    return None


class LogOkuyucu(QThread):
    ilerleme = pyqtSignal(int)
    bitti = pyqtSignal(dict, list, str)

    def __init__(self, yol):
        super().__init__()
        self.yol = yol

    def run(self):
        veriler = {}
        olaylar = []
        atla = {"FMT", "FMTU", "UNIT", "MULT", "PARM", "FILE"}
        mod_isimleri = {v: k for k, v in COPTER_MODLARI.items()}
        try:
            log = mavutil.mavlink_connection(self.yol)
            t0 = None
            son_yuzde = -1
            while True:
                m = log.recv_msg()
                if m is None:
                    break
                tip = m.get_type()
                if tip in atla or tip == "BAD_DATA":
                    continue
                zaman_us = getattr(m, "TimeUS", None)
                if zaman_us is None:
                    continue
                if t0 is None:
                    t0 = zaman_us
                t = (zaman_us - t0) / 1e6

                if tip == "MODE":
                    olaylar.append((t, "MOD", mod_isimleri.get(m.ModeNum, str(m.ModeNum))))
                elif tip == "MSG":
                    olaylar.append((t, "MESAJ", m.Message))
                elif tip == "ERR":
                    olaylar.append((t, "HATA", f"Alt sistem {m.Subsys}, kod {m.ECode}"))
                elif tip == "EV":
                    olaylar.append((t, "OLAY", f"Olay {m.Id}"))

                fmt = getattr(m, "fmt", None)
                ornek = getattr(fmt, "instance_field", None) if fmt else None
                anahtar = f"{tip}[{getattr(m, ornek)}]" if ornek else tip

                kayit = veriler.setdefault(anahtar, {"_t": []})
                kayit["_t"].append(t)
                for alan in m.get_fieldnames():
                    if alan == "TimeUS":
                        continue
                    deger = getattr(m, alan, None)
                    if isinstance(deger, (int, float)):
                        kayit.setdefault(alan, []).append(float(deger))

                yuzde = int(100 * log.offset / max(1, log.data_len))
                if yuzde != son_yuzde:
                    son_yuzde = yuzde
                    self.ilerleme.emit(yuzde)
            for k, kayit in veriler.items():
                n = len(kayit["_t"])
                for alan in [a for a in kayit if a != "_t" and len(kayit[a]) != n]:
                    del kayit[alan]
            self.bitti.emit(veriler, olaylar, "")
        except Exception as hata:
            self.bitti.emit({}, [], str(hata))


class LogSayfasi(QWidget):
    RENKLER = ["#1565c0", "#c62828", "#2e7d32", "#ef6c00", "#6a1b9a", "#00838f", "#5d4037", "#ad1457"]

    def __init__(self, komut_gonder, log):
        super().__init__()
        self.komut_gonder = komut_gonder
        self.log = log
        self.veriler = {}
        self.okuyucu = None
        self.indirilen_id = None

        ana = QHBoxLayout(self)
        bolucu = QSplitter(Qt.Horizontal)
        ana.addWidget(bolucu)

        sol = QWidget()
        sd = QVBoxLayout(sol)
        sd.setContentsMargins(0, 0, 0, 0)

        indir_kutu = QGroupBox("Pixhawk'taki loglar")
        ik = QVBoxLayout(indir_kutu)
        self.tablo = QTableWidget(0, 3)
        self.tablo.setHorizontalHeaderLabels(["No", "Tarih", "Boyut"])
        self.tablo.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tablo.verticalHeader().setVisible(False)
        self.tablo.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.tablo.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.tablo.setMaximumHeight(140)
        ik.addWidget(self.tablo)
        s1 = QHBoxLayout()
        liste = QPushButton("Listeyi Al")
        self.indir_butonu = QPushButton("İndir")
        iptal = QPushButton("İptal")
        liste.clicked.connect(self.liste_iste)
        self.indir_butonu.clicked.connect(self.indir)
        iptal.clicked.connect(self.iptal)
        for b in (liste, self.indir_butonu, iptal):
            s1.addWidget(b)
        ik.addLayout(s1)
        self.indirme_cubugu = QProgressBar()
        self.indirme_cubugu.setFormat("%p%")
        self.indirme_yazi = QLabel("İndirme USB ile hızlıdır; telemetri radyosuyla çok yavaştır.")
        self.indirme_yazi.setWordWrap(True)
        self.indirme_yazi.setStyleSheet("color:#555;")
        ik.addWidget(self.indirme_cubugu)
        ik.addWidget(self.indirme_yazi)
        sd.addWidget(indir_kutu)

        ac_kutu = QGroupBox("Log dosyası")
        ak = QVBoxLayout(ac_kutu)
        s2 = QHBoxLayout()
        ac = QPushButton(".bin Dosyası Aç...")
        klasor = QPushButton("Klasörü Aç")
        ac.clicked.connect(self.dosya_sec)
        klasor.clicked.connect(self.klasoru_ac)
        s2.addWidget(ac)
        s2.addWidget(klasor)
        ak.addLayout(s2)
        self.dosya_yazi = QLabel("Açık dosya yok")
        self.dosya_yazi.setWordWrap(True)
        self.okuma_cubugu = QProgressBar()
        self.okuma_cubugu.setVisible(False)
        ak.addWidget(self.dosya_yazi)
        ak.addWidget(self.okuma_cubugu)
        self.hazir_secici = QComboBox()
        self.hazir_secici.addItem("— Hazır grafik seç —")
        for baslik, _, _ in HAZIR_GRAFIKLER:
            self.hazir_secici.addItem(baslik)
        self.hazir_secici.currentIndexChanged.connect(self.hazir_ciz)
        ak.addWidget(self.hazir_secici)
        self.aciklama = QLabel("")
        self.aciklama.setWordWrap(True)
        self.aciklama.setStyleSheet("color:#1565c0;")
        ak.addWidget(self.aciklama)
        sd.addWidget(ac_kutu)

        alan_kutu = QGroupBox("Tüm mesajlar (işaretle → çiz)")
        alk = QVBoxLayout(alan_kutu)
        self.agac = QTreeWidget()
        self.agac.setHeaderHidden(True)
        self.agac.itemChanged.connect(self.agac_degisti)
        alk.addWidget(self.agac)
        temizle = QPushButton("Grafiği Temizle")
        temizle.clicked.connect(self.temizle)
        alk.addWidget(temizle)
        sd.addWidget(alan_kutu, stretch=1)
        bolucu.addWidget(sol)

        self.sag_sekmeler = QTabWidget()
        if GRAFIK_VAR:
            self.grafik = pg.PlotWidget(background="w")
            self.grafik.showGrid(x=True, y=True, alpha=0.3)
            self.grafik.setLabel("bottom", "Zaman (s)")
            self.grafik.addLegend()
            self.grafik.getAxis("left").enableAutoSIPrefix(False)
            self.rota = pg.PlotWidget(background="w")
            self.rota.showGrid(x=True, y=True, alpha=0.3)
            self.rota.setAspectLocked(True)
            self.rota.setLabel("bottom", "Doğu (m)")
            self.rota.setLabel("left", "Kuzey (m)")
            self.sag_sekmeler.addTab(self.grafik, "Grafik")
            self.sag_sekmeler.addTab(self.rota, "Rota (GPS)")
        else:
            self.sag_sekmeler.addTab(QLabel("Grafik için: python -m pip install pyqtgraph"), "Grafik")
        self.olay_tablosu = QTableWidget(0, 3)
        self.olay_tablosu.setHorizontalHeaderLabels(["Zaman (s)", "Tür", "Açıklama"])
        self.olay_tablosu.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.olay_tablosu.verticalHeader().setVisible(False)
        self.olay_tablosu.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.sag_sekmeler.addTab(self.olay_tablosu, "Olaylar / Mesajlar")
        bolucu.addWidget(self.sag_sekmeler)
        bolucu.setSizes([360, 1000])

        self.cizilenler = {}
        self.mod_cizgileri = []

    def liste_iste(self):
        self.tablo.setRowCount(0)
        if self.komut_gonder("LOG_LISTE"):
            self.indirme_yazi.setText("Liste isteniyor...")

    def mesaj_al(self, m):
        if m["mavpackettype"] != "LOG_ENTRY" or m["num_logs"] == 0:
            if m["mavpackettype"] == "LOG_ENTRY":
                self.indirme_yazi.setText("Pixhawk'ta log yok.")
            return
        for satir in range(self.tablo.rowCount()):
            if self.tablo.item(satir, 0).data(Qt.UserRole) == m["id"]:
                return
        satir = self.tablo.rowCount()
        self.tablo.insertRow(satir)
        tarih = (datetime.fromtimestamp(m["time_utc"]).strftime("%d.%m.%Y %H:%M")
                 if m["time_utc"] > 0 else "—")
        no = QTableWidgetItem(str(m["id"]))
        no.setData(Qt.UserRole, m["id"])
        no.setData(Qt.UserRole + 1, m["size"])
        no.setData(Qt.UserRole + 2, m["time_utc"])
        self.tablo.setItem(satir, 0, no)
        self.tablo.setItem(satir, 1, QTableWidgetItem(tarih))
        self.tablo.setItem(satir, 2, QTableWidgetItem(f"{m['size'] / 1024:.0f} KB"))
        self.indirme_yazi.setText(f"{m['num_logs']} log bulundu.")

    def indir(self):
        satir = self.tablo.currentRow()
        if satir < 0:
            QMessageBox.information(self, "Log indir", "Önce listeden bir log seç.")
            return
        hucre = self.tablo.item(satir, 0)
        log_id, boyut, zaman = hucre.data(Qt.UserRole), hucre.data(Qt.UserRole + 1), hucre.data(Qt.UserRole + 2)
        os.makedirs(LOG_KLASORU, exist_ok=True)
        tarih = datetime.fromtimestamp(zaman).strftime("%Y%m%d_%H%M%S") if zaman > 0 else "tarihsiz"
        yol = os.path.join(LOG_KLASORU, f"log{log_id}_{tarih}.bin")
        if self.komut_gonder("LOG_INDIR", (log_id, boyut, yol)):
            self.indirilen_id = log_id
            self.indirme_cubugu.setValue(0)
            self.indirme_baslangic = time.time()
            self.indirme_yazi.setText(f"Log {log_id} indiriliyor...")

    def iptal(self):
        if self.indirilen_id is not None:
            self.komut_gonder("LOG_IPTAL")
            self.indirilen_id = None
            self.indirme_yazi.setText("İndirme iptal edildi.")

    def indirme_ilerleme(self, alinan, toplam):
        self.indirme_cubugu.setValue(int(100 * alinan / max(1, toplam)))
        gecen = max(0.1, time.time() - self.indirme_baslangic)
        hiz = alinan / gecen / 1024
        kalan = (toplam - alinan) / max(1, alinan / gecen)
        self.indirme_yazi.setText(f"{alinan / 1024:.0f} / {toplam / 1024:.0f} KB  •  "
                                  f"{hiz:.1f} KB/s  •  kalan ~{kalan:.0f} s")

    def indirme_bitti(self, yol):
        self.indirilen_id = None
        self.indirme_cubugu.setValue(100)
        self.indirme_yazi.setText(f"İndirildi: {os.path.basename(yol)}")
        self.log(f"Log indirildi → {yol}")
        self.dosya_ac(yol)

    def dosya_sec(self):
        os.makedirs(LOG_KLASORU, exist_ok=True)
        yol, _ = QFileDialog.getOpenFileName(self, "Log dosyası seç", LOG_KLASORU,
                                             "DataFlash log (*.bin *.BIN)")
        if yol:
            self.dosya_ac(yol)

    def dosya_ac(self, yol):
        self.dosya_yazi.setText(f"Okunuyor: {os.path.basename(yol)}")
        self.okuma_cubugu.setVisible(True)
        self.okuma_cubugu.setValue(0)
        self.acilan_yol = yol
        self.okuyucu = LogOkuyucu(yol)
        self.okuyucu.ilerleme.connect(self.okuma_cubugu.setValue)
        self.okuyucu.bitti.connect(self.okuma_bitti)
        self.okuyucu.start()

    def okuma_bitti(self, veriler, olaylar, hata):
        self.okuma_cubugu.setVisible(False)
        if hata or not veriler:
            self.dosya_yazi.setText(f"Okunamadı: {hata or 'dosyada veri yok'}")
            return
        self.veriler = veriler
        sure = max((k["_t"][-1] for k in veriler.values() if k["_t"]), default=0)
        self.dosya_yazi.setText(f"<b>{os.path.basename(self.acilan_yol)}</b><br>"
                                f"{len(veriler)} mesaj türü, {sure / 60:.1f} dk")
        self.agac.blockSignals(True)
        self.agac.clear()
        for anahtar in sorted(veriler):
            ust = QTreeWidgetItem([f"{anahtar}  ({len(veriler[anahtar]['_t'])})"])
            for alan in veriler[anahtar]:
                if alan == "_t":
                    continue
                cocuk = QTreeWidgetItem([alan])
                cocuk.setFlags(cocuk.flags() | Qt.ItemIsUserCheckable)
                cocuk.setCheckState(0, Qt.Unchecked)
                cocuk.setData(0, Qt.UserRole, (anahtar, alan))
                ust.addChild(cocuk)
            self.agac.addTopLevelItem(ust)
        self.agac.blockSignals(False)
        self.olaylar = olaylar
        self.olay_tablosu.setRowCount(len(olaylar))
        for i, (t, tur, metin) in enumerate(olaylar):
            self.olay_tablosu.setItem(i, 0, QTableWidgetItem(f"{t:.1f}"))
            self.olay_tablosu.setItem(i, 1, QTableWidgetItem(tur))
            self.olay_tablosu.setItem(i, 2, QTableWidgetItem(metin))
        self.temizle()
        self.rota_ciz()
        self.hazir_secici.setCurrentIndex(1)

    def temizle(self):
        if not GRAFIK_VAR:
            return
        self.grafik.clear()
        self.cizilenler = {}
        self.agac.blockSignals(True)
        for i in range(self.agac.topLevelItemCount()):
            ust = self.agac.topLevelItem(i)
            for j in range(ust.childCount()):
                ust.child(j).setCheckState(0, Qt.Unchecked)
        self.agac.blockSignals(False)
        self.mod_cizgilerini_ekle()

    def mod_cizgilerini_ekle(self):
        for t, tur, metin in getattr(self, "olaylar", []):
            if tur == "MOD":
                cizgi = pg.InfiniteLine(pos=t, angle=90, movable=False,
                                        pen=pg.mkPen("#9e9e9e", style=Qt.DashLine),
                                        label=metin, labelOpts={"position": 0.95, "color": "#616161"})
                self.grafik.addItem(cizgi)

    def egri_ekle(self, anahtar, alan):
        if not GRAFIK_VAR or (anahtar, alan) in self.cizilenler:
            return
        kayit = self.veriler.get(anahtar, {})
        if alan not in kayit:
            return
        renk = self.RENKLER[len(self.cizilenler) % len(self.RENKLER)]
        egri = self.grafik.plot(kayit["_t"], kayit[alan], pen=pg.mkPen(renk, width=1.5),
                                name=f"{anahtar}.{alan}")
        self.cizilenler[(anahtar, alan)] = egri

    def egri_sil(self, anahtar, alan):
        egri = self.cizilenler.pop((anahtar, alan), None)
        if egri is not None:
            self.grafik.removeItem(egri)

    def agac_degisti(self, oge, sutun):
        veri = oge.data(0, Qt.UserRole)
        if not veri:
            return
        if oge.checkState(0) == Qt.Checked:
            self.egri_ekle(*veri)
        else:
            self.egri_sil(*veri)
        self.sag_sekmeler.setCurrentIndex(0)

    def hazir_ciz(self, i):
        if i <= 0 or not self.veriler:
            return
        baslik, alanlar, aciklama = HAZIR_GRAFIKLER[i - 1]
        self.temizle()
        eksik = []
        for mesaj, alan in alanlar:
            anahtar = anahtar_bul(self.veriler, mesaj)
            if anahtar and alan in self.veriler[anahtar]:
                self.egri_ekle(anahtar, alan)
            else:
                eksik.append(f"{mesaj}.{alan}")
        self.aciklama.setText(aciklama + (f"\nBu logda yok: {', '.join(eksik)}" if eksik else ""))
        self.sag_sekmeler.setCurrentIndex(0)

    def rota_ciz(self):
        if not GRAFIK_VAR:
            return
        self.rota.clear()
        anahtar = anahtar_bul(self.veriler, "GPS")
        if not anahtar or "Lat" not in self.veriler[anahtar]:
            return
        g = self.veriler[anahtar]
        noktalar = [(la, lo) for la, lo, d in zip(g["Lat"], g["Lng"], g.get("Status", [3] * len(g["Lat"])))
                    if d >= 3 and la != 0]
        if not noktalar:
            return
        la0, lo0 = noktalar[0]
        k = 111320.0
        x = [(lo - lo0) * k * math.cos(math.radians(la0)) for la, lo in noktalar]
        y = [(la - la0) * k for la, lo in noktalar]
        self.rota.plot(x, y, pen=pg.mkPen("#1565c0", width=2))
        self.rota.plot([x[0]], [y[0]], symbol="o", symbolBrush="#2e7d32", symbolSize=12, pen=None)
        self.rota.plot([x[-1]], [y[-1]], symbol="s", symbolBrush="#c62828", symbolSize=12, pen=None)

    def klasoru_ac(self):
        klasor_ac(LOG_KLASORU)


class MavlinkOkuyucu(QThread):
    veri_geldi = pyqtSignal(dict)
    tum_veri = pyqtSignal(int, int, dict)          # sysid, araç tipi, veri
    arac_bulundu = pyqtSignal(int, int)
    ham_mesaj = pyqtSignal(dict)
    log_ilerleme = pyqtSignal(int, int)
    log_bitti = pyqtSignal(str)
    mesaj_geldi = pyqtSignal(str)
    baglanti_durumu = pyqtSignal(bool)

    def __init__(self, adres, baud):
        super().__init__()
        self.adres = adres
        self.baud = baud
        self.calisiyor = True
        self.araclar = {}              # sysid -> {veri, tip, comp, hb}
        self.secili = None
        self.bos = bos_veri()
        self.baglanti = None
        self.komut_kuyrugu = queue.Queue()
        self.kalkis_hedefi = None
        self.kalkis_baslangic = 0
        self.git_hedefi = None
        self.indirme = None
        self.git_baslangic = 0

    @property
    def veri(self):
        a = self.araclar.get(self.secili)
        return a["veri"] if a else self.bos

    def arac_sec(self, sysid):
        a = self.araclar.get(sysid)
        if a is None or sysid == self.secili:
            return
        if self.indirme is not None:
            self.mesaj_geldi.emit("Log indirilirken araç değiştirilemez.")
            return
        self.secili = sysid
        self.kalkis_hedefi = self.git_hedefi = None
        self.baglanti.target_system, self.baglanti.target_component = sysid, a["comp"]

    def baglanti_ac(self):
        ilk_deneme = True
        while self.calisiyor:
            try:
                self.baglanti = mavutil.mavlink_connection(self.adres, baud=self.baud)
                self.mesaj_geldi.emit(f"{self.adres} açıldı ({self.baud} baud), HEARTBEAT bekleniyor...")
                return True
            except Exception as hata:
                if ilk_deneme:
                    self.mesaj_geldi.emit(f"{self.adres} açılamadı: {hata}. Tekrar deneniyor...")
                    ilk_deneme = False
                for _ in range(20):
                    if not self.calisiyor:
                        return False
                    time.sleep(0.1)
        return False

    def run(self):
        if not self.baglanti_ac():
            return

        son_heartbeat = 0
        son_gonderim = 0
        son_ev_istegi = 0
        son_kayip_olcum = time.time()
        bagli_mi = False

        while self.calisiyor:
            try:
                msg = self.baglanti.recv_match(blocking=True, timeout=0.1)
            except Exception as hata:
                self.mesaj_geldi.emit(f"Bağlantı hatası: {hata}. Yeniden bağlanılıyor...")
                if bagli_mi:
                    bagli_mi = False
                    self.baglanti_durumu.emit(False)
                try:
                    self.baglanti.close()
                except Exception:
                    pass
                if not self.baglanti_ac():
                    return
                continue
            simdi = time.time()

            if msg is not None:
                tip = msg.get_type()
                sid = msg.get_srcSystem()

                if (tip == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS and
                        msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID):
                    if sid not in self.araclar:
                        self.araclar[sid] = {"veri": bos_veri(), "tip": msg.type, "hb": simdi,
                                             "comp": msg.get_srcComponent(), "ev_istek": 0}
                        self.mesaj_geldi.emit(f"Araç bulundu: {arac_adi(sid, msg.type)}")
                        self.arac_bulundu.emit(sid, msg.type)
                        self.baglanti.mav.request_data_stream_send(
                            sid, msg.get_srcComponent(), mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
                        if self.secili is None:
                            self.arac_sec(sid)
                    arac = self.araclar[sid]
                    if simdi - arac["hb"] > 5:      # yeniden gelen araca akışı tekrar iste
                        self.baglanti.mav.request_data_stream_send(
                            sid, arac["comp"], mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
                    arac["hb"] = simdi
                    son_heartbeat = simdi
                    if not bagli_mi:
                        bagli_mi = True
                        self.baglanti_durumu.emit(True)
                    arac["veri"]["mod"] = mavutil.mode_string_v10(msg)
                    armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    arac["veri"]["arm"] = "ARMED" if armed else "DISARMED"

                arac = self.araclar.get(sid)
                if arac is not None and msg.get_srcComponent() == arac["comp"]:
                    sira = msg.get_seq()
                    if arac.get("sira") is not None:
                        arac["paket"] = arac.get("paket", 0) + 1
                        arac["eksik"] = arac.get("eksik", 0) + (sira - arac["sira"] - 1) % 256
                    arac["sira"] = sira
                if arac is None or tip == "HEARTBEAT":
                    v = None
                else:
                    v = arac["veri"]
                secili_mi = sid == self.secili
                if v is None:
                    pass

                elif tip == "GLOBAL_POSITION_INT":
# gps fix yokken 0,0 geliyor
                    if msg.lat == 0 and msg.lon == 0:
                        v["enlem"] = v["boylam"] = None
                    else:
                        v["enlem"] = msg.lat / 1e7
                        v["boylam"] = msg.lon / 1e7
# mm -> m, vz aşağı yönde pozitif
                    v["irtifa"] = msg.relative_alt / 1000
                    v["dikey_hiz"] = -msg.vz / 100

                elif tip == "VFR_HUD":
                    v["yer_hizi"] = msg.groundspeed
                    v["yonelim"] = msg.heading

                elif tip == "ATTITUDE":
                    v["roll"] = math.degrees(msg.roll)
                    v["pitch"] = math.degrees(msg.pitch)

                elif tip == "GPS_RAW_INT":
                    v["gps_fix"] = msg.fix_type
                    v["uydu"] = msg.satellites_visible

                elif tip == "SYS_STATUS":
# güç modülü yoksa 0 / 65535 geliyor
                    if msg.voltage_battery in (0, 65535):
                        v["voltaj"] = None
                    else:
                        v["voltaj"] = msg.voltage_battery / 1000
                    if msg.current_battery != -1:
                        v["akim"] = msg.current_battery / 100
                    if msg.battery_remaining != -1:
                        v["batarya_yuzde"] = msg.battery_remaining

                elif tip == "HOME_POSITION":
                    v["ev_enlem"] = msg.latitude / 1e7
                    v["ev_boylam"] = msg.longitude / 1e7

                elif tip == "RADIO_STATUS":
# SiK/RFD rssi -> dBm
                    v["rssi"] = msg.rssi / 1.9 - 127
                    v["uzak_rssi"] = msg.remrssi / 1.9 - 127

                elif tip == "STATUSTEXT":
                    self.mesaj_geldi.emit(f"{arac_adi(sid, arac['tip'])}: {msg.text}")

                elif tip == "LOG_DATA" and secili_mi:
                    self.log_parcasi(msg)

                elif tip == "PARAM_VALUE" and secili_mi and not msg.param_id.startswith("STAT_"):
                    self.mesaj_geldi.emit(
                        f"Parametre ← {msg.param_id} = {msg.param_value:g}")

                elif tip == "COMMAND_ACK":
                    if msg.command != mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
                        isim = KOMUT_ISIMLERI.get(msg.command, f"Komut {msg.command}")
                        sonuc = SONUC_ACIKLAMA.get(msg.result, f"sonuç {msg.result}")
                        self.mesaj_geldi.emit(f"Cevap ← [{arac_adi(sid, arac['tip'])}] {isim}: {sonuc}")

                if tip in KALIBRASYON_MESAJLARI and secili_mi:
                    self.ham_mesaj.emit(msg.to_dict())

            while bagli_mi and not self.komut_kuyrugu.empty():
                ad, deger = self.komut_kuyrugu.get()
                try:
                    self.komutu_isle(ad, deger)
                except Exception as hata:
                    self.mesaj_geldi.emit(f"{ad} gönderilemedi: {hata}")

            if self.indirme is not None:
                self.indirme_kontrol(simdi)

            if simdi - son_kayip_olcum > 2:
                # Araç başına: pymavlink toplamı, otopilotun ilettiği öteki istasyonları da sayar
                for arac in self.araclar.values():
                    n, k = arac.get("paket", 0), arac.get("eksik", 0)
                    if n + k > 0:
                        arac["veri"]["paket_kaybi"] = 100 * k / (n + k)
                    arac["paket"] = arac["eksik"] = 0
                son_kayip_olcum = simdi

            if self.git_hedefi is not None:
                if self.veri["mod"] == "GUIDED":
                    enlem, boylam, irtifa = self.git_hedefi
                    self.hedefe_git(enlem, boylam, irtifa)
                    self.mesaj_geldi.emit(
                        f"Gönderildi → HEDEF {enlem:.6f}, {boylam:.6f} @ {irtifa:.0f} m")
                    self.git_hedefi = None
                elif simdi - self.git_baslangic > 5:
                    self.mesaj_geldi.emit("Hedef iptal: İHA GUIDED moduna geçmedi.")
                    self.git_hedefi = None

            if self.kalkis_hedefi is not None:
                if self.veri["mod"] == "GUIDED" and self.veri["arm"] == "ARMED":
                    self.mesaj_geldi.emit(f"Gönderildi → KALKIŞ {self.kalkis_hedefi:.0f} m")
                    self.komut_long(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                    0, 0, 0, 0, 0, 0, self.kalkis_hedefi)
                    self.kalkis_hedefi = None
                elif simdi - self.kalkis_baslangic > 8:
                    self.mesaj_geldi.emit("Kalkış iptal: 8 sn içinde GUIDED+ARMED olunamadı. "
                                          "Mesajlardaki PreArm uyarılarına bak.")
                    self.kalkis_hedefi = None

            if bagli_mi and self.veri["ev_enlem"] is None and simdi - son_ev_istegi > 5:
                son_ev_istegi = simdi
                self.baglanti.mav.command_long_send(
                    self.baglanti.target_system, self.baglanti.target_component,
                    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                    mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)

            # heartbeat 3 sn gelmezse bağlantı koptu say
            if bagli_mi and simdi - son_heartbeat > 3:
                bagli_mi = False
                self.baglanti_durumu.emit(False)
                self.mesaj_geldi.emit("UYARI: 3 sn'dir HEARTBEAT yok, bağlantı koptu!")

            if bagli_mi and simdi - son_gonderim > 0.1:
                son_gonderim = simdi
                for sid, arac in list(self.araclar.items()):
                    if simdi - arac["hb"] < 5:
                        self.tum_veri.emit(sid, arac["tip"], dict(arac["veri"]))
                if simdi - self.araclar[self.secili]["hb"] < 5:
                    self.veri_geldi.emit(dict(self.veri))

        self.baglanti.close()

    def durdur(self):
        self.calisiyor = False

    def komut_ekle(self, ad, deger=None):
        self.komut_kuyrugu.put((ad, deger))

    def komut_long(self, komut, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.baglanti.mav.command_long_send(
            self.baglanti.target_system, self.baglanti.target_component,
            komut, 0, p1, p2, p3, p4, p5, p6, p7)

    def mod_ayarla(self, mod_adi, sysid=None):
        sysid = sysid or self.secili
        a = self.araclar[sysid]
        modlar = ROVER_MODLARI if a["tip"] in ROVER_TIPLERI else COPTER_MODLARI
        if mod_adi not in modlar:
            self.mesaj_geldi.emit(f"{arac_adi(sysid, a['tip'])}: {mod_adi} modu yok")
            return
        self.baglanti.mav.command_long_send(
            sysid, a["comp"], mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, modlar[mod_adi], 0, 0, 0, 0, 0)

    def hedefe_git(self, enlem, boylam, irtifa):
        self.baglanti.mav.set_position_target_global_int_send(
            0, self.baglanti.target_system, self.baglanti.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
# sadece konum, hız/ivme/yaw yok sayılır
            0b110111111000,
            int(enlem * 1e7), int(boylam * 1e7), irtifa,
            0, 0, 0,
            0, 0, 0,
            0, 0)

    def log_parcasi(self, msg):
        d = self.indirme
        if d is None or msg.id != d["id"]:
            return
        d["son"] = time.time()
        if msg.count == 0:
            if d["boyut"] == 0:
                d["boyut"] = msg.ofs
            self.indirme_bitir()
            return
        bitis = msg.ofs + msg.count
        if bitis > len(d["tampon"]):
            d["tampon"].extend(bytes(bitis - len(d["tampon"])))
        d["tampon"][msg.ofs:bitis] = bytes(msg.data[:msg.count])
        d["alinan"].add(msg.ofs // LOG_PARCA)
        alinan_bayt = min(len(d["alinan"]) * LOG_PARCA, d["boyut"] or bitis)
        if time.time() - d["son_bildirim"] > 0.2:
            d["son_bildirim"] = time.time()
            self.log_ilerleme.emit(alinan_bayt, d["boyut"] or bitis)
        if d["boyut"] and len(d["alinan"]) >= math.ceil(d["boyut"] / LOG_PARCA):
            self.indirme_bitir()

    def indirme_kontrol(self, simdi):
        d = self.indirme
        if simdi - d["son"] < 0.7:
            return
        toplam = math.ceil(d["boyut"] / LOG_PARCA) if d["boyut"] else max(d["alinan"], default=-1) + 2
        araliklar = []
        i = 0
        while i < toplam and len(araliklar) < 50:
            if i in d["alinan"]:
                i += 1
                continue
            bas = i
            while i < toplam and i not in d["alinan"] and i - bas < 200:
                i += 1
            araliklar.append((bas, i - bas))
        if not araliklar and d["boyut"]:
            self.indirme_bitir()
            return
        for bas, adet in araliklar:
            self.baglanti.mav.log_request_data_send(
                self.baglanti.target_system, self.baglanti.target_component,
                d["id"], bas * LOG_PARCA, adet * LOG_PARCA)
        d["son"] = simdi

    def indirme_bitir(self):
        d = self.indirme
        self.indirme = None
        self.baglanti.mav.log_request_end_send(
            self.baglanti.target_system, self.baglanti.target_component)
        veri = bytes(d["tampon"][:d["boyut"]] if d["boyut"] else d["tampon"])
        with open(d["yol"], "wb") as f:
            f.write(veri)
        self.log_ilerleme.emit(len(veri), len(veri))
        self.log_bitti.emit(d["yol"])

    def komutu_isle(self, ad, deger):
        if ad == "SEC":
            self.arac_sec(deger)
        elif ad == "MOD_ARAC":
            self.mesaj_geldi.emit(f"Gönderildi → araç {deger[0]} MOD {deger[1]}")
            self.mod_ayarla(deger[1], deger[0])
        elif ad == "ARM":
            self.mesaj_geldi.emit("Gönderildi → ARM")
            self.komut_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        elif ad == "DISARM":
            self.mesaj_geldi.emit("Gönderildi → DISARM")
            self.komut_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        elif ad == "MOD":
            self.mesaj_geldi.emit(f"Gönderildi → MOD {deger}")
            self.mod_ayarla(deger)
        elif ad == "LOG_LISTE":
            self.baglanti.mav.log_request_list_send(
                self.baglanti.target_system, self.baglanti.target_component, 0, 0xFFFF)
        elif ad == "LOG_INDIR":
            log_id, boyut, yol = deger
            self.indirme = {"id": log_id, "boyut": boyut, "yol": yol,
                            "tampon": bytearray(boyut), "alinan": set(),
                            "son": time.time(), "son_bildirim": 0}
            self.mesaj_geldi.emit(f"Log {log_id} indirme başladı ({boyut / 1024:.0f} KB)")
            self.baglanti.mav.log_request_data_send(
                self.baglanti.target_system, self.baglanti.target_component,
# tüm dosyayı iste
                log_id, 0, 0xFFFFFFFF)
        elif ad == "LOG_IPTAL":
            self.indirme = None
            self.baglanti.mav.log_request_end_send(
                self.baglanti.target_system, self.baglanti.target_component)
        elif ad == "ACIL_DURDUR":
            self.mesaj_geldi.emit("Gönderildi → ⛔ ACİL DURDUR (force disarm)")
# 21196: havadayken de zorla disarm
            self.komut_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
        elif ad == "KAL_IVME":
            self.mesaj_geldi.emit("Gönderildi → İvmeölçer kalibrasyonu başlat")
# param5: 1 = ivmeölçer, 2 = seviye
            self.komut_long(mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 0, 1)
        elif ad == "KAL_IVME_POZ":
            self.komut_long(mavutil.mavlink.MAV_CMD_ACCELCAL_VEHICLE_POS, deger)
        elif ad == "KAL_SEVIYE":
            self.mesaj_geldi.emit("Gönderildi → Seviye kalibrasyonu")
            self.komut_long(mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 0, 2)
        elif ad == "KAL_PUSULA":
            self.mesaj_geldi.emit("Gönderildi → Pusula kalibrasyonu başlat")
# tüm pusulalar, hata olursa tekrar dene, otomatik kaydet
            self.komut_long(mavutil.mavlink.MAV_CMD_DO_START_MAG_CAL, 0, 1, 1, 0, 0)
        elif ad == "KAL_PUSULA_IPTAL":
            self.komut_long(mavutil.mavlink.MAV_CMD_DO_CANCEL_MAG_CAL)
        elif ad == "YENIDEN_BASLAT":
            self.mesaj_geldi.emit("Gönderildi → Pixhawk yeniden başlat")
            self.komut_long(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
        elif ad == "RC_AKIS":
            self.baglanti.mav.request_data_stream_send(
                self.baglanti.target_system, self.baglanti.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, deger, 1)
        elif ad == "PARAM_YAZ":
            isim, sayi = deger
            self.baglanti.mav.param_set_send(
                self.baglanti.target_system, self.baglanti.target_component,
                isim.encode(), float(sayi), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        elif ad == "GIT":
            if self.veri["mod"] != "GUIDED":
                self.mesaj_geldi.emit("Gönderildi → MOD GUIDED (hedefe gitmek için)")
                self.mod_ayarla("GUIDED")
            self.git_hedefi = deger
            self.git_baslangic = time.time()
        elif ad == "KALKIS":
            if self.veri["mod"] != "GUIDED":
                self.mesaj_geldi.emit("Gönderildi → MOD GUIDED (kalkış için)")
                self.mod_ayarla("GUIDED")
            if self.veri["arm"] != "ARMED":
                self.mesaj_geldi.emit("Gönderildi → ARM (kalkış için)")
                self.komut_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.kalkis_hedefi = deger
            self.kalkis_baslangic = time.time()


class YerIstasyonu(QMainWindow):

    def __init__(self, ayarlar):
        super().__init__()
        self.setWindowTitle(f"{PROGRAM_ADI} (LGC) — v{SURUM}")
        self.setWindowIcon(QIcon(logo_ciz(64)))
        self.resize(1400, 860)

        self.bagli = False
        self.okuyucu = None
        self.okuyucu_bagli = False
        self.son_veri = bos_veri()
        self.kaydedici = UcusKaydedici()
        self.ayarlar = ayarlar
        self.bat_uyarildi = False
        self.bat_eylem_yapildi = False
        self.arac_tipleri = {}         # sysid -> tip
        self.secili_arac = None

        self.zaman = 0.0
        self.batarya = 100.0

        merkez = QWidget()
        ana_duzen = QVBoxLayout(merkez)
        ana_duzen.addWidget(self.baglanti_paneli_olustur())
        self.sekmeler = QTabWidget()
        ucus_sayfasi = QWidget()
        orta = QHBoxLayout(ucus_sayfasi)
        sol = QVBoxLayout()
        self.ufuk = YapayUfuk()
        sol.addWidget(self.ufuk)
        sol.addWidget(self.telemetri_paneli_olustur())
        orta.addLayout(sol, stretch=0)

        harita_kutu = QGroupBox("Harita")
        harita_duzen = QVBoxLayout(harita_kutu)
        self.harita = Harita()
        self.harita.hedef_secildi.connect(self.buraya_uc)
        harita_duzen.addWidget(self.harita)
        orta.addWidget(harita_kutu, stretch=1)

        komut = self.komut_paneli_olustur()
        komut.setFixedWidth(220)
        orta.addWidget(komut)

        self.grafik_sayfasi = GrafikSayfasi()
        self.gorev_sayfasi = GorevSekmesi(self.log)
        if self.gorev_sayfasi.kopru:
            self.ucus_kamera = KameraKutusu(getattr(self.harita, "web", self.harita), self.gorev_sayfasi.kopru, "sol_alt")
        self.sekmeler.addTab(self.gorev_sayfasi, "🗺  Görev")
        self.sekmeler.addTab(ucus_sayfasi, "✈  Uçuş")
        self.sekmeler.addTab(self.grafik_sayfasi, "📈  Grafikler")
        self.kalibrasyon_sayfasi = KalibrasyonSayfasi(
            self.ham_komut_gonder, self.log, lambda: self.son_veri)
        self.sekmeler.addTab(self.kalibrasyon_sayfasi, "🧭  Kalibrasyon")
        self.log_sayfasi = LogSayfasi(self.ham_komut_gonder, self.log)
        self.sekmeler.addTab(self.log_sayfasi, "📂  Loglar")
        self.ayarlar_sayfasi = AyarlarSayfasi(self.ayarlar)
        self.sekmeler.addTab(self.ayarlar_sayfasi, "⚙  Ayarlar")
        ana_duzen.addWidget(self.sekmeler, stretch=1)
        ana_duzen.addWidget(self.log_paneli_olustur())
        if getattr(self, "bekleyen_loglar", None):
            self.log("Program başlatıldı")
        self.setCentralWidget(merkez)
        self.statusBar().showMessage("Bağlı değil")
        self.kayit_etiketi = QLabel("Kayıt: kapalı")
        self.statusBar().addPermanentWidget(self.kayit_etiketi)

        self.zamanlayici = QTimer()
        self.zamanlayici.timeout.connect(self.sahte_veri_uret)

    def baglanti_paneli_olustur(self):
        kutu = QGroupBox("Bağlantı")
        duzen = QHBoxLayout(kutu)

        self.baglanti_tipi = QComboBox()
        self.baglanti_tipi.addItems(["Seri Port (USB / Telemetri)", "TCP (SITL)", "UDP",
                                     "Sahte Veri (Demo)"])

        self.port_secici = QComboBox()
        self.port_secici.setMinimumWidth(260)
        self.port_secici.setEditable(True)
        self.port_secici.currentIndexChanged.connect(self.port_degisti)
        self.yenile_butonu = QPushButton("⟳")
        self.yenile_butonu.setToolTip("Portları yeniden tara")
        self.yenile_butonu.setFixedWidth(32)
        self.yenile_butonu.clicked.connect(self.portlari_yenile)

        self.adres = QLineEdit("tcp:127.0.0.1:5762")
        self.baud = QComboBox()
        self.baud.addItems(["57600", "115200", "921600"])

        self.baglan_butonu = QPushButton("Bağlan")
        self.baglan_butonu.setMinimumWidth(130)
        self.baglan_butonu.clicked.connect(self.baglan_kes)

        self.durum_isigi = QLabel("●")
        self.durum_isigi.setStyleSheet("color: red; font-size: 20px;")

        self.port_etiketi = QLabel("Port:")
        self.adres_etiketi = QLabel("Adres:")
        self.baud_etiketi = QLabel("Baud:")
        duzen.addWidget(QLabel("Tip:"))
        duzen.addWidget(self.baglanti_tipi)
        duzen.addWidget(self.port_etiketi)
        duzen.addWidget(self.port_secici)
        duzen.addWidget(self.yenile_butonu)
        duzen.addWidget(self.adres_etiketi)
        duzen.addWidget(self.adres, stretch=1)
        duzen.addWidget(self.baud_etiketi)
        duzen.addWidget(self.baud)
        duzen.addStretch()

        self.portlari_yenile()
        self.baglanti_tipi.currentTextChanged.connect(self.tip_degisti)
        self.baglanti_tipi.setCurrentText(
            self.ayarlar.value("baglanti/tip", "Seri Port (USB / Telemetri)"))
        self.tip_degisti(self.baglanti_tipi.currentText())
        son_port = self.ayarlar.value("baglanti/port", "")
        if son_port:
            i = self.port_secici.findData(son_port)
            if i >= 0:
                self.port_secici.setCurrentIndex(i)
            else:
                self.port_secici.setEditText(son_port)
        self.baud.setCurrentText(self.ayarlar.value("baglanti/baud", "57600"))
        self.arac_secici = QComboBox()
        self.arac_secici.setMinimumWidth(150)
        self.arac_secici.setEnabled(False)
        self.arac_secici.currentIndexChanged.connect(self.arac_degisti)
        duzen.addWidget(QLabel("Araç:"))
        duzen.addWidget(self.arac_secici)
        duzen.addWidget(self.baglan_butonu)
        duzen.addWidget(self.durum_isigi)
        return kutu

    def arac_bulundu(self, sysid, tip):
        self.arac_tipleri[sysid] = tip
        if self.arac_secici.findData(sysid) < 0:
            self.arac_secici.addItem(arac_adi(sysid, tip), sysid)
        self.arac_secici.setEnabled(self.arac_secici.count() > 1)

    def arac_degisti(self, i):
        sysid = self.arac_secici.itemData(i)
        if sysid is None:
            return
        self.secili_arac = sysid
        if self.okuyucu:
            self.okuyucu.komut_ekle("SEC", sysid)
        rover = self.secili_rover_mi()
        self.mod_secici.clear()
        self.mod_secici.addItems(list(ROVER_MODLARI if rover else COPTER_MODLARI))
        self.kalkis_irtifasi.setEnabled(not rover)
        self.komutlari_etkinlestir(self.okuyucu_bagli)
        self.log(f"Seçili araç: {self.arac_secici.currentText()}")

    def secili_rover_mi(self):
        return self.arac_tipleri.get(self.secili_arac) in ROVER_TIPLERI

    def kayit_araci(self):
        """Kayıt ve batarya koruması dron içindir (yoksa ilk araç)."""
        for sysid, tip in sorted(self.arac_tipleri.items()):
            if tip not in ROVER_TIPLERI:
                return sysid
        return min(self.arac_tipleri, default=None)

    def tum_veri_al(self, sysid, tip, v):
        self.harita.guncelle(sysid, tip, v, sysid == self.secili_arac)
        if sysid == self.kayit_araci():
            self.kayit_ve_batarya(v)

    def telemetri_paneli_olustur(self):
        kutu = QGroupBox("Telemetri")
        izgara = QGridLayout(kutu)
        alanlar = [
            ("mod", "Uçuş Modu"), ("arm", "Arm Durumu"),
            ("irtifa", "İrtifa (m)"), ("yer_hizi", "Yer Hızı (m/s)"),
            ("dikey_hiz", "Dikey Hız (m/s)"), ("yonelim", "Yönelim (°)"),
            ("roll", "Roll (°)"), ("pitch", "Pitch (°)"),
            ("gps", "GPS Fix / Uydu"), ("konum", "Enlem, Boylam"),
            ("voltaj", "Batarya (V)"), ("akim", "Akım (A)"),
            ("ev_uzaklik", "Eve Uzaklık (m)"),
            ("link", "Link (kayıp / sinyal)"),
        ]
        self.deger_etiketleri = {}
        for i, (anahtar, isim) in enumerate(alanlar):
            satir, sutun = i, 0
            deger = QLabel("—")
            deger.setStyleSheet("font-size: 14px; font-weight: bold;")
            izgara.addWidget(QLabel(isim + ":"), satir, sutun)
            izgara.addWidget(deger, satir, sutun + 1)
            self.deger_etiketleri[anahtar] = deger

        self.batarya_cubugu = QProgressBar()
        self.batarya_cubugu.setFormat("Batarya %p%")
        izgara.addWidget(self.batarya_cubugu, len(alanlar), 0, 1, 2)
        return kutu

    def komut_paneli_olustur(self):
        kutu = QGroupBox("Komutlar")
        duzen = QVBoxLayout(kutu)
        self.arm_butonu = QPushButton("ARM")
        self.disarm_butonu = QPushButton("DISARM")
        self.mod_secici = QComboBox()
        self.mod_secici.addItems(list(COPTER_MODLARI.keys()))
        self.mod_butonu = QPushButton("Modu Ayarla")
        self.kalkis_irtifasi = QDoubleSpinBox()
        self.kalkis_irtifasi.setRange(1, 100)
        self.kalkis_irtifasi.setValue(10)
        self.kalkis_irtifasi.setSuffix(" m")
        self.kalkis_butonu = QPushButton("KALKIŞ")
        self.inis_butonu = QPushButton("İNİŞ (LAND)")
        self.rtl_butonu = QPushButton("EVE DÖN (RTL)")

        self.kalkis_butonu.setStyleSheet("background:#2e7d32; color:white; font-weight:bold;")
        self.inis_butonu.setStyleSheet("background:#ef6c00; color:white; font-weight:bold;")
        self.rtl_butonu.setStyleSheet("background:#1565c0; color:white; font-weight:bold;")
        self.disarm_butonu.setStyleSheet("background:#c62828; color:white; font-weight:bold;")

        self.arm_butonu.clicked.connect(lambda: self.komut_gonder("ARM"))
        self.disarm_butonu.clicked.connect(lambda: self.komut_gonder("DISARM"))
        self.mod_butonu.clicked.connect(
            lambda: self.komut_gonder("MOD", self.mod_secici.currentText()))
        self.kalkis_butonu.clicked.connect(
            lambda: self.komut_gonder("KALKIS", self.kalkis_irtifasi.value()))
        self.inis_butonu.clicked.connect(lambda: self.komut_gonder("MOD", "LAND"))
        self.rtl_butonu.clicked.connect(lambda: self.komut_gonder("MOD", "RTL"))

        for w in [self.arm_butonu, self.disarm_butonu, self.mod_secici, self.mod_butonu,
                  QLabel("Kalkış irtifası:"), self.kalkis_irtifasi, self.kalkis_butonu,
                  self.inis_butonu, self.rtl_butonu]:
            duzen.addWidget(w)
        duzen.addStretch()

        self.acil_butonu = QPushButton("⛔  ACİL DURDUR")
        self.acil_butonu.setMinimumHeight(44)
        self.acil_butonu.setStyleSheet("background:#212121; color:#ff5252; font-weight:bold;"
                                       " font-size:14px; border:2px solid #ff5252; border-radius:4px;")
        self.acil_butonu.clicked.connect(self.acil_durdur)
        duzen.addWidget(self.acil_butonu)
        self.komutlari_etkinlestir(False)
        return kutu

    def log_paneli_olustur(self):
        kutu = QGroupBox("Mesajlar")
        duzen = QVBoxLayout(kutu)
        self.log_kutusu = QPlainTextEdit()
        self.log_kutusu.setReadOnly(True)
        self.log_kutusu.setMaximumHeight(110)
        duzen.addWidget(self.log_kutusu)
        return kutu

    def log(self, mesaj):
        saat = datetime.now().strftime("%H:%M:%S")
        if not hasattr(self, "log_kutusu"):
            self.bekleyen_loglar = getattr(self, "bekleyen_loglar", []) + [f"[{saat}] {mesaj}"]
            return
        for eski in getattr(self, "bekleyen_loglar", []):
            self.log_kutusu.appendPlainText(eski)
        self.bekleyen_loglar = []
        self.log_kutusu.appendPlainText(f"[{saat}] {mesaj}")

    def komut_gonder(self, ad, deger=None):
        if ad in ("ARM", "KALKIS"):
            yazi = (f"{self.arac_secici.currentText()}: motorlar etkinleşecek." if ad == "ARM"
                    else f"İHA {deger:.0f} m'ye kalkacak.")
            cevap = QMessageBox.question(self, "Onay", yazi + "\nEmin misin?")
            if cevap != QMessageBox.Yes:
                self.log(f"{ad} iptal edildi")
                return

        irtifa = self.son_veri["irtifa"] or 0
        if ad == "MOD" and deger in PILOT_MODLARI and irtifa > 1 and not self.secili_rover_mi():
            cevap = QMessageBox.warning(
                self, "Dikkat: Pilot Modu",
                f"{deger} modunda irtifayı kumandanın gaz çubuğu belirler.\n"
                "Kumanda bağlı değilse (SITL dahil) İHA alçalır"
                + (" veya DÜŞER" if deger in ("STABILIZE", "ACRO") else "") + ".\n\n"
                "Devam edilsin mi?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if cevap != QMessageBox.Yes:
                self.log(f"{deger} modu iptal edildi")
                return

        if self.okuyucu is None:
            self.log(f"(Demo) {ad} {deger or ''} — gerçek İHA'ya gönderilmedi")
            return
        if not self.gorev_onayi():
            return
        self.okuyucu.komut_ekle(ad, deger)

    def gorev_onayi(self):
        """Otomatik görev sürerken elle komut vermeden önce uyar."""
        if not self.gorev_sayfasi.gorev_suruyor():
            return True
        return QMessageBox.warning(
            self, "Görev sürüyor", "Otomatik görev çalışıyor. Elle komut görevle çakışabilir.\n"
            "Görevi durdurmak için Görev sekmesindeki İptal'i kullan.\n\nYine de gönderilsin mi?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No) == QMessageBox.Yes

    def ham_komut_gonder(self, ad, deger=None):
        if self.okuyucu is None or not self.okuyucu_bagli:
            QMessageBox.warning(self, "Bağlantı yok", "Önce Pixhawk'a bağlan.")
            return False
        self.okuyucu.komut_ekle(ad, deger)
        return True

    def acil_durdur(self):
        cevap = QMessageBox.critical(
            self, "ACİL DURDUR",
            f"Araç: {self.arac_secici.currentText()}\n"
            "Motorlar ANINDA duracak.\n\nİHA havadaysa DÜŞER!\n"
            "Sadece gerçek bir acil durumda (kontrolden çıkma, insanlara yaklaşma) kullan.\n\n"
            "Motorlar durdurulsun mu?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if cevap != QMessageBox.Yes:
            return
        if self.okuyucu is None:
            self.log("(Demo) ACİL DURDUR — gerçek İHA'ya gönderilmedi")
            return
        self.okuyucu.komut_ekle("ACIL_DURDUR")

    def buraya_uc(self, enlem, boylam):
        v = self.son_veri
        if self.okuyucu is None:
            self.log("Buraya Uç: önce gerçek bir İHA'ya / SITL'e bağlan")
            return
        rover = self.secili_rover_mi()
        if v["arm"] != "ARMED" or (not rover and (v["irtifa"] or 0) < 1):
            self.log("Buraya Git: önce ARM et." if rover else "Buraya Git: İHA yerde. Önce KALKIŞ yap.")
            return
        if not self.gorev_onayi():
            return

        irtifa = v["irtifa"] or 0
        mesafe = mesafe_hesapla(v["enlem"], v["boylam"], enlem, boylam)
        if mesafe > 300:
            cevap = QMessageBox.question(
                self, "Uzak hedef", f"Hedef {mesafe:.0f} m uzakta. Gidilsin mi?")
            if cevap != QMessageBox.Yes:
                self.log("Buraya Uç iptal edildi")
                return

        self.log(f"Buraya Uç: {mesafe:.0f} m uzaktaki noktaya, {irtifa:.0f} m irtifada")
        self.harita.hedef_goster(enlem, boylam)
        self.okuyucu.komut_ekle("GIT", (enlem, boylam, irtifa))

    def komutlari_etkinlestir(self, aktif):
        for b in [self.arm_butonu, self.disarm_butonu, self.mod_butonu,
                  self.kalkis_butonu, self.inis_butonu, self.rtl_butonu, self.acil_butonu]:
            b.setEnabled(aktif)
        if self.secili_rover_mi():
            for b in (self.kalkis_butonu, self.inis_butonu):
                b.setEnabled(False)

    def tip_degisti(self, tip):
        seri = tip.startswith("Seri")
        for w in (self.port_etiketi, self.port_secici, self.yenile_butonu,
                  self.baud_etiketi, self.baud):
            w.setVisible(seri)
        for w in (self.adres_etiketi, self.adres):
            w.setVisible(tip.startswith("TCP") or tip == "UDP")
        if tip.startswith("TCP"):
            self.adres.setText("tcp:127.0.0.1:5762")
        elif tip == "UDP":
            self.adres.setText("udpin:0.0.0.0:14550")

    def portlari_yenile(self):
        secili = self.port_secici.currentData()
        self.port_secici.blockSignals(True)
        self.port_secici.clear()
        for port, tur, baud in portlari_bul():
            self.port_secici.addItem(f"{port} — {tur}", port)
            self.port_secici.setItemData(self.port_secici.count() - 1, baud, Qt.UserRole + 1)
        self.port_secici.blockSignals(False)
        if not PORT_LISTESI_VAR:
            self.log("Port listesi için: python -m pip install pyserial (şimdilik portu elle yaz: COM21 ya da /dev/ttyUSB0)")
        elif self.port_secici.count() == 0:
            self.log("Hiç COM portu bulunamadı. Pixhawk / telemetri takılı mı?")
        if secili:
            i = self.port_secici.findData(secili)
            if i >= 0:
                self.port_secici.setCurrentIndex(i)

    def port_degisti(self, i):
        oneri = self.port_secici.itemData(i, Qt.UserRole + 1)
        if oneri:
            self.baud.setCurrentText(str(oneri))

    def secili_port(self):
        i = self.port_secici.currentIndex()
        if i >= 0 and self.port_secici.itemText(i) == self.port_secici.currentText():
            return self.port_secici.itemData(i)
        return self.port_secici.currentText().split(" ")[0].strip()

    def isik(self, renk):
        self.durum_isigi.setStyleSheet(f"color: {renk}; font-size: 20px;")

    def baglan_kes(self):
        if not self.bagli:
            self.bagli = True
            self.baglan_butonu.setText("Bağlantıyı Kes")
            self.baglanti_tipi.setEnabled(False)
            for w in (self.port_secici, self.yenile_butonu, self.baud, self.adres):
                w.setEnabled(False)
            self.aktif_adres = "(demo)"
            if self.baglanti_tipi.currentText().startswith("Sahte"):
                self.zaman, self.batarya = 0.0, 100.0
                self.zamanlayici.start(100)
                self.mavlink_durumu(True)
                self.log("Sahte veri modu başladı")
            else:
                self.isik("orange")
                self.statusBar().showMessage("HEARTBEAT bekleniyor...")
                tip = self.baglanti_tipi.currentText()
                adres = self.secili_port() if tip.startswith("Seri") else self.adres.text()
                if not adres:
                    self.log("Port seçilmedi!")
                    self.bagli = False
                    self.baglan_butonu.setText("Bağlan")
                    self.baglanti_tipi.setEnabled(True)
                    for w in (self.port_secici, self.yenile_butonu, self.baud, self.adres):
                        w.setEnabled(True)
                    self.isik("red")
                    return
                self.aktif_adres = adres
                self.ayarlar.setValue("baglanti/tip", tip)
                if tip.startswith("Seri"):
                    self.ayarlar.setValue("baglanti/port", adres)
                    self.ayarlar.setValue("baglanti/baud", self.baud.currentText())
                self.okuyucu = MavlinkOkuyucu(adres, int(self.baud.currentText()))
                self.arac_tipleri.clear()
                self.secili_arac = None
                self.arac_secici.clear()
                self.okuyucu.veri_geldi.connect(self.telemetriyi_goster)
                self.okuyucu.tum_veri.connect(self.tum_veri_al)
                self.okuyucu.arac_bulundu.connect(self.arac_bulundu)
                self.okuyucu.mesaj_geldi.connect(self.log)
                self.okuyucu.baglanti_durumu.connect(self.mavlink_durumu)
                self.okuyucu.ham_mesaj.connect(self.kalibrasyon_sayfasi.mesaj_al)
                self.okuyucu.ham_mesaj.connect(self.log_sayfasi.mesaj_al)
                self.okuyucu.log_ilerleme.connect(self.log_sayfasi.indirme_ilerleme)
                self.okuyucu.log_bitti.connect(self.log_sayfasi.indirme_bitti)
                self.okuyucu.start()
        else:
            self.bagli = False
            self.okuyucu_bagli = False
            self.zamanlayici.stop()
            if self.okuyucu:
                self.okuyucu.durdur()
                self.okuyucu.wait(2000)
                self.okuyucu = None
            self.baglan_butonu.setText("Bağlan")
            self.baglanti_tipi.setEnabled(True)
            for w in (self.port_secici, self.yenile_butonu, self.baud, self.adres):
                w.setEnabled(True)
            self.isik("red")
            self.statusBar().showMessage("Bağlı değil")
            self.komutlari_etkinlestir(False)
            self.kaydi_durdur()
            self.log("Bağlantı kesildi")

    def mavlink_durumu(self, bagli_mi):
        self.okuyucu_bagli = bagli_mi
        if bagli_mi and self.okuyucu is not None:
            self.kalibrasyon_sayfasi.baglanti_kuruldu()
        if bagli_mi:
            self.isik("lime")
            self.statusBar().showMessage(f"Bağlı — {self.aktif_adres}")
        else:
            self.isik("orange")
            self.statusBar().showMessage("Bağlantı bekleniyor / koptu")
        self.komutlari_etkinlestir(bagli_mi)

    def sahte_veri_uret(self):
        self.zaman += 0.1
        self.batarya = max(0, self.batarya - 0.02)
        ev_enlem, ev_boylam = 37.8746, 32.4932
        veri = {
            "mod": "LOITER", "arm": "ARMED",
            "irtifa": 10 + 2 * math.sin(self.zaman / 3),
            "yer_hizi": abs(3 * math.sin(self.zaman / 5)),
            "dikey_hiz": (2 / 3) * math.cos(self.zaman / 3),
            "yonelim": (self.zaman * 10) % 360,
            "roll": 5 * math.sin(self.zaman), "pitch": 3 * math.cos(self.zaman),
            "gps_fix": 3, "uydu": random.randint(12, 15),
            "enlem": ev_enlem + 0.00045 * math.sin(self.zaman / 10),
            "boylam": ev_boylam + 0.00057 * math.cos(self.zaman / 10),
            "ev_enlem": ev_enlem, "ev_boylam": ev_boylam,
            "voltaj": 10.0 + 2.6 * self.batarya / 100,
            "akim": 8 + random.uniform(-0.5, 0.5),
            "batarya_yuzde": self.batarya,
        }
        self.telemetriyi_goster(veri)

    def telemetriyi_goster(self, v):
        self.son_veri = v
        e = self.deger_etiketleri

        self.ufuk.guncelle(v["roll"] or 0, v["pitch"] or 0, v["yonelim"] or 0,
                           v["irtifa"] or 0, v["yer_hizi"] or 0, v["arm"] or "—")
        if self.okuyucu is None:       # demo modu: tek sahte İHA
            self.harita.guncelle(1, mavutil.mavlink.MAV_TYPE_QUADROTOR, v, True)
            self.kayit_ve_batarya(v)

        def yaz(anahtar, deger, bicim):
            e[anahtar].setText("—" if deger is None else format(deger, bicim))

        e["mod"].setText(v["mod"] or "—")
        e["arm"].setText(v["arm"] or "—")
        renk = "red" if v["arm"] == "ARMED" else "green"
        e["arm"].setStyleSheet(f"font-size:14px; font-weight:bold; color:{renk}")
        yaz("irtifa", v["irtifa"], ".1f")
        yaz("yer_hizi", v["yer_hizi"], ".1f")
        yaz("dikey_hiz", v["dikey_hiz"], "+.1f")
        yaz("yonelim", v["yonelim"], ".0f")
        yaz("roll", v["roll"], "+.1f")
        yaz("pitch", v["pitch"], "+.1f")
        yaz("voltaj", v["voltaj"], ".2f")
        yaz("akim", v["akim"], ".1f")

        if v["gps_fix"] is not None:
            durum = GPS_DURUMLARI.get(v["gps_fix"], str(v["gps_fix"]))
            e["gps"].setText(f"{durum} / {v['uydu']}")
        if v["enlem"] is not None:
            e["konum"].setText(f"{v['enlem']:.6f}, {v['boylam']:.6f}")

        d = None
        if v["enlem"] is not None and v["ev_enlem"] is not None:
            d = mesafe_hesapla(v["ev_enlem"], v["ev_boylam"], v["enlem"], v["boylam"])
            e["ev_uzaklik"].setText(f"{d:.0f}")

        self.grafik_sayfasi.ekle(v)

        link = []
        if v.get("paket_kaybi") is not None:
            link.append(f"%{v['paket_kaybi']:.0f} kayıp")
        if v.get("rssi") is not None:
            link.append(f"{v['rssi']:.0f}/{v['uzak_rssi']:.0f} dBm")
        e["link"].setText("  ".join(link) or "—")
        kotu = (v.get("paket_kaybi") or 0) > 10
        e["link"].setStyleSheet("font-size:14px; font-weight:bold;"
                                + (" color:#c62828;" if kotu else ""))

        if v["batarya_yuzde"] is not None:
            yuzde = int(v["batarya_yuzde"])
            self.batarya_cubugu.setValue(yuzde)
            if yuzde <= self.ayarlar_sayfasi.kritik.value():
                renk = "#c62828"
            elif yuzde <= self.ayarlar_sayfasi.uyari.value():
                renk = "#ef6c00"
            else:
                renk = "#2e7d32"
            self.batarya_cubugu.setStyleSheet(
                f"QProgressBar::chunk {{ background: {renk}; }} QProgressBar {{ text-align: center; }}")

    def kayit_ve_batarya(self, v):
        d = None
        if v["enlem"] is not None and v["ev_enlem"] is not None:
            d = mesafe_hesapla(v["ev_enlem"], v["ev_boylam"], v["enlem"], v["boylam"])
        if v["arm"] == "ARMED" and not self.kaydedici.kayitta:
            yol = self.kaydedici.baslat()
            self.log(f"Kayıt başladı → {os.path.basename(yol)}")
        elif v["arm"] != "ARMED" and self.kaydedici.kayitta:
            self.kaydi_durdur()
        if self.kaydedici.kayitta:
            self.kaydedici.yaz(v, d)
            self.kayit_etiketi.setText(f"● KAYIT  {self.kaydedici.satir_sayisi} satır")
            self.kayit_etiketi.setStyleSheet("color: red; font-weight: bold;")
        self.batarya_kontrol(v)

    def batarya_kontrol(self, v):
        if v["arm"] != "ARMED":
            self.bat_uyarildi = self.bat_eylem_yapildi = self.bat_gorev_notu = False
            return
        a = self.ayarlar_sayfasi
        yuzde = v["batarya_yuzde"]
        if not a.aktif.isChecked() or yuzde is None:
            return

        if yuzde <= a.uyari.value() and not self.bat_uyarildi:
            self.bat_uyarildi = True
            QApplication.beep()
            self.log(f"⚠ BATARYA DÜŞÜK: %{yuzde:.0f}. Dönüş planla!")

        havada = (v["irtifa"] or 0) > 1
        eylem = a.eylem.currentText()
        if (yuzde <= a.kritik.value() and havada and not self.bat_eylem_yapildi
                and v["mod"] not in ("LAND", eylem)):
            if self.gorev_sayfasi.gorev_suruyor():
                # Görev yöneticisi dronu zaten platforma indiriyor; LAND göndermek araziye indirir.
                if not getattr(self, "bat_gorev_notu", False):
                    self.bat_gorev_notu = True
                    self.log("Batarya kritik: iniş görev yöneticisinde, otomatik mod gönderilmedi")
                return
            self.bat_eylem_yapildi = True
            QApplication.beep()
            self.log(f"⛔ BATARYA KRİTİK: %{yuzde:.0f} → otomatik {eylem} gönderiliyor")
            if self.okuyucu:
                self.okuyucu.komut_ekle("MOD_ARAC", (self.kayit_araci(), eylem))

    def kaydi_durdur(self):
        yol = self.kaydedici.durdur()
        if yol:
            self.log(f"Kayıt bitti: {os.path.basename(yol)} "
                     f"({self.kaydedici.satir_sayisi} satır) — Grafikler sekmesinden açabilirsin")
        self.kayit_etiketi.setText("Kayıt: kapalı")
        self.kayit_etiketi.setStyleSheet("")

    def closeEvent(self, olay):
        self.kaydi_durdur()
        self.gorev_sayfasi.kapat()
        if self.okuyucu:
            self.okuyucu.durdur()
            self.okuyucu.wait(2000)
        olay.accept()


if __name__ == "__main__":
    QApplication.setAttribute(Qt.AA_ShareOpenGLContexts)
    app = QApplication(sys.argv)
    app.setApplicationName(PROGRAM_ADI)

    ayarlar = QSettings("LGC", "LocalGroundControl")
    if not ayarlar.allKeys():
        eski = QSettings("RACLAB", "GCS")
        for anahtar in eski.allKeys():
            ayarlar.setValue(anahtar, eski.value(anahtar))

    if "--sim" not in sys.argv and GirisEkrani().exec_() != QDialog.Accepted:
        sys.exit(0)
    pencere = YerIstasyonu(ayarlar)
    pencere.show()
    if "--sim" in sys.argv:            # baslat.sh: doğrudan simülasyona bağlan
        pencere.baglanti_tipi.setCurrentText("UDP")
        QTimer.singleShot(500, pencere.baglan_kes)
    for sinyal in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sinyal, lambda *_: pencere.close())
    uyandir = QTimer()                 # Python sinyal işleyicisi Qt döngüsünde çalışabilsin
    uyandir.timeout.connect(lambda: None)
    uyandir.start(200)
    sys.exit(app.exec_())
