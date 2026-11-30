"""LGC'yi gerçek simülasyona bağlar; düğmelere programdan basar, ekran görüntüsü alır."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "lgc"))
import lgc
from PyQt5.QtCore import QPoint, QSettings, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication, QMessageBox
QApplication.setAttribute(Qt.AA_ShareOpenGLContexts)
app = QApplication(sys.argv)
for ad in ("question", "warning"):
    setattr(QMessageBox, ad, staticmethod(lambda *a, **k: QMessageBox.Yes))
p = lgc.YerIstasyonu(QSettings("/tmp/lgc_deneme.ini", QSettings.IniFormat)); p.show()
def bekle(f, s, ad):
    t = time.time()
    while time.time() - t < s:
        QTest.qWait(100)
        if f(): print(f"TAMAM  {ad} ({time.time()-t:.1f} s)", flush=True); return True
    print(f"HATALI {ad}", flush=True); return False
p.baglanti_tipi.setCurrentText("UDP"); p.baglan_kes()
bekle(lambda: p.arac_secici.count() == 2, 40, "iki araç listelendi")
g = p.gorev_sayfasi
bekle(lambda: g.canli() and g.son["dron"]["hazir"], 60, "görev düğümü canlı")
print("başlat hedefsizken kapalı:", not g.b_basla.isEnabled())
o, sx, sy, k = g.harita._olcek()
QTest.mouseClick(g.harita, Qt.LeftButton, pos=QPoint(int(sx + (30 - 4) * o), int(sy + (30 + 16) * o)))
print("seçim:", g.secim.text(), "| başlat açık:", g.b_basla.isEnabled())
bekle(lambda: g.kamera.goruntu.canli() and p.ucus_kamera.goruntu.canli(), 15, "renkli kamera canlı")
QTest.mouseClick(g.kamera.dugme["inis"], Qt.LeftButton); QTest.qWait(300)
bekle(g.kamera.goruntu.canli, 10, "iniş kamerası canlı"); print("iniş kamerası gri:", g.kamera.goruntu.resim.isGrayscale(), "öteki pencere de iniş:", p.ucus_kamera.dugme["inis"].isChecked())
QTest.mouseClick(g.kamera.goruntu, Qt.LeftButton); QTest.qWait(300); print("büyük:", g.kamera.width() > 500); p.grab().save("run/lgc_kamera_buyuk.png")
QTest.mouseClick(g.kamera.goruntu, Qt.LeftButton); QTest.mouseClick(g.kamera.kapa, Qt.LeftButton); QTest.qWait(200); print("gizli:", g.kamera.height() < 40)
QTest.mouseClick(g.kamera.kapa, Qt.LeftButton); QTest.mouseClick(g.kamera.dugme["renkli"], Qt.LeftButton)
QTest.qWait(3000)
QTest.mouseClick(g.b_basla, Qt.LeftButton)
bekle(lambda: g.son["durum"] == "YOL", 5, "rover yola çıktı"); QTest.qWait(8000); p.grab().save("run/lgc_yol.png")
bekle(lambda: g.son["durum"] == "TARAMA", 150, "araziye girince kendiliğinden kalktı, tarama başladı")
p.sekmeler.setCurrentIndex(1); QTest.mouseClick(p.ucus_kamera.goruntu, Qt.LeftButton); QTest.qWait(1500); p.grab().save("run/lgc_ucus_buyuk.png"); QTest.mouseClick(p.ucus_kamera.goruntu, Qt.LeftButton); QTest.qWait(7000); p.grab().save("run/lgc_ucus.png")
i = p.arac_secici.findData(2); p.arac_secici.setCurrentIndex(i); QTest.qWait(1500)
print("rover seçili; modlar:", [p.mod_secici.itemText(n) for n in range(p.mod_secici.count())], "kalkış kapalı:", not p.kalkis_butonu.isEnabled(),
      "mod etiketi:", p.deger_etiketleri["mod"].text(), "irtifa:", p.deger_etiketleri["irtifa"].text())
p.arac_secici.setCurrentIndex(p.arac_secici.findData(1)); QTest.qWait(1500)
print("dron seçili; irtifa:", p.deger_etiketleri["irtifa"].text())
print("paket kaybı:", p.deger_etiketleri["link"].text())
p.sekmeler.setCurrentIndex(0); QTest.qWait(12000); p.grab().save("run/lgc_gorev.png")
QTest.mouseClick(g.b_iptal, Qt.LeftButton)
bekle(lambda: g.son["durum"] == "DONUS", 5, "iptal dönüşü başlattı")
bekle(lambda: g.son["durum"] == "BEKLE" and g.son["kilitli"], 120, "iptal sonrası platforma indi ve kilitlendi")
QTest.mouseClick(g.b_git, Qt.LeftButton)
bekle(lambda: g.son["durum"] in ("TAMAM", "HATA"), 150, "eldeki haritayla git bitti")
print("seçim:", g.secim.text())
print("son durum:", g.son["durum"], g.son["mesaj"])
p.grab().save("run/lgc_son.png"); p.close()
