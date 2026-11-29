# Uygulama planı (Tasarım: docs/tasarim.md)
Yürütme: bu oturumda, sırayla. Her görev kendi kontrolüyle biter.
1. `ika_iha/dunya_uret.py` -> worlds/arazi.sdf, models/ika, models/dron. Kontrol: gz sim yüklenir, RTF ölçülür.
2. `baslat.sh` -> Gazebo, 2 SITL, köprü, düğümler, LGC. Kontrol: iki heartbeat, rover sürer, dron kalkar/iner.
3. `ika_iha/izgara.py` (Izgara: ekle, engel, maliyet), `ika_iha/rota.py` (a_yildiz, sadelestir). Kontrol: pytest.
4. `ika_iha/isaret.py` (ArUco tahta -> platform ofseti). Kontrol: pytest, sentetik görüntü.
5. `ika_iha/algi_dugumu.py`, `ika_iha/gorev_dugumu.py`, `ika_iha/arac.py`.
6. `lgc/` çoklu araç + görev sekmesi.
7. Uçtan uca: normal görev, düşük batarya senaryosu, iniş hatası ve engel mesafesi Gazebo gerçeğiyle ölçülür.
## Dikkat edilecekler
hedef engelde / haritasız bölgede; işaret kaybı; batarya yarıda; araç bağlantısı kopması; dron platformdan kayması.
