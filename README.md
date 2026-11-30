# İKA + İHA simülasyonu

Rover (İKA) sırtında dron (İHA) taşır. Görev başlayınca rover yoldan araziye girer; sınırı 5 m geçince
kendiliğinden durur, dron kalkıp 60×60 m alanı
haritalar ve haritayı rover'a gönderir. Rover haritadan rota çıkarır. Haritalama bitince ya da batarya
%30'un altına inince dron durmakta olan rover'a iner ve kilitlenir.

## Çalıştırma

```bash
~/ika-iha-sim/baslat.sh
```

Gazebo, iki ArduPilot SITL (her birine bir MAVProxy penceresi), ROS 2 düğümleri ve LGC birlikte açılır,
pencereler ekranlara dizilir. Konum: 36°12'48.0"N 96°00'17.5"W (`ayar.py`; kaynak
değişince dünya açılışta yeniden üretilir). Ctrl+C hepsini kapatır.
İki araç hazır olunca (yaklaşık 30 s) **Görev** sekmesinde haritaya tıklayıp hedef seç, **GÖREVİ BAŞLAT**'a bas.

| Seçenek | Etkisi |
|---|---|
| `--penceresiz` | Gazebo penceresi açılmaz (daha hafif) |
| `--arayuzsuz` | LGC açılmaz (QGroundControl kullanacaksan) |
| `--batarya 1000` | Dron bataryası (mAh); düşük değer erken dönüş ve şarjı dener |
| `--sitlsiz` | SITL (MAVProxy) pencereleri açılmaz |
| `--bekle` | Rover haritalama bitene kadar yerinde bekler; yoksa haritalanan kısımda ilerler |

QGroundControl: `--arayuzsuz` ile aç, QGC'yi başlat. İkisi aynı portu (UDP 14550) kullandığından LGC ile
birlikte açılmaz. QGC ile uçtan uca denenmedi. Görevi terminalden başlat:

```bash
source /opt/ros/jazzy/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 topic pub -1 /gorev/komut std_msgs/msg/String '{data: "{\"hedef\": [22, 22]}"}'
```
```bash
source /opt/ros/jazzy/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 topic pub -1 /gorev/komut std_msgs/msg/String '{data: "{\"k\": \"baslat\"}"}'
```

Diğer komutlar: `iptal` (dron döner, rover durur), `git` (eldeki haritayla hedefe git).

Dron kamerası Görev ve Uçuş sekmelerinde haritanın köşesindedir: ikisi de 90° aşağı bakan **Renkli/İniş** kamerasını seçer, görüntüye
tıklamak büyütür, **–** gizler. Simülasyon yalnız bu bilgisayarın içinde haberleşir (Wi-Fi kesintisinden etkilenmez).

## Yapı

| Yol | İş |
|---|---|
| `ika_iha/gorev_dugumu.py` | Görev akışı, dron kontrolü, hassas iniş |
| `ika_iha/algi_dugumu.py`, `izgara.py`, `isaret.py` | Derinlikten harita, platform işaretini bulma |
| `ika_iha/rover_dugumu.py`, `rota.py` | A* rota ve takip |
| `ika_iha/ayar.py` | Alan, irtifa, hız, batarya eşiği |
| `ika_iha/dunya_uret.py` | Arazi ve modelleri üretir (`python -m ika_iha.dunya_uret`) |
| `ika_iha/gorsel.py` | Zemin dokusu, ağaç, kaya ve ot örgüleri |
| `lgc/` | LGC'nin çoklu araç kopyası ve Görev sekmesi |
| `params/`, `scripts/` | ArduPilot parametreleri ve batarya modeli (Lua) |
| `tests/` | `test_cekirdek.py` (hızlı), `gorev_kos.py` (uçtan uca), `lgc_deneme.py` (arayüz) |

Kayıtlar `run/` içindedir. Tasarım gerekçeleri: `docs/tasarim.md`.

## Bilinen sınırlar

- Rover giriş yolunda engel algılamaz; yolun boş olduğunu varsayar.
- Harita temkinlidir: bilinmeyen sınırın hemen yanını ve az sayıda düz hücreyi engel sayabilir.
- Hedef engele 1,15 m'den yakınsa "Hedefe güvenli rota yok" der.
- Araziyi GPS/EKF konumuyla haritalar; GPS kesintisi denenmedi.
