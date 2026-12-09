# İKA + İHA İş Birliği: Haritalama ve Rota Planlama Simülasyonu

![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-blue) ![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E) ![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![Python](https://img.shields.io/badge/Python-3.12-3776AB) ![MAVLink](https://img.shields.io/badge/MAVLink-pymavlink-lightgrey)

Bir rover (İKA) sırtında bir dron (İHA) taşır. Rover araziye girip durur. Dron kalkar, 60×60 m'lik alanı
derinlik kamerasıyla haritalar ve haritayı canlı olarak rover'a gönderir. Rover bu haritadan A* ile
engelsiz bir rota çıkarıp hedefe gider. Haritalama bittiğinde ya da batarya %30'un altına düştüğünde dron,
kameradaki platform işaretini kullanarak rover'ın üstüne iner ve kilitlenir.

*A rover carries a quadcopter into unknown terrain. The drone takes off, maps a 60×60 m area with a
depth camera, streams the map to the rover, which plans an obstacle-free A\* path to the goal. The drone
then precision-lands back on the rover using a visual marker. ArduPilot SITL + Gazebo Harmonic + ROS 2 Jazzy.*

![Demo](docs/img/demo.gif)

| Gazebo arazisi | Haritalama sürüyor | Görev tamamlandı, dron platformda |
|---|---|---|
| ![Arazi](docs/img/arazi.jpg) | ![Haritalama](docs/img/haritalama.jpg) | ![İniş](docs/img/inis.jpg) |

## Öne çıkanlar

- **İki otopilot aynı anda:** ArduCopter (sysid 1) ve ArduRover (sysid 2) SITL olarak çalışır. Kontrol
  yalnızca MAVLink telemetrisi ve sensörlerle yapılır; Gazebo'daki gerçek konum sadece testlerde kullanılır.
- **Haritalama:** Aşağı bakan derinlik sensörü ve telemetri pozu ile yükseklik ve engel ızgarası
  oluşturulur. Haritada geçilebilir, maliyetli, güvenlik payı ve engel hücreleri ayrı ayrı işaretlenir.
- **Rota planlama:** Engeller şişirilir, eğime maliyet verilir ve rota yalnızca bilinen hücreler
  üzerinden A* ile çıkarılır.
- **Hassas iniş:** Dron GPS ile yaklaşır, sonra kameradaki platform işaretine göre iner. İşaret
  kaybolursa yükselip yeniden dener.
- **Batarya yönetimi:** Lua betiğiyle batarya modellenir. Dron %30'un altında döner, inişte şarj olur
  ve haritalamaya kaldığı yerden devam eder.
- **Yer kontrol istasyonu (LGC):** PyQt5 ile yazılmış, çoklu araç destekli arayüz. Canlı harita, rota,
  dron kamerası ve haritaya tıklayarak hedef seçme özellikleri vardır.

## Gereksinimler

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, `ros_gz_bridge`
- `~/ardupilot` altında derlenmiş ArduPilot SITL (`arducopter`, `ardurover`)
- `~/ardupilot_gazebo` eklentisi
- MAVProxy (`~/venv-ardupilot`)
- Proje içindeki `.venv`: `pymavlink`, `numpy`, `opencv-python`, `pyqt5`, `PyQtWebEngine`, `pyqtgraph`

## Çalıştırma

```bash
./baslat.sh
```

Gazebo, iki ArduPilot SITL (her birine bir MAVProxy penceresi), ROS 2 düğümleri ve LGC birlikte açılır,
pencereler ekranlara dizilir. Konum `ika_iha/ayar.py` dosyasında tanımlıdır; kaynak değişince dünya
açılışta yeniden üretilir. Ctrl+C hepsini kapatır.

İki araç hazır olunca (yaklaşık 30 s) **Görev** sekmesinde haritaya tıklayıp hedef seçin ve
**GÖREVİ BAŞLAT**'a basın.

| Seçenek | Etkisi |
|---|---|
| `--penceresiz` | Gazebo penceresi açılmaz (daha hafif) |
| `--arayuzsuz` | LGC açılmaz (QGroundControl kullanılacaksa) |
| `--batarya 1000` | Dron bataryası (mAh); düşük değer erken dönüş ve şarjı dener |
| `--sitlsiz` | SITL (MAVProxy) pencereleri açılmaz |
| `--bekle` | Rover haritalama bitene kadar yerinde bekler; yoksa haritalanan kısımda ilerler |

QGroundControl kullanmak için `--arayuzsuz` ile başlatın. LGC ve QGC aynı portu (UDP 14550) kullandığı için
birlikte açılmaz. QGC ile uçtan uca test yapılmadı. Görevi terminalden de başlatabilirsiniz:

```bash
source /opt/ros/jazzy/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 topic pub -1 /gorev/komut std_msgs/msg/String '{data: "{\"hedef\": [22, 22]}"}'
```
```bash
source /opt/ros/jazzy/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; ros2 topic pub -1 /gorev/komut std_msgs/msg/String '{data: "{\"k\": \"baslat\"}"}'
```

Diğer komutlar: `iptal` (dron döner, rover durur), `git` (eldeki haritayla hedefe git).

Dron kamerası Görev ve Uçuş sekmelerinde haritanın köşesinde görünür. İki sekme de 90° aşağı bakan
**Renkli/İniş** kamerasını kullanır. Görüntüye tıklamak büyütür, **–** gizler.

## Yapı

| Yol | İş |
|---|---|
| `ika_iha/gorev_dugumu.py` | Görev akışı, dron kontrolü, hassas iniş |
| `ika_iha/algi_dugumu.py`, `izgara.py`, `isaret.py` | Derinlikten harita, platform işaretini bulma |
| `ika_iha/rover_dugumu.py`, `rota.py` | A* rota ve takip |
| `ika_iha/ayar.py` | Alan, irtifa, hız, batarya eşiği |
| `ika_iha/dunya_uret.py` | Arazi ve modelleri üretir (`python -m ika_iha.dunya_uret`) |
| `ika_iha/gorsel.py` | Zemin dokusu, ağaç, kaya ve ot örgüleri |
| `lgc/` | Yer kontrol istasyonu (LGC) ve Görev sekmesi |
| `params/`, `scripts/` | ArduPilot parametreleri ve batarya modeli (Lua) |
| `tests/` | `test_cekirdek.py` (hızlı), `gorev_kos.py` (uçtan uca), `lgc_deneme.py` (arayüz) |

Çalışma kayıtları `run/` klasörüne yazılır. Tasarım gerekçeleri: [`docs/tasarim.md`](docs/tasarim.md).

## Bilinen sınırlar

- Rover giriş yolunda engel algılamaz; yolun boş olduğunu varsayar.
- Harita temkinlidir: bilinmeyen sınırın hemen yanını ve az sayıda düz hücreyi engel sayabilir.
- Hedef engele 1,15 m'den yakınsa "Hedefe güvenli rota yok" uyarısı verir.
- Arazi GPS/EKF konumuyla haritalanır; GPS kesintisi denenmedi.

## Geliştirici

**Halil İbrahim Öğüt**, Konya Teknik Üniversitesi Elektrik-Elektronik Mühendisliği
· [LinkedIn](https://www.linkedin.com/in/halil-ibrahim-%C3%B6-7146272a2/)
