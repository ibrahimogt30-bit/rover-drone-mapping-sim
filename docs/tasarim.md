# İKA + İHA ortak haritalama simülasyonu: tasarım

**Amaç:** Rover sırtındaki dronla araziye girip durur. Dron kalkar, alanı haritalar, haritayı
canlı gönderir. Rover haritaya göre engelsiz rotayla hedefe gider. Harita bitince ya da şarj
azalınca rover durur, dron üstüne iner.

**Hedef değil:** gerçek donanım, hareketli rover'a iniş, örnek projenin (tüm hakları saklı) kodunu kullanmak.
**Başarısızlık ölçütü:** konumu Gazebo'nun gerçek konumundan okuyup "indi" saymak; kontrol yalnız
otopilot telemetrisi ve sensörlerle yapılır. Gazebo gerçek konumu yalnız test ölçümünde kullanılır.

## Yaklaşımlar
1. **Kendi ROS 2 düğümleri + pymavlink (seçilen):** ek sudo kurulumu yok.
2. Nav2 + MAVROS: daha hazır, sudo ile kurulum ister.
3. QGroundControl arayüzü: harita ve görev durumunu göstermez; yedek.

## Parçalar
- Dünya: ~60x60 m engebeli arazi, kaya ve ağaçlar, ENU; rover başlangıcı köşede.
- SITL: dron sysid 1 (FDM 9002), rover sysid 2 (FDM 9012).
- Taşıma: Gazebo DetachableJoint. Kalkışta çözülür, inişte kilitlenir.
- Haritalama: dronun aşağı bakan derinlik sensörü + telemetri pozu -> yükseklik, engel ızgarası.
- Rota: engel şişirme, eğim maliyeti, A*; yalnız bilinen hücreler.
- İniş: GPS ile yaklaşma, sonra kamerada platform işareti. İşaret kaybolursa yükselip tekrar.
- Batarya: %30 altında dönüş, inişte simüle şarj, kaldığı yerden devam.
- Rover: kalkış ve inişte durur. 1. aşama: haritalama boyunca bekler.
  2. aşama: haritalanmış bölgede ilerler.
- Arayüz: LGC'nin kopyası; araç seçimi, görev sekmesi, canlı harita/rota, hedefi tıklayarak seçme.
