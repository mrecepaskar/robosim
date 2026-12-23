# robosim — DURUM

Son güncelleme: 2026-12-23

## Şu an
- 1. aşama (çekirdek, ekransız PX4 uçuşu) çalışıyor. Son test: robosim 3/3, standart Gazebo 3/3 uçuş geçti.
- 2. aşama sürüyor: çekirdek Unreal 5.9.0 içinde çalışıyor (`-nullrhi`, gerçek zaman x1.00), x500 yükleniyor, PX4 uçuş testi görüntüsüz kipte geçti (durma 4,86 m). Görüntülü uçuş RX 7800 XT'de geçti: 1920x1080, 117-127 fps, GPU 5-7 ms, gerçek zaman x1.00, durma 4,87 m.
- İlk gerçekçi sahne hazır: `worlds/industrial_yard.sdf` (68 model). PX4 x500 içinde offboard 102 m tur attı: görüntüsüz ve Unreal'da geçti, yoldan en çok 1,3 m sapma, başlangıca 0,3 m kala iniş; 1080p video kaydıyla birlikte 79-143 fps.
- 4. aşamanın ilk sürümü hazır: Unreal içinde editör (kütüphaneden sürükleyip bırakma, seçme, taşıma/döndürme tutamaçları, sayı girme, kopyala, sil, geri al, SDF aç/kaydet, oynat/duraklat). Taklit fare ve klavyeyle 27/27 kontrol geçti (`scripts/editor_test.sh`); gerçek ekran ve fareyle henüz kimse kullanmadı.
- 5. aşamanın ilk sürümü hazır: `scripts/package.sh` → `dist/robosim` (1,3 GB, git'te değil), tek komut `robosim`, `--px4 x500` ile PX4 dahil. Unreal, Gazebo, ROS ve PX4 kurulu olmayan, ağsız Ubuntu 24.04 konteynerinde x500 görüntüsüz ve görüntülü uçtu (1080p, ~125-132 fps); paketteki editör 27/27.
- Motor: ~/UnrealEngine-5.9 (56 GB, konteyner imajından alındı).
- Ad: robosim (şimdilik). Depo: mrecepaskar/robosim (private).

## Açık işler
- [x] Düzenleme arayüzü: model ekle, taşı, sil, dünyayı kaydet
- [x] Mesh hattı: glTF'ye çevirmek yerine çekirdek ham geometri veriyor (`rs_mesh_load`); gömülü dokular (glb) henüz yok
- [x] Işık, gökyüzü ve coğrafi konum bilgisi (çalışırken değişen ışıklar henüz izlenmiyor)
- [x] ROS 2'ye adları dolu TF yayını: `/world/<ad>/tf` (50 Hz)
- [x] Unreal içinde yükleme (ayrı bağlama alanı, bkz. bulgular)
- [x] Unreal'ın RX 7800 XT'de görüntü ve hız denemesi, ilk x500 görüntüsü
- [x] Zemin, ufuk ve pozlama düzeltmesi
- [x] Video kaydı: `-RobosimVideo=DOSYA.mp4` (1080p60)
- [x] Gerçekçi sahne: endüstriyel saha (Poly Haven, CC0); modeller `scripts/assets/build.py` ile üretiliyor, depoda değil
- [ ] Sahnede: güneşe ters bakan cepheler hâlâ koyu, zemin ufka kadar boş, bitki yok
- [x] Renkli ve derinlik kamerası (Unreal çiziyor, çekirdek yayınlıyor); gürültü ve mercek bozulması henüz yok
- [x] LiDAR: çekirdekte ışın izleme, ROS 2'ye LaserScan ve PointCloud2; Unreal içindeki uçuşta da okundu
- [ ] 1,3 m'lik tur sapmasının nedeni araştırılmadı (izleme gecikmesi mi, kestirim mi)
- [x] Editör arayüzü, ilk sürüm
- [ ] Editörde eksik: çoklu seçim, ölçek, malzeme ve ışık düzenleme, eklenti ayarı, küçük resimli kütüphane, sensör görüntüsü penceresi
- [ ] Editör testi `-nullrhi` ile çalışmıyor (Slate tıklamaları almıyor), ekran kartı istiyor
- [ ] Dosyadan göreli yolla mesh kullanan modelde kopyalama ve silmeyi geri alma denenmedi (`model://` yolları çalışıyor)
- [x] 5. aşama: tak-çalıştır paket, ilk sürüm
- [ ] Dağıtmadan önce: Epic lisansını oku; GDAL'ı GPL kütüphaneler (Poppler, MySQL istemcisi, rttopo) olmadan derle; kalan lisansları tek tek kontrol et
- [ ] Paket yalnız bu PC'nin AMD kartıyla denendi; NVIDIA ve başka Ubuntu sürümleri denenmedi (glibc 2.39 ve üstü gerekiyor)
- [ ] Pakette mesh'ler hızlı yolla yapılıyor (mesafe alanı yok); dış sahnede fark çok küçük, iç mekânda Lumen zayıf kalabilir, denenmedi
- [ ] Python ile yazılmış Gazebo sistemleri pakette yok

## Kullanıcı kararı bekleyenler
- Yok

## Bulgular
- `GZ_IP` verilmeyince bu makinede standart Gazebo da kendi konularını göremiyor (büyük olasılıkla ufw); güvenlik duvarsız konteynerde görüyor. Paket varsayılan olarak 127.0.0.1 kullanıyor.
- Unreal 5.9, sistemde hiç sertifika dosyası yoksa kapanırken OpenSSL içinde çöküyor; pakete kendi `cacert.pem` dosyası konuyor.
- `libgz-sim8` her açılışta Python başlatıyor, standart kütüphane yoksa program kapanıyor; pakette 12 MB'lik kopyası var.
- Kameralar (x500_depth, 1080p renkli + 640x480 derinlik) ROS 2'de 29,9-30,0 Hz, atlanan kare yok; derinlikten bulunan kamera yüksekliği gerçekle aynı (0,248 m). Kameralar ve video birlikteyken kare hızı 41-60 fps; video olmadan ölçülmedi.
- 1080p görüntüde ROS aboneliği "best effort" olunca yük altında kareler kayboluyor (10 Hz ölçüldü); "reliable" ile kayıp yok.
- Donanımsal ışın izleme kapalı: Unreal 5.9, Mesa 25.2.8'de AMD uyumluluk kipiyle kendisi kapatıyor. Yeni Mesa ile açılabilir. Kipi zorla kapatmak bilinen sürücü sorunları yüzünden denenmedi. Lumen yazılımsal izlemeyle çalışıyor.
- Çekirdek Unreal'a `dlmopen` ile ayrı bağlama alanında yükleniyor: Unreal kendi `operator new`'unu dışa açıyor, aynı alanda karışırdı. Bedeli: ikinci glibc'nin karakter tabloları Unreal'ın iş parçacıklarında boş kalıyor ve çöküyor; `src/thread.hpp` her girişte dolduruyor, `embed` testi bunu koruyor.
- PX4 v1.18 açılıştan sonra barometreyi GNSS'e göre bir kez hizalıyor; okuma dünya rakımı kadar (488 m) sıçrıyor. Bu sırada kalkılırsa yükseklik kestirimi metrelerce kayabiliyor ya da arm reddediliyor. Standart Gazebo'da da oluyor. Test, kestirimin durulmasını bekliyor.
- gz-sim çok adımlı `Run` sırasında dışarıdan duraklatılırsa dönmüyor; adımlar tek tek atılıyor.
- DART 4 ms adımda 5 m'den düşen 1 m'lik kutuyu 3,5 cm yere gömüyor, saniyede ~1 mm düzeltiyor; 1 ms adımda yok. Standart Gazebo'da aynı.
- `/world/*/pose/info` ROS 2'ye adsız geçiyor: ros_gz_bridge adı başlıktaki `child_frame_id`'den okuyor, gz-sim ise `name` alanına yazıyor. Standart davranış; çözüm kendi `/world/<ad>/tf` yayınımız.
- Referans kaynak: ~/projects/robosim-reference/gz-sim (gz-sim8_8.16.0)

## Son değişiklikler (en yeni üstte)
- 2026-12-23: Tak-çalıştır paket, başlatıcı ve konteyner testi.
- 2026-12-23: Editör; çekirdekte ışınla seçme ve model metni (`rs_raycast`, `rs_model_sdf`, arayüz sürümü 7).
- 2026-12-23: Endüstriyel saha, PBR dokular (normal, pürüzlülük, metal), mipmap, güneş yönü SDF'den, takip kamerası, tur uçuşu.
- 2026-12-23: LiDAR.
- 2026-12-23: Kameralar ROS 2'ye, video kaydı; `x500_depth` Unreal içinde uçtu.
- 2026-12-23: İlk görüntülü uçuş Unreal içinde.
- 2026-12-23: Adları dolu TF yayını; tf2 ağacı kabul ediyor (`scripts/ros2_check.sh`).
- 2026-12-23: Unreal projesi (`unreal/`), çekirdeği yükleyen ve sahneyi çizen kod, derleme ve çalıştırma betikleri.
- 2026-12-23: Düzenleme arayüzü (ekle, taşı, sil, kaydet) ve mesh okuma; 3 birim testi ve PX4 uçuşu geçti.
- 2026-12-23: Çekirdek, C arayüzü, birim testi, PX4 uçuş testi, ROS 2 kontrolü.
