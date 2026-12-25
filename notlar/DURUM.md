# robosim — DURUM

Son güncelleme: 2026-12-25

## Şu an
- Beş aşamanın hepsinin çalışan sürümü var: Unreal'dan bağımsız C++ çekirdek (arayüz sürümü 26), Unreal 5.9 ile görüntü ve pencere, editör, ROS 2 / PX4, MCP, tak-çalıştır paket (`dist/robosim`, 1,5 GB, git'te değil).
- 24'ünü 25'ine bağlayan gece: sıcaklık, gökyüzü durumları, ses, kamera yayını/kaydı, lens ve arızalar, NIR/SWIR/MWIR/LWIR, sensör hataları, pil, motor arızası, olay ve akış kamerası, sonar, Nav2 haritası, kendi kendine giden araçlar. Tur: `SABAH_TURU.md`; plan `GECE_PLANI_2.md`.
- Gazebo ile karşılaştırma `docs/gazebo_parity.md`, öteki simülatörler `docs/other_simulators.md`, sıradakiler `docs/roadmap.md`.
- Beş dünya: endüstriyel saha, havaalanı, dağ vadisi, şehir (kamyonet dolaşıyor), fabrika içi. Kendi araçlarımız `robosim_scout`, `robosim_trainer`, `robosim_van`.
- Testler: `ctest` 45 test; editör testleri (`scripts/editor_test.sh`); paketin tümü için `scripts/package_test.sh`, `scripts/mcp_test.py`, `scripts/python_check.sh`.

## Açık işler
- [ ] Dağıtmadan önce: ad, kod lisansı, kullanıcı lisansı taslağını avukatın okuması (`docs/licensing.md`; `scripts/release_check.sh` eksikleri söyler)
- [ ] Yalnız bu PC'de (RX 7800 XT, Ubuntu 24.04) denendi; NVIDIA, Intel ve başka Ubuntu sürümleri denenmedi
- [ ] Editör yalnız taklit fare ve klavyeyle denendi; gerçek ekranda henüz kimse kullanmadı
- [ ] Sis iç mekânlara da giriyor; karda iz kalmıyor, hareketli robotun üstüne kar yağmıyor; pencerede camda damla yok
- [ ] Eğitim verisindeki maske ve derinlik dumanı ve camı bilmiyor
- [ ] SDF 1.12: başlangıç durumu okunmuyor; 1.12 yazılmış dahil edilen modeller açılmıyor
- [ ] Kendi dünyalarımızda insan yok (lisansı açık figür gerekiyor)
- [ ] Fizik hâlâ Gazebo'nun (DART); kendi fizik katmanı yol haritasının 3. bölümünde

## Kullanıcı kararı bekleyenler
- `YOL_HARITASI.md`: yol haritası önerisi ve altı karar (ad, kod lisansı, önce kime, avukat, NVIDIA'lı bilgisayar, gerçek uçuş kaydı); kullanıcı okuyup ekleme yapacak

## Bulgular
- Gazebo'nun fiziği hiç kıpırdamayan çarpışma parçalarını da her adımda baştan diziyor: şehirde 2.475 parça adımı 1,76 ms yapıyordu. Tek ağa toplanınca (`scripts/assets/solid.py`) 0,18 ms. Ağın yüzey normali olmalı, yoksa fizik kitaplığı programı kapatıyor.
- Bozuk modeller (boyutsuz kutu, üçgensiz ya da aynalanmış mesh, ters eklem sınırı) fizik kütüphanesini kapattırıyor; `src/model_check.cpp` nedenini söyleyip geri çeviriyor. Dünya dosyası açılırken denetlenmiyor. Rastgele sınavlar: `scripts/fuzz/`.
- Paket 25 Aralık gecesi iki kez çöktü (04:50 açılışta, 06:30 kapanışta), nedeni bulunamadı. Artık çökünce çağrı zinciri `~/.local/state/robosim/crash.log` dosyasına yazılıyor (`src/crash.cpp`).
- Turdaki 1,3 m'lik sapma: PX4'e yalnız konum ve hız gönderilince virajları kesiyor. İvme de gönderilince en büyük sapma 1,26 m'den 0,76 m'ye indi (birer uçuş); kalanın çoğu GNSS gürültüsü.
- Unreal'ın eklentileri varsayılan olarak kapalı. Açılan her eklenti pakete geliştirici/editör modülü getirebilir (Cascade → NamingTokens); `scripts/unreal_parts.py` paketlemeyi durduruyor. Cascade yalnız editörde açık, yoksa içerik hazırlama hata sayıyor.
- Shipping derlemesinde Unreal'ın günlüğü yok; bizim satırlar `ROBOSIM_LOG` ile terminale yazılıyor.
- Gazebo'nun fizik eklentisi, dünya dururken değen bir cisim silinirse (ya da sıfırlanırsa) ve temaslar izleniyorsa çöküyor: son adımın temasları silinmiş şekli gösteriyor. `src/stale_contacts.hpp` önlüyor.
- Unreal'da `SceneCapture` pozlaması her çekimde pencerenin bir karesi kadar uyuyor; az kare çeken kamera uzun süre yanlış parlaklıkta kalıyordu. Hız artık iki çekim arasındaki süreden hesaplanıyor.
- gz-sim sıfırlamadan sonra `ISystemReset` olmayan, bellekte yaratılmış sistemleri bir daha çağırmıyor.
- `timeout ... | grep -c` çöken programı gizliyor; testlerde çıkış koduna bak.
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
- 2026-12-24: Epic'in güncel lisansına göre Shipping paketi, modül denetimi, kaynak listesi, kullanıcı lisansı taslağı, yol haritası önerisi.
- 2026-12-24: Gece çalışması, 36 iş (GECE_PLANI.md).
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
