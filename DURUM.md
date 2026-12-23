# robosim — DURUM

Son güncelleme: 2026-12-23

## Şu an
- 1. aşama (çekirdek, ekransız PX4 uçuşu) çalışıyor. Son test: robosim 3/3, standart Gazebo 3/3 uçuş geçti.
- Ad: robosim (şimdilik). Depo: mrecepaskar/robosim (private).
- Claude'un Chrome eklentisi bağlanmadı (muhtemelen eklentide oturum yok), Epic hesabı bu yüzden otomatik açılamadı.

## Açık işler
- [x] Düzenleme arayüzü: model ekle, taşı, sil, dünyayı kaydet
- [x] Mesh hattı: glTF'ye çevirmek yerine çekirdek ham geometri veriyor (`rs_mesh_load`); gömülü dokular (glb) henüz yok
- [x] Işık, gökyüzü ve coğrafi konum bilgisi (çalışırken değişen ışıklar henüz izlenmiyor)
- [ ] ROS 2'ye adları dolu TF yayını (bkz. bulgular)
- [ ] Unreal içinde yükleme denemesi (sembol çakışması ve gz'nin SIGINT/SIGTERM yakalaması kontrol edilecek)
- [ ] Kamera, derinlik, LiDAR (Unreal)

## Kullanıcı kararı bekleyenler
- EpicGames GitHub davetinin kabulü (hesap ve bağlantı tamam). Sonra ghcr.io/epicgames/unreal-engine imajı indirilip motor konteynerden dışarı alınacak

## Bulgular
- PX4 v1.18 açılıştan sonra barometreyi GNSS'e göre bir kez hizalıyor; okuma dünya rakımı kadar (488 m) sıçrıyor. Bu sırada kalkılırsa yükseklik kestirimi metrelerce kayabiliyor ya da arm reddediliyor. Standart Gazebo'da da oluyor. Test, kestirimin durulmasını bekliyor.
- gz-sim çok adımlı `Run` sırasında dışarıdan duraklatılırsa dönmüyor; adımlar tek tek atılıyor.
- DART 4 ms adımda 5 m'den düşen 1 m'lik kutuyu 3,5 cm yere gömüyor, saniyede ~1 mm düzeltiyor; 1 ms adımda yok. Standart Gazebo'da aynı.
- `/world/*/pose/info` ROS 2'ye adsız geçiyor: ros_gz_bridge adı başlıktaki `child_frame_id`'den okuyor, gz-sim ise `name` alanına yazıyor. Standart davranış; çözüm kendi TF yayınımız.
- Referans kaynak: ~/projects/robosim-reference/gz-sim (gz-sim8_8.16.0)

## Son değişiklikler (en yeni üstte)
- 2026-12-23: Düzenleme arayüzü (ekle, taşı, sil, kaydet) ve mesh okuma; 3 birim testi ve PX4 uçuşu geçti.
- 2026-12-23: Çekirdek, C arayüzü, birim testi, PX4 uçuş testi, ROS 2 kontrolü.
