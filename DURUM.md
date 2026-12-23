# robosim — DURUM

Son güncelleme: 2026-12-23

## Şu an
- 1. aşama (çekirdek, ekransız PX4 uçuşu) çalışıyor. Son test: robosim 3/3, standart Gazebo 3/3 uçuş geçti.
- `robosim` geçici ad.

## Açık işler
- [ ] Düzenleme arayüzü: model ekle, taşı, sil, dünyayı kaydet
- [ ] Mesh hattı: x500 dosyaları .dae ve .stl; Unreal için glTF'ye çevrilecek
- [ ] Unreal içinde yükleme denemesi (sembol çakışması ve gz'nin SIGINT/SIGTERM yakalaması kontrol edilecek)
- [ ] Kamera, derinlik, LiDAR (Unreal)

## Kullanıcı kararı bekleyenler
- Unreal 5.9 Linux indirmesi (Epic hesabı)
- GitHub'da private depo açılması
- Asıl ad

## Bulgular
- PX4 v1.18 açılıştan sonra barometreyi GNSS'e göre bir kez hizalıyor; okuma dünya rakımı kadar (488 m) sıçrıyor. Bu sırada kalkılırsa yükseklik kestirimi metrelerce kayabiliyor ya da arm reddediliyor. Standart Gazebo'da da oluyor. Test, kestirimin durulmasını bekliyor.
- gz-sim çok adımlı `Run` sırasında dışarıdan duraklatılırsa dönmüyor; adımlar tek tek atılıyor.
- DART 4 ms adımda 5 m'den düşen 1 m'lik kutuyu 3,5 cm yere gömüyor, saniyede ~1 mm düzeltiyor; 1 ms adımda yok. Standart Gazebo'da aynı.
- Referans kaynak: ~/projects/robosim-reference/gz-sim (gz-sim8_8.16.0)

## Son değişiklikler (en yeni üstte)
- 2026-12-23: Çekirdek, C arayüzü, birim testi, PX4 uçuş testi, ROS 2 kontrolü.
