# Gece planı — 24 Aralık 2026

Kullanıcı isteği (00:07): sabaha kadar yoğun çalış; sabah özet ver (ne yapıldı, ne test edildi, ne geçti, ne sorunlu).
Her saat 12 geçe zamanlanmış görev bu dosyadan devam ettirir. 08:30'dan sonra: son testler, notlar, sabah özeti, görevi sil.
Kurallar: yayımlama yok, sormadan silme yok, GPU işi `logs/gpu.sh` ile, her biten iş test + commit.

## İşler (sırayla)
- [x] 1. Sabit kanat: PX4 rc_cessna uçuş testi (kalkış, tur, iniş) görüntüsüz ve Unreal'da
- [x] 2. Kendi PX4'ünü bağlama: başlatıcıda `--px4-dir KLASÖR`; paketteki PX4 varsayılan kalır
- [ ] 3. Dünya: havaalanı (sabit kanat için pist)
- [ ] 4. Dünya: dağlık arazi
- [ ] 5. Dünya: şehir
- [ ] 6. Dünya: fabrika içi (iç mekân ışığı: pakette mesafe alanı sorunu burada görünür)
- [ ] 7. Kendi uçak modelimiz: motor itkisi, kaldırma/sürükleme, kumanda yüzeyleri
- [ ] 8. Sensörler: hepsinin listesi, her birinin gerçek değere karşı testi, eksiklerin eklenmesi
- [ ] 9. GPL temizliği: GDAL'ı Poppler/MySQL/rttopo olmadan derle
- [ ] 10. Epic lisansını oku, dağıtım için ne gerektiğini yaz
- [ ] 11. Gazebo'nun kullanımına bak, eksik özelliklerin yol haritasını çıkar
- [ ] 12. Paketi yeniden üret, konteynerde dene

## Notlar
- 1: rc_cessna görüntüsüz PASS (4 kat hızda); Unreal uçuşu havaalanı dünyasıyla yapılacak. FW_LND_USETER=0 gerekiyor (mesafe sensörü yok).
