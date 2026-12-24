# Gece planı — 24 Aralık 2026

Kullanıcı isteği (00:07): sabaha kadar yoğun çalış; sabah özet ver (ne yapıldı, ne test edildi, ne geçti, ne sorunlu).
Her saat 12 geçe zamanlanmış görev bu dosyadan devam ettirir. 08:30'dan sonra: son testler, notlar, sabah özeti, görevi sil.
Kurallar: yayımlama yok, sormadan silme yok, GPU işi `logs/gpu.sh` ile, her biten iş test + commit.

## İşler (sırayla)
- [x] 1. Sabit kanat: PX4 rc_cessna uçuş testi (kalkış, tur, iniş) görüntüsüz ve Unreal'da
- [x] 2. Kendi PX4'ünü bağlama: başlatıcıda `--px4-dir KLASÖR`; paketteki PX4 varsayılan kalır
- [x] 3. Dünya: havaalanı (sabit kanat için pist)
- [x] 4. Dünya: dağlık arazi
- [x] 5. Dünya: şehir
- [x] 6. Dünya: fabrika içi (iç mekân ışığı: pakette mesafe alanı sorunu burada görünür)
- [x] 7. Kendi uçak modelimiz (robosim_trainer) ve uçuş eklentisi (src/flight, docs/aircraft.md): kaldırma, sürükleme, pervane, motor; PX4 ile kalkış-tur-iniş PASS
- [x] 8. Sensörler: liste ve testler docs/sensors.md; eklenenler: altimetre, kuvvet-tork, mantıksal kamera, bölütleme, kutu, termal, nokta bulutu, mercek bozulması, gürültü, optik akış; barometre ve hava hızı kendi sistemimiz
- [x] 9. GPL temizliği: GDAL'ı Poppler/MySQL/rttopo olmadan derle
- [x] 10. (docs/licensing.md; güncel metni site otomatik okumaya kapattığı için 2022 PDF'inden) Epic lisansını oku, dağıtım için ne gerektiğini yaz
- [x] 11. (docs/roadmap.md) Gazebo'nun kullanımına bak, eksik özelliklerin yol haritasını çıkar
- [x] 12. Paketi yeniden üret, konteynerde dene

## Notlar
- 1: rc_cessna görüntüsüz PASS (4 kat hızda); Unreal uçuşu havaalanı dünyasıyla yapılacak. FW_LND_USETER=0 gerekiyor (mesafe sensörü yok).
- 3-6: airfield, alpine_valley, city, factory_hall bitti; x500 dördünde de görüntüsüz PASS, rc_cessna airfield'de Unreal içinde PASS. Betikler: scripts/assets/{airfield,swiss,city,factory}.py. Paketin içinde henüz denenmedi (12).

## Ek işler (12 bitti, sabaha kadar yol haritasının başından)
- [x] 13. Sıfırlamadan sonra sensörler; kayıt ve oynatma
- [x] 14. ROS 2 simulation_interfaces hizmetleri
- [x] 15. Pencerede sensör görüntüsü, LiDAR ışınları
- [x] 16. Editör: ışık, renk, çoklu seçim, ölçek
- [x] 17. DVL, geniş açılı ve tetiklenen kamera
- [x] 18. Yeni paket: beş dünya, kapsayıcıda uçuş, trainer, kayıt, editör testleri
- [x] 19. Hava: sis, yağmur, ıslak zemin, bulut. LiDAR da siste daha az görüyor; çatı altı kuru kalıyor
- [x] 20. Gazebo dünyalarındaki yürüyen insanlar (actor), işaretler (marker), parçacıklar
- [x] 21. Klavyeyle sürme, eklem kaydırıcıları, fareyle itme
- [x] 22. URDF robotları
- [x] 23. Pencerede temaslar ve kuvvetleri, link/eklem/sensör eksenleri, kütleler; mesaj sayılarının eğrileri ve CSV
- [x] 24. Pencereden ayarlar: kütle, sürtünme, eklem, sensör, eklenti
- [x] 25. Kar: yağış, örtü; LiDAR için yağmur damlası ve kar tanesinden yanlış dönüş
- [x] 26. Radar: hızlı yankılar, yağmur kaybı; siste ve karda görür (Gazebo'da yok)
- [x] 27. Eğitim verisi: görüntü, maske, derinlik, YOLO ve COCO kutuları doğrudan dosyaya; pencerede "Collect", pakette --dataset
- [x] 28. Python ile yazılan sistemler pakette (çıplak Ubuntu'da denendi)
- [x] 29. `import robosim`: Python'dan adım adım kontrol, sıfırlama, çok sayıda paralel dünya, öğrenen örnek; sıfırlamadan sonra düzenleme/eklem kontrolü hatası da çözüldü
- [x] 30. Çökme: dünya dururken, değen bir model silinince ya da sıfırlanınca (temaslar izleniyorsa) Gazebo'nun fizik eklentisi çöküyordu; src/stale_contacts.hpp önlüyor, insight testi iki yolu da deniyor
- [x] 31. SDF 1.12 dünyaları (yeni Gazebo sürümleri) açılıyor; başlangıç durumu (state) okunmuyor, 1.12 yazılmış dahil edilen modeller hâlâ açılmaz
- [x] 32. Derinlik kameraları dumanı, sisi, yağmuru ve karı LiDAR gibi görüyor (önce içlerinden bakıyordu)
- [x] 33. Yağmurda kamera camındaki damlalar (<robosim:glass>, isteğe bağlı): hızla ve yağmurla artar, çatı altında yok, kurur
- [x] 34. Az kare çeken sensör kameralarının (5 Hz, 1 Hz) görüntüsü çok uzun süre aşırı parlak kalıyordu; pozlama artık iki kare arasındaki süreye göre uyuyor
- [x] 35. docs/first_steps.md: on dakikada ilk adımlar; komutları paketle denendi. README'nin durum bölümü yenilendi
- [x] 36. Eğitim verisi: siste, yağmurda, karda görünmeyen cisimler etiketlenmiyor; her cisme kalan kontrast yazılıyor
