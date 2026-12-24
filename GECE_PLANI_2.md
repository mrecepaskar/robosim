# Gece planı 2 — 25 Aralık 2026

Kullanıcı isteği (00:40): 10:00'a kadar aralıksız çalış; her özelliği araştır, ekle, testle doğrula, eksiğini kapat; sabah tek tek bakacak.
İki saatte bir zamanlanmış görev (trig_01Pn1FazosEQQGMUJQ5ZkoNS) bu dosyadan devam ettirir. 09:00'dan sonra: son testler, paket, notlar; 10:00'da sabah özeti, görevi sil.
Kurallar: yayımlama yok, sormadan silme yok, GPU işi `logs/gpu.sh` ile, her biten iş test + commit, eklemek için ekleme yok.

## İşler
- [ ] 1. Gazebo'nun son kararlı sürümü: sensörler, sistemler, pencere eklentileri; "onda var / bizde var / denendi mi" tablosu (docs/gazebo_parity.md)
- [ ] 2. Diğer simülatörler: özellik listesi, neyi neden alıyoruz / almıyoruz (docs/other_simulators.md)
- [ ] 3. Sıcaklık: sabit / zamanla değişen, yükseklikle düşen; yağmur-kar geçişi; hava yoğunluğu, barometre, pil, termal kamera; arayüz, MCP, Python, konu
- [ ] 4. Gökyüzü durumları: açık, parçalı, kapalı, sisli, yağmurlu, karlı, fırtına; arayüz, MCP
- [ ] 5. Kamera yayını: H.264, H.265, MJPEG, ham YUV; RTSP, RTP/UDP, HTTP; kayıt
- [ ] 6. Kamera ayarları: FOV, bozulma, odak uzaklığı, diyafram, pozlama, kenar kararması, renk sapması, hareket bulanıklığı, parlama
- [ ] 7. Kızılötesi: LWIR, MWIR, SWIR, NIR
- [ ] 8. Ses: motor (motor hızından), araçlar, rüzgâr, yağmur, nesneye bağlı ses
- [ ] 9. Sensör modelleri: pil, GPS, IMU, pitot, barometre, manyetometre (gerçek hata modelleri)
- [ ] 10. Denenmemiş Gazebo sistemleri: tekerlek, palet, pil, itici, yüzdürme, telsiz… testleri
- [ ] 11. Araştırmadan çıkan makul ekler
- [ ] 12. Belgeler, paket testleri, sabah özeti

## Notlar
