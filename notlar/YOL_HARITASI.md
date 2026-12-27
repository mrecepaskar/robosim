# robosim — yol haritası

24 Aralık 2026. Maddeler numaralı; "3.2'yi öne al", "4.1 olmasın" gibi kısa yorumlar yeter.
Süreler benim çalışma sürem için kaba tahmindir. Dayanağım: dün gece bir gecede 36 iş bitti, ama çoğu küçüktü.

## 1. Neredeyiz

Tek klasörden açılan bir simülatör var: Unreal görüntüsü, dünya editörü, ROS 2, içinde hazır PX4, beş dünya, kendi uçağımız,
Python arayüzü ve eğitim verisi üretimi. Gazebo'nun 128 örnek dünyasından 123'ü açılıyor.

Gazebo'dan iyi olduğumuz yerler: görüntü, hava koşulları (sensörleri de etkiliyor), radar, eğitim verisi, kurulum kolaylığı.
Hâlâ Gazebo'ya dayandığımız yerler: fizik, dünya durumu, eklentiler, haberleşme.

**27 Aralık, sürüm 0.2'de eklenenler:** açılış ekranı ve simge; resimli kütüphane (13 döner kanat, 13 sabit kanat, 1 VTOL, 220 model);
"Köy" dünyası; modeli parçalarına ayırıp düzenleme, parça ekleme ve kendi modelin olarak saklama; pencereden PX4 ile uçurma;
radyo bağı ayarları (sürü projesindeki model); sağ tık menüsü, itme, hizalama, mesaj gönderme; harita ve modelin içini gösterme. Kalabalık dünyalarda çarpışma arama hızlandı (`src/still.cpp`).

## 2. Neler eksik

| No | Eksik | Neden önemli |
|---|---|---|
| 2.1 | Hiç gerçek kullanıcı denemedi; editörü ben taklit fareyle denedim | En büyük bilinmeyen bu. Takılınan yerleri testler göstermez |
| 2.2 | Yalnız bu bilgisayarda çalıştı (AMD, Ubuntu 24.04) | Robotikçilerin çoğunda NVIDIA var |
| 2.3 | Gerçekle karşılaştırma başladı: 14 açık X500 kaydı (`docs/realism.md`) | IMU titreşimi eklendi; rüzgâr, gecikme, sabit kanat ve aynı rotayı uçurma eksik |
| 2.4 | Fizik ve dünya durumu Gazebo'nun | Bağımsız ürün olmanın önündeki asıl teknik iş |
| 2.5 | Parça kütüphanesi var; duvar, kapı ve pencere çizerek oda kurma aracı yok | Günlük kullanımda en çok bu aranır |
| 2.6 | 27 hava aracı var; kara robotu, robot kolu ve su altı aracı yok | Kara robotu ve robot kolu kullananlar için örnek yok |
| 2.7 | Görsel: sis odalara da giriyor, karda iz kalmıyor, dünyalarımızda insan yok | Film ve eğitim verisi için |
| 2.8 | Pencerede tel kafes görünümü yok; harita internetten sokak haritası çekmiyor, dünyanın kendisini yukarıdan gösteriyor | Gazebo'nun penceresinde olup bizde olmayan son şey |
| 2.9 | Hazır araçların uçuş değerleri ölçülmüş uçuşla karşılaştırılmadı | Sayılar boyut ve ağırlıktan hesaplandı |
| 2.10 | Ad | Depoyu herkese açmadan önce gerekli |

## 3. Önerdiğim sıra

### 3.1 Sen dene, ben düzelteyim (hemen; bir gece)
Editörü gerçek ekranda 10-15 dakika kullan, takıldığın her şeyi yaz. Ben o listeyi bitireyim.
**Bitti sayılır:** yardım almadan boş dünyadan başlayıp robot ekleyip uçurabiliyorsan.

### 3.2 Günlük araç olsun (iki-üç gece)
- Önce drone: hazır çok pervaneli ve sabit kanat araçlar, görev noktalarını haritada tıklayarak çizme
- [bitti] Açılış ekranı: resimli dünya ve araç kütüphanesi, son açılanlar
- Duvar, kapı, pencere çizerek oda kurma (hazır parçalar bitti)
- Uçulan izi pencerede çizme ve ajana özet verme (deneme ajanının ilk isteği buydu)
- Editörün içinde yapay zekâ kutusu: ajanın ne yaptığını yazan küçük bir liste, durdur düğmesi
- Sonraya: diferansiyel sürüşlü kara robotu (Nav2 ile), bir robot kolu (MoveIt ile), su altı aracı
- Sisin odalara girmemesi, karda iz, dünyalarda insanlar (lisansı açık figür bulursak)
- Kamera etkileri (hareket bulanıklığı, rolling shutter), sonar, olay kamerası

### 3.3 Başka bilgisayarlar (bir gece, ama donanım gerekiyor)
NVIDIA ve Intel ekran kartı, Ubuntu 22.04 ve 26.04. Windows sonraya kalsın: ROS 2, PX4 ve Gazebo kütüphaneleri orada ayrı bir iş.

### 3.4 Gerçekle karşılaştırma (ilk adım bitti)
İlk adım: herkese açık 14 gerçek uçuşla sensör gürültüsü ve takip karşılaştırıldı. Rüzgâr eklendi (ayarlanan, hamleli, ölçülmüş kayıttan): aynı rota rüzgârla uçuruldu, dönüş hızı hatası gerçek uçuşların aralığına girdi. Sıradaki: rüzgârı ölçülmüş bir uçuşla karşılaştırmak, sabit kanat kayıtları.
Bence bizi diğerlerinden ayıracak iş bu: "güzel görünüyor" yerine "gerçekten şu kadar sapıyor" diyebiliriz.

### 3.5 Kendi motorumuz (en büyük iş; adım adım, her adımda program çalışır kalır)
1. Yeni fizik motoru, Gazebo'nun fizik arayüzünün arkasına takılır; eklentiler ve dünyalar değişmeden çalışır. Adaylar Jolt (hızlı, çok cisim) ve MuJoCo (eklem ve temas doğruluğu). Önce ikisini de aynı testlerle ölçer, sonra seçerim.
2. Kendi dünya durumumuz ve kendi eklenti arayüzümüz (C, C++, Python). Gazebo eklentileri bir uyum katmanıyla çalışmaya devam eder.
3. Gazebo yalnız dosya biçimi (SDF) ve isteğe bağlı konu köprüsü olarak kalır.

Rust'ı yalnız yeni, ayrı parçalarda düşünürüm; çalışan C++ çekirdeği baştan yazmak şu an bir şey kazandırmaz.

### 3.6 Çok araç ve öğrenme (iki gece)
Sürü uçuşu (10+ PX4), hızlı pekiştirmeli öğrenme örnekleri, ekransız sunucuda ve CI'da çalışma, tek komutla senaryo testi ("bu görevi 50 farklı havada uçur, rapor ver"). Sonuncusu şirketlere satılabilecek ilk özellik adayım.

### 3.7 Tanıtım ve ilk yayın
1. 60-90 saniyelik film: aynı görev Gazebo'da ve bizde yan yana, sonra yağmur/gece/kar, sonra editör. Programı dağıtmadan da paylaşılabilir; Unreal ve veri kaynakları yazılır.
2. LinkedIn yazısı ve ilgilenenler için kayıt listesi.
3. 5-10 tanıdık robotikçiye kapalı deneme, sonra açık ücretsiz sürüm.

**Kısaca sıra:** 3.1 → 3.2 → 3.7'nin filmi → 3.3 ve 3.4 → kapalı deneme → 3.5 → 3.6.
Kendi motorumuzu öne almıyorum: kullanıcı onu görmez, ama geri bildirim gelmeden yanlış şeyi hızlandırabiliriz.

## 4. Kararlar (24 Aralık)

| No | Konu | Karar |
|---|---|---|
| 4.1 | Ad | Açık; öneriler sohbette, kullanıcı seçecek |
| 4.2 | Kodun lisansı | Hepsi Apache-2.0: herkes kullanır, değiştirir, satar; adın ve telif satırın kalır |
| 4.3 | Önce kime | Drone: çok pervaneli ve sabit kanat. Denizaltı, tekne, kara aracı sonra |
| 4.4 | Avukat | Yok; maddeler araştırılıp yazıldı (`docs/licensing.md`) |
| 4.5 | NVIDIA denemesi | ANATEK'ten arkadaşlar; kullanıcı söyleyince paylaşılacak |
| 4.6 | Gerçek uçuş | İnternetteki açık kayıtlar (logs.px4.io) |
| 4.7 | Yapay zekâ bağlantısı | Eklendi: `robosim mcp`, `docs/ai_agents.md`; kurulum `AGENTS.md` ve `install.sh` |

## 5. Lisans tarafı

- Epic'in güncel metnini (10 Aralık 2026) baştan sona okudum; ayrıntı `docs/licensing.md`.
- **Para:** ürün toplam 1 milyon dolar kazanana kadar Epic'e ödeme yok, sonrasında aşan kısmın %5'i. Ücretli ilk sürümden önce Epic'e form gönderilir.
- **Editör kuralı:** Unreal'ın geliştirici/editör parçaları pakette olursa her yere "Unreal'ın bağımsız çatalıdır" yazmak gerekiyor. Eski paketimizde bunlar vardı, yenisinde yok; her derlemede kendiliğinden denetleniyor.
- Hazır olanlar: kullanıcı lisansı, kütüphanelerin kaynak listesi, Unreal içindeki parçaların lisansları, yayın öncesi denetim (`scripts/release_check.sh`).
- Bunlar mühendis notu, hukuki görüş değil.

## 6. Riskler

- **Tek kişi, tek bilgisayar:** her şey burada denendi. Kapalı deneme bu yüzden erken gelmeli.
- **Epic'e bağımlılık:** lisans bu ay bile değişti. Çekirdek Unreal'dan bağımsız olduğu için görüntü tarafı gerekirse değiştirilebilir.
- **Rakipler:** Isaac Sim NVIDIA kartı istiyor ama arkasında büyük bir ekip var. Onlarla özellik yarışına girmek yerine kolay kurulum, PX4 ve Gazebo uyumuyla ayrışalım.
- **Kapsam:** her robot türüne aynı anda yetişmek mümkün değil; 4.3 bu yüzden önemli.

## 7. Senin eklemelerin

-
