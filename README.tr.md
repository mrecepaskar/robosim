# robosim

**Gerçekçi görüntülü bir robot simülatörü, önceliği dronlar.** Görüntüyü Unreal Engine çiziyor, fiziği Gazebo hesaplıyor, aracı PX4 uçuruyor, veriyi ROS 2
okuyor. Hepsi indirip açtığınız tek bir pakette. English: [README.md](README.md)

![Şehirde bir çok rotorlu ve dağ vadisinde bir uçak, ikisini de PX4 uçuruyor](docs/images/flights.jpg)

[**Filmi izleyin**](https://github.com/mrecepaskar/robosim/releases/download/v0.4.0/robosim-film.mp4) (iki dakika; bütün görüntüler robosim'de çekildi) · [Daha eski film, İngilizce](https://github.com/mrecepaskar/robosim/releases/download/v0.1.2/robosim-film-en.mp4)

> Tek kişinin yeni bir çalışması ve tek bilgisayarda denendi (Ubuntu 24.04, AMD ekran kartı). Deneyip
> [eksiğini, bozuğunu yazarsanız](https://github.com/mrecepaskar/robosim/issues) sevinirim. En çok NVIDIA kartlı denemelere ihtiyaç var.

## Kurulum

Gerekenler: Ubuntu 24.04 (x86_64), Vulkan destekli ekran kartı, 4 GB boş disk. Yönetici yetkisi, Unreal, Gazebo ya da PX4 gerekmiyor.

```bash
git clone https://github.com/mrecepaskar/robosim && cd robosim
./install.sh        # yaklaşık 1 GB indirir
```

Terminal `robosim` komutunu bulamazsa yeni bir terminal açın ya da `~/.local/bin/robosim` yazın.

## Bir dakikada uçuş

**robosim**'i masaüstünün programlar listesinden açın ya da terminale `robosim` yazın. Bir dünya ve bir araç seçip Start'a basın; PX4 hazır olunca "Take off" deyin.

![Giriş ekranı: dünyalar, araçlar, gökyüzü ve telsiz](docs/images/home.jpg)

Aynısı terminalden:

```bash
robosim city --px4 robosim_scout --no-gcs          # gündüz ve termal kameralı dron
```

Bu terminal artık PX4'ün konsolu. `Ready for takeoff!` yazınca `commander takeoff`, inmek için `commander land` yazın. Pencerede sağ fare tuşunu basılı
tutup bakın, `WASD` ile gezin. `T` sensörleri listeler; birine tıklayınca ne gördüğü açılır. QGroundControl ile uçacaksanız `--no-gcs` yazmayın.

| Deneyin | Komut |
|---|---|
| Pistte uçak | `robosim airfield --px4 robosim_trainer --no-gcs` |
| Gerçek bir uçak, X-UAV Talon ([sayıları](docs/talon.md)) | `robosim airfield --px4 robosim_talon --no-gcs` |
| Dağlar | `robosim alpine_valley --px4 x500 --no-gcs` |
| Fabrikada derinlik kameralı dron | `robosim factory_hall --px4 x500_depth --no-gcs` |
| Bütün dünyalar ve araçlar | `robosim --list` |
| Penceresiz | `robosim industrial_yard --px4 x500 --no-gcs --headless` |

## İçinde ne var?

### PX4'ün uçurduğu 36 araç
![On üç çok rotorlu, on üç uçak ve bir dikine kalkan](docs/images/vehicles.jpg)
27 gramlık nano drondan 12 m kanat açıklıklı gözlem uçağına: on üç çok rotorlu, yirmi iki uçak ve bir dikine kalkan. Her birinin ağırlığı, aerodinamiği ve kontrol
kazançları kendine ait; hepsi burada kalkıştan inişe uçuruldu. [Sayıları](docs/vehicles.md)

### On iki dünya
![Köy](docs/images/village.jpg)
Evleri, çiftliği ve parkıyla bir köy; ayrıca [şehir, gerçek yükseklik verisinden bir dağ vadisi, havaalanı, fabrika ve sanayi sahası](docs/images/worlds.jpg),
[tarlalarıyla tepelik bir arazi ve biçerdöverlerin çalıştığı hasat zamanı bir ova](docs/routes.md#machines-in-the-fields),
[renkli kil tepeleri, bir yayla ve kireçtaşı tepeler](docs/grounds.md#land-that-nobody-tills).
Tarlalar, tepelik arazi, kil tepeleri ve kireçtaşı tepeler [ek paket](docs/addons.md) olarak başlangıç ekranından tek tıkla iner.
Gazebo için yaptığınız SDF dünyaları ve modelleri de açılır.

### Yıl boyunca tarlalar
![Aynı tarlalar mayısta, temmuzda, kasımda ve ocakta](docs/images/fields.jpg)
`robosim farmland`: 3 km'lik bir ova. Buğday, kanola, ayçiçeği, pancar ve mısır kendi ayında ekilir, olgunlaşır, biçilir; ıslak toprak koyulaşır, rüzgâr ekinleri dalgalandırır,
kar sürülmüş toprağın keseklerini açıkta bırakır. Kendi zemininiz için [79 tarla, çayır, toprak ve kaya yüzeyi](docs/grounds.md) hazır.

### Ek paket olarak ormanlar
![İki mevsimde dört orman](docs/images/forests.jpg)
Türkiye'nin sekiz ormanı ve 58 ağaç türü, yılın her ayında; [gerçek dron görüntüleriyle](docs/trees.md#beside-real-pictures) yan yana konarak yapıldı. Büyük oldukları için her biri
[ayrı iner](docs/addons.md): pencereden ya da `robosim packs` ile.

### Kurmak için 220 model
![Kütüphanedeki bütün modeller](docs/images/library_all.jpg)
Vernikli boyası, camı ve iç döşemesi olan arabalar, dal dal büyütülmüş ağaçlar, evler, yollar, trafik levhaları, gece yanan sokak lambaları, çitler, kayalar, rüzgâr
türbinleri, yarış kapıları. Dünyaya sürükleyin ya da tek satırla yazın: [modeller](docs/models.md).

### Robotun hissettiği hava
![Aynı sokak: açık, sisli, yağmurlu, karlı, gece ve akşam](docs/images/weather.jpg)
Sis ve yağmur kameranın ve LiDAR'ın menzilini kısaltır, [rüzgâr](docs/wind.md) aracı iter, soğuk pili zayıflatır. [Hava](docs/weather.md)

### Gerçek bir yerin gökyüzü
![Farklı bulutlarla on iki gökyüzü](docs/images/clouds.jpg)
Rüzgârla giden 24 [bulut türü](docs/clouds.md). `robosim sky Ankara --date 2024-06-15 --hour 14 --set` dünyaya o günün havasını verir; tarih yoksa
o mevsimde orada olağan olanı.

### Kusurlarıyla kameralar
![Aynı dronun gündüz ve termal kamerası](docs/images/day_thermal.jpg)
![Dört kızılötesi bant](docs/images/infrared.jpg)
![Kir, çatlak, bozulma, buğu](docs/images/lens.jpg)
Lens, odak, pozlama, gürültü, kir ve çatlak [çalışırken](docs/camera.md) ayarlanır. [Kızılötesi](docs/infrared.md) güneşi, gökyüzünü, rüzgârı ve yağmuru
hesaba katar. Her kamera [yayınlanabilir ve kaydedilebilir](docs/video.md).

### Bozulabilen sensörler
![Şehirde sekiz noktadan alınmış LiDAR ölçümlerinin birleşimi](docs/images/lidar.jpg)
LiDAR, derinlik, radar, sonar, olay kamerası, GNSS, IMU ve [dahası](docs/sensors.md). GNSS'i karıştırın, IMU'yu kaydırın, uçuşta motor durdurun, pili bitirin.

### Her şey tek pencerede
![Parçalarına ayrılmış bir model ve ona eklenen kamera](docs/images/parts.jpg)
Dünyayı fareyle kurun, modeli parçalarına ayırın, ona sensör, eklem, lamba ya da telsiz ekleyin, her değeri değiştirin ve kendi modeliniz olarak saklayın. Konuların grafiğini çizin,
mesaj gönderin, cisimleri itin; temasları, çarpışma şekillerini, rüzgârı ve telsiz bağlantılarını görün. [Pencere](docs/editor.md)

### Kopabilen telsiz bağlantısı
Gerçek modülün gücü, frekansı, anteni ve yayın süresiyle telemetri telsizi: mesafe, duvar, tepe, başka vericiler ve karıştırıcılar paket kaybettirir, PX4 yer istasyonunu dışarıda olduğu gibi
kaybeder. ESP32'den RFD900x'e on modül hazır. [Telsiz](docs/radio.md)

### Eğitim verisi
Maskeli, derinlikli, YOLO ve COCO kutulu görüntüleri kendisi üretir. [Eğitim verisi](docs/dataset.md)

### Yapay zekâ ajanı da kullanabilir
![Ajan dronun önüne beş kırmızı blok dizdi](docs/images/agent.jpg)
*"Dronun önüne beş kırmızı blok diz ve kalk."* Ajanınıza, örneğin Claude Code'a şunu söyleyin: *"Bu depodaki simülatörü kur ve kendini ona bağla."*
Adımlar [AGENTS.md](AGENTS.md) içinde, ayrıntılar [docs/ai_agents.md](docs/ai_agents.md) içinde.

## Neden yalnızca Gazebo değil?

Gazebo fizikte ve arayüzlerinde iyi, o yüzden ikisi de duruyor: SDF modelleriniz, konularınız ve `ros_gz_bridge` aynen çalışır. Gazebo'nun
[127 örnek dünyasından 123'ü](docs/gazebo_parity.md) 0,1 mm'ye kadar aynı davranıyor. robosim'in eklediği, kameranın dışarıda karşılaştıkları: ışık, hava,
arızalar, kalabalık yerler. Bir de başka hiçbir şey istemeyen bir paket.

## Bilmeniz gerekenler

- Ubuntu 22.04'te çalışmaz (glibc 2.39 gerekiyor). Windows ve macOS'ta da çalışmaz.
- Fizik Gazebo'nun: DART, isteyene [MuJoCo, Jolt ve Bullet](docs/physics.md). `robosim test twenty` ile her biri kendi PX4'üyle yirmi uçak aynı gökte uçar; pencerede canlı izlemek için: `robosim show twenty`. `--ready` eklenirse uçaklar hazır bekler, onları [kendi programın](docs/scenarios.md#with-a-program-of-your-own) uçurur.
- Nedeni bulunamayan iki çökme yaşandı. Çökerse `~/.local/state/robosim` içindeki `simulator.log` ve `crash.log` dosyalarını gönderin.
- Kaldırmak için `~/.local/share/robosim` klasörünü, `~/.local/bin/robosim` ve `~/.local/share/applications/robosim.desktop` dosyalarını silin.

Kodumuz [Apache 2.0](LICENSE) lisanslı. Pakette Unreal Engine'in ve kendi lisansları olan kitaplıkların parçaları da var: [docs/licensing.md](docs/licensing.md).
Belgelerin geri kalanı İngilizce: [ilk adımlar](docs/first_steps.md), [Python](docs/python.md), [derleme](docs/building.md).
