# robosim

**Gerçekçi görüntülü bir robot simülatörü, önceliği dronlar.** Görüntüyü Unreal Engine çiziyor, fiziği Gazebo hesaplıyor, aracı PX4 uçuruyor, veriyi ROS 2
okuyor. Hepsi indirip açtığınız tek bir pakette. English: [README.md](README.md)

![Şehirde bir çok rotorlu ve dağ vadisinde bir uçak, ikisini de PX4 uçuruyor](docs/images/flights.jpg)

[**Filmi izleyin**](https://github.com/mrecepaskar/robosim/releases/latest/download/robosim-film.mp4) (iki dakikadan kısa; bütün görüntüler robosim'de çekildi) · [English](https://github.com/mrecepaskar/robosim/releases/latest/download/robosim-film-en.mp4)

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

### Beş dünya
![Şehir, dağ vadisi, havaalanı, fabrika, sanayi sahası](docs/images/worlds.jpg)
Dağ vadisi gerçek yükseklik verisinden kuruldu. Gazebo için yaptığınız SDF dünyaları ve modelleri de açılır.

### Model kütüphanesi
![Kütüphaneden on bir araç ve yedi ağaç türü](docs/images/library.jpg)
Vernikli boyası, camı ve iç döşemesi olan on bir araç; dal dal büyütülmüş, yapraklıları gerçek yaprak taramalı yedi ağaç türü. Kendi dünyanıza tek
satırla ya da editörden koyarsınız: [modeller](docs/models.md).

### Robotun hissettiği hava
![Aynı sokak: açık, sisli, yağmurlu, karlı, gece ve akşam](docs/images/weather.jpg)
Sis ve yağmur kameranın ve LiDAR'ın menzilini kısaltır, [rüzgâr](docs/wind.md) aracı iter, soğuk pili zayıflatır. [Hava](docs/weather.md)

### Kusurlarıyla kameralar
![Aynı dronun gündüz ve termal kamerası](docs/images/day_thermal.jpg)
![Dört kızılötesi bant](docs/images/infrared.jpg)
![Kir, çatlak, bozulma, buğu](docs/images/lens.jpg)
Lens, odak, pozlama, gürültü, kir ve çatlak [çalışırken](docs/camera.md) ayarlanır. [Kızılötesi](docs/infrared.md) güneşi, gökyüzünü, rüzgârı ve yağmuru
hesaba katar. Her kamera [yayınlanabilir ve kaydedilebilir](docs/video.md).

### Bozulabilen sensörler
![Şehirde sekiz noktadan alınmış LiDAR ölçümlerinin birleşimi](docs/images/lidar.jpg)
LiDAR, derinlik, radar, sonar, olay kamerası, GNSS, IMU ve [dahası](docs/sensors.md). GNSS'i karıştırın, IMU'yu kaydırın, uçuşta motor durdurun, pili bitirin.

### Görüntünün içinde editör
![Kamera, derinlik, etiket ve LiDAR noktalarıyla editör](docs/images/editor.jpg)
Modelleri dünyaya sürükleyin, taşıyın, her ayarı değiştirin, konuların grafiğini çizin. [Editör](docs/editor.md)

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
- Fizik Gazebo'nun (DART). Aynı anda birden çok PX4 aracı henüz denenmedi.
- Nedeni bulunamayan iki çökme yaşandı. Çökerse `~/.local/state/robosim` içindeki `simulator.log` ve `crash.log` dosyalarını gönderin.
- Kaldırmak için `~/.local/share/robosim` klasörünü ve `~/.local/bin/robosim` dosyasını silin.

Kodumuz [Apache 2.0](LICENSE) lisanslı. Pakette Unreal Engine'in ve kendi lisansları olan kitaplıkların parçaları da var: [docs/licensing.md](docs/licensing.md).
Belgelerin geri kalanı İngilizce: [ilk adımlar](docs/first_steps.md), [Python](docs/python.md), [derleme](docs/building.md).
