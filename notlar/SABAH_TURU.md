# Sabah turu — 25 Aralık 2026

Gece eklenen her özelliği tek tek görmek için. Aşağıdaki komutların hepsini kendim çalıştırdım. Baştan sona yaklaşık 40 dakika; sırayla gitmek gerekmez.

## 0. Aç

Birinci terminal (drone ile birlikte açılır; bu terminal PX4 konsolu olur):

```bash
~/projects/robosim/dist/robosim/robosim industrial_yard --px4 robosim_scout --no-gcs
```

İkinci terminal (buradan ayar veriyoruz; aynı ayarların çoğu pencerede de var):

```bash
soyle() { GZ_IP=127.0.0.1 gz service -s /world/industrial_yard/$1/set --reqtype gz.msgs.StringMsg --reptype gz.msgs.StringMsg --timeout 3000 --req "data: '$2'"; }
soyle weather ""
```

Boş söz "şu an nasıl?" demek. Pencerede: sağ fare tuşu + `WASD` ile gezilir. Gökyüzü, sıcaklık, rüzgâr ve güneş paneli **hiçbir şey seçili değilken** sağda durur (`Esc`).

## 1. Gökyüzü (pencerede: "Sky" listesi)

```bash
soyle weather "sky=partly_cloudy"
soyle weather "sky=overcast"
soyle weather "sky=fog"
soyle weather "sky=storm"
soyle weather "sky=clear"
```

16 hazır durum var: açık, az / parçalı / çok bulutlu, kapalı, pus, sis, yoğun sis, çisenti, yağmur, sağanak, fırtına, kar, tipi… Sis LiDAR ve derinlik kamerasını da kısaltır; fırtınada şimşek çakar, gök gürültüsü uzaklığına göre sonra gelir.

## 2. Sıcaklık

```bash
soyle weather "sky=rain"
soyle temperature "ground=-5"
soyle temperature "to=10 in=60"
soyle temperature "ground=15 swing=8 day=300 sun=yes"
soyle temperature "ground=15 swing=0 sun=no"
soyle weather "sky=few_clouds"
```

İkinci satırda yağmur kara döner; üçüncüde 60 saniyede 10 dereceye ısınır ve kar yağmura döner; dördüncüde bir gün 5 dakikada geçer, sıcaklık ve güneş birlikte değişir. Yükseldikçe her kilometrede 6,5 derece soğur (`lapse`). Hava yoğunluğu, barometre, pil ve termal kamera bunu hisseder.

## 3. Ses

Kulaklığını tak. Birinci terminalde `commander takeoff` yaz: pervane sesi motorların gerçek devrinden gelir. Yaklaş, uzaklaş, geçişte Doppler'i dinle.

```bash
soyle sound "model=barrel_01_0 kind=siren level=95"
soyle sound "model=barrel_01_0 kind=none"
soyle sound "volume=0.5"
```

Pencerede: nesneyi seç, ayarlarında "Sound". Hepsini kapatmak: menüde "Sound".

## 4. Kendi kendine giden araç

Pencerede kütüphaneden "Vehicles" altındaki `robosim_van` modelini boş bir yere bırak, seçiliyken `R`'ye bas, yere birkaç nokta tıkla, ilk noktaya dönüp kapat. Komutla (adı pencerede `robosim_van_0` ise):

```bash
soyle route "model=robosim_van_0 points=\"7,-9 7,5 -12,5 -12,-9\" speed=6"
soyle route "model=robosim_van_0"
soyle route "stop=robosim_van_0"
```

Hazır görmek için: `~/projects/robosim/dist/robosim/robosim city`; parkın çevresinde bir kamyonet kendiliğinden dolaşır. Motor sesi hızına göre değişir. Önüne bir şey bırakırsan bekler ve neyi beklediğini söyler (`before=`).

## 5. Kamera yayını ve kayıt

Pencerede `T` konuları açar; bir kamera konusuna tıklayınca görüntüsü gelir ve dünyada ne gördüğü mavi çizgilerle gösterilir. Görüntüde "Live" yayının adresini verir, "Rec" sesli film çeker (`~/robosim/videos`).

```bash
ffplay -fflags nobuffer rtsp://127.0.0.1:8554/robosim_scout_0/day
ffplay -fflags nobuffer rtsp://127.0.0.1:8554/robosim_scout_0/thermal/h265
xdg-open http://127.0.0.1:8554/
soyle video "camera=day to=~/robosim/videos/deneme.mp4 codec=h265 sound=yes"
soyle video "stop=all"
soyle video "camera=day to=rtp://127.0.0.1:5600 codec=h264"
soyle video "stop=all"
```

Aynı adla ikinci kez çekersen "dosya zaten var" der; var olan filmin üstüne yazmaz. Son yayın QGroundControl içindir ("UDP h.264", kapı 5600). H.264, H.265, Motion JPEG, ham YUV; RTSP, RTP, MPEG-TS, HTTP. Ubuntu'nun VLC paketinde RTSP yok; ffplay kullan ya da VLC'ye `.mjpeg` adresini ver.

## 6. Kamera ve lens (pencerede: görüntüde "Lens")

```bash
soyle camera "camera=day fov=40"
soyle camera "camera=day fov=90 k1=-0.25 k2=0.05"
soyle camera "camera=day vignetting=0.6 aberration=3 rolling=0.02"
soyle camera "camera=day f_number=1.8 focus=5"
soyle camera "camera=day dirt=0.5 scratches=0.5 crack=0.6 dead=0.001"
soyle camera "camera=day reset"
```

## 7. Kızılötesi: NIR, SWIR, MWIR, LWIR

```bash
soyle camera "camera=thermal palette=ironbow"
soyle camera "camera=thermal band=mwir"
soyle camera "camera=thermal band=swir"
soyle camera "camera=thermal band=nir"
soyle camera "camera=thermal reset"
```

LWIR ve MWIR sıcaklığı, SWIR ve NIR yansıyan güneşi görür. Uçan drone'un motorları ve giden kamyonetin kaputu ile lastikleri ısınır.

## 8. Sensör hataları, pil, motor arızası

```bash
soyle sensor ""
soyle sensor "sensor=robosim_scout_0/navsat_sensor accuracy=5"
soyle sensor "sensor=robosim_scout_0/navsat_sensor clear"
soyle battery "model=robosim_scout_0 cells=4 capacity=5 charge=0.6 temperature=-10"
soyle motor "model=robosim_scout_0 motor=1 thrust=0.8 vibration=5"
soyle motor "model=robosim_scout_0 good=yes"
```

`motor=1 speed=0` havada bir motoru durdurur; dört pervaneli drone düşer.

## 9. Hepsini yapay zekâ ajanıyla

```bash
claude mcp add robosim -- ~/projects/robosim/dist/robosim/robosim mcp
```

Yeni bir Claude oturumunda örneğin: "Avluyu keşif drone'uyla aç, 10 metreye kalk, havayı fırtınaya çevir, termal kameranın filmini H.265 ile çek, sonra motorlardan birini boz ve ne olduğunu anlat."

## 10. Tablolar

- Gazebo'da ne var, bizde ne var, nasıl denendi: [docs/gazebo_parity.md](../docs/gazebo_parity.md)
- Öteki simülatörler, neyi aldık, neyi neden almadık: [docs/other_simulators.md](../docs/other_simulators.md)
- Ayrıntılar: [hava](../docs/weather.md) · [ses](../docs/sound.md) · [kamera](../docs/camera.md) · [yayın](../docs/video.md) · [kızılötesi](../docs/infrared.md) · [sensörler](../docs/sensors.md) · [rotalar](../docs/routes.md)
