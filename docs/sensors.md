# Sensors

Every sensor publishes the topics and messages of Gazebo Harmonic, so `ros_gz_bridge` and PX4 work as they do there.
They are switched on in every world; a world file does not have to load any system for them.

| Sensor (SDF type) | Made by | Checked against |
|---|---|---|
| `imu`: accelerometer, gyroscope, orientation | Gazebo's system, with the vibration of the propellers by robosim | rest, free fall, an arm that turns; real flights ([realism.md](realism.md)) |
| `magnetometer` (compass) | robosim, after Gazebo's system | strength, declination and inclination in Zurich, within the 10 degree table that Gazebo and PX4 use |
| `navsat` (GNSS) | robosim | position and speed on a circle; satellites and error between walls |
| `altimeter` | Gazebo's system | free fall; noise |
| `air_pressure` (barometer) | robosim | standard atmosphere, at the elevation of the world |
| `air_speed` (pitot tube) | robosim | with wind, and on a turning arm |
| `force_torque` | Gazebo's system | a weight on an arm |
| `contact` | Gazebo's system | a box on the ground |
| `logical_camera` | Gazebo's system | distance of a model |
| `gpu_lidar`, `lidar` | robosim, rays on the CPU | distances to known shapes, rate, noise |
| `segmentation` | robosim, rays on the CPU | Gazebo's image: the same number of pixels for each label |
| `boundingbox_camera` (`2d`, `full_2d`, `3d`) | robosim, rays on the CPU | Gazebo's boxes, within 1 pixel |
| `thermal` and infrared: NIR, SWIR, MWIR, LWIR | robosim, rays on the CPU | temperatures of the world file; Planck's law: [infrared.md](infrared.md) |
| `camera` | Unreal, lens and noise by the core | known colours, `camera_info` |
| `depth_camera`, `rgbd_camera`, with point clouds | Unreal; lens, noise, smoke, fog, drops and flakes by the core | a known wall, with smoke, snow and fog before it |
| `optical_flow` of PX4's models | robosim, from geometry | flights of the x500 without GPS |
| `dvl` (Doppler velocity log) | robosim, rays on the CPU | Gazebo's messages, speeds within 0.001 m/s |
| `wide_angle_camera`, `triggered` cameras | Unreal, lens by the core | fisheye: Gazebo's pixels |
| `radar`, which Gazebo does not have | robosim, rays on the CPU | metal balls: place, speed, cross section, loss in rain |
| event camera, motion camera, sonar, imaging sonar, which Gazebo does not have | robosim, rays on the CPU | edges and walls at known places |
| microphone, which Gazebo does not have | robosim | pitch, level, Doppler shift: [sound.md](sound.md) |
| battery | robosim | charge, voltage and heat of a known load |

The tests are `tests/sensor_test.cpp`, `labels_test.cpp`, `lens_test.cpp`, `lidar_test.cpp`, `dvl_test.cpp`, `wide_test.cpp`, `radar_test.cpp`, `vibration_test.cpp`, `smoke_test.cpp`, `drops_test.cpp`,
`camera_test.cpp`, `infrared_test.cpp`, `faults_test.cpp` (battery too), `hearing_test.cpp` and `extra_test.cpp`.
Cameras have settings of their own: [camera.md](camera.md); films and streams: [video.md](video.md).

## Differences from Gazebo

- An IMU feels the propellers of its vehicle, as strongly as on a real X500; `<robosim:vibration>0</robosim:vibration>` in the sensor, or the
  environment variable `ROBOSIM_VIBRATION=0`, gives Gazebo's smooth motors back.
- The barometer and the pitot tube know the elevation of the world. Gazebo takes the ground for the level of the sea unless
  the sensor has a `<reference_altitude>`, which also counts here.
- The pitot tube feels the [wind](wind.md), turbulence included, and the speed of the place where it sits.
- `<distortion>` and `<lens><intrinsics>` follow OpenCV and ROS: the numbers in `camera_info` describe the image exactly. The
  corners stay filled, because the picture is drawn larger and then bent.
- Everything except `camera`, `depth_camera` and `rgbd_camera` also works with `--headless` and without a graphics card.
- Point clouds of LiDARs carry the `label` and the `instance` of what was hit when the world has labels.
- A thermal camera sees one temperature per visual; an image with a heat pattern counts with its mean.
- Optical flow is computed from the motion and the ground, not from images. It is therefore better than a real sensor above
  plain ground or in the dark.

## Rain on the lens

Before every colour camera of a robot is a small glass, and when it rains drops land on it. In the window of robosim there are none: that is
the naked eye. `<robosim:glass>` tells how many millimetres of the glass the picture shows, from the left to the right. The smaller it is, the
larger the drops look; 0 is a camera that stays dry.

```xml
<camera xmlns:robosim="https://github.com/mrecepaskar/robosim"> <robosim:glass>30</robosim:glass> ... </camera>   <!-- unless given: 12 -->
```

A lens close behind its glass sees little of it: about 2 · d · tan(fov / 2), where d is the distance from the glass to the lens opening. While it
runs, the setting `glass` of the camera changes it and wipes the glass ([camera.md](camera.md)).

As many come as the rain, the wind and the motion bring: many when the camera flies fast, looks up or into the [wind](wind.md), few when it
hovers and looks ahead, none below a roof. Their sizes are those of rain. Large ones splash, and more so in fast flight. The camera looks
far away, so a drop on its glass is out of focus: a soft place with the world upside down in it, dark above and bright below, never a sharp bead. An
open aperture (`f_number`) makes it softer. Drops join, the wind pushes them from the middle to the sides, the heavy ones run down and leave a trail. They
dry slowly: a drop 2 mm wide takes about two minutes in fast flight, ten in light wind.

Below 0 degrees water on the glass freezes: a drop 2 mm wide in about 7 s at -20 degrees, 50 s at -3. Ice grows by itself where water comes in the cold:

- in [freezing rain](weather.md#temperature) it becomes a bumpy clear sheet; a minute of heavy rain in fast flight blinds the camera,
- in fog below 0 degrees the droplets of the cloud freeze where they hit and make milky rime, a few tenths of a millimetre a minute,
- snow does not stick. Above 0 degrees the ice thaws and the water runs off.

The setting `ice` ([camera.md](camera.md)) puts ice there at once. All of it is in the topic and in the [training data](dataset.md). Nothing wipes the glass.
Not there: a heated glass, ice on wings.

## Falling rain

Drops are drawn as a camera with 1/100 s sees them: a few centimetres long, faint, and hardly visible before a bright sky. How many there are of each size
is Marshall and Palmer's law (1948), how fast they fall Atlas' (1973); the wind and the speed of the camera slant them. What is farther than about 8 m is haze.

## Radar

```xml
<sensor name="radar" type="custom" gz:type="radar" xmlns:gz="http://gazebosim.org/schema">
  <update_rate>15</update_rate><topic>/radar</topic>
  <gz:radar>                                             <!-- all of it is optional; these are the defaults -->
    <horizontal_fov>2.0944</horizontal_fov><vertical_fov>0.35</vertical_fov>
    <min_range>0.5</min_range><max_range>150</max_range>
    <reach>100</reach>                                   <!-- so far it sees a thing with 1 m² of cross section -->
    <max_speed>50</max_speed>                            <!-- faster ones fold over, as in a real radar -->
    <range_resolution>0.4</range_resolution><speed_resolution>0.1</speed_resolution>
    <horizontal_resolution>0.035</horizontal_resolution><vertical_resolution>0.0875</vertical_resolution>
    <fading>true</fading>                                <!-- echoes change from scan to scan -->
    <noise><range>0</range><speed>0</speed><angle>0</angle></noise>  <!-- standard deviations -->
  </gz:radar>
</sensor>
```

It publishes a `PointCloudPacked` (in ROS 2 a `PointCloud2`) with `x`, `y`, `z`, `velocity` (m/s along the line of sight,
negative when the thing comes nearer), `rcs` (dBsm) and `snr` (dB, 13 and more). Turning parts have their own speeds.
Rain weakens it after ITU-R P.838 at 77 GHz; fog, smoke and dry snow do not. Not there: mirror flashes of flat plates and
corners, ghosts by a second reflection, echoes of the rain itself, and other radars that disturb it.

## Errors of real sensors

Sensors are as good as their `<noise>` says, unless they are told to err:

```xml
<sensor name="imu" type="imu"> ... <robosim:errors gyro_bias="0.3 0 -0.2" accel_drift="0.002" warms="20"/> </sensor>
```

| Sensor | Keys |
|---|---|
| all of these | `dead`: it says nothing |
| all but `imu` and `magnetometer` | `stuck`: it repeats itself |
| `imu` | `accel_bias` (m/s²), `gyro_bias` (degrees/s), `accel_scale`, `gyro_scale` (%), `misalignment` (degrees), `accel_range` (g), `gyro_range` (degrees/s), `accel_drift`, `gyro_drift` (for each kelvin away from 25 °C), `warms` (so many kelvin by itself, within minutes) |
| `navsat` | `accuracy` (m), `satellites` (at most), `jamming` (dB), `spoof` (metres east, north, up), `delay` (s) |
| `air_pressure` | `bias` (Pa), `drift` (Pa/K), `wander` (Pa/h), `airspeed` (share of the dynamic pressure that gets in) |
| `air_speed` | `bias` (Pa), `scale` (%), `blocked` (0 to 1), `ice` (freezes in cold wet air), `heater` |
| `magnetometer` | `iron` (µT, three numbers), `soft` (%), `motors` (µT at full throttle) |

While it runs: "Settings" of the model in the window, the service `sensor` ([services.md](services.md)) with `sensor=MODEL/SENSOR`, or `set_sensor` of
AI agents; `reset` brings back what the model says, `clear` makes the sensor good.

A `navsat` counts the satellites that it sees past walls and roofs, and gets worse with fewer; indoors it has no fix. Satellites stand in a fixed usual
pattern, not where they are today. PX4 v1.18 does not read their number from Gazebo's messages, only the position with its error.

## Battery

```xml
<model name="drone"> <robosim:battery cells="4" capacity="5" charge="1" temperature="20"/> ... </model>
```

`cells` in series, `capacity` (Ah), `charge` (0 to 1), `resistance` (mΩ of a cell), `temperature` (°C, unless given that of the air), `idle` (W of the
electronics), `efficiency` (of the motors), `push` (whether an empty battery stops them). The work of the motors, of multicopters and of [aeroplanes](aircraft.md), or of the wheels empties it, its voltage sags with
the current, it warms up by itself and gives less in the cold. The state is on `/model/MODEL/battery/NAME/state`. The service is `battery`.
PX4 is told of it by MAVLink (`BATTERY_STATUS`), so its warnings, what it does then (`COM_LOW_BAT_ACT`) and its log come from this battery: `robosim --px4` sees to that for
vehicles whose model has a `robosim:battery`. With a PX4 that you start yourself: `px4=0` (its instance) in the service `battery`, and `SIM_BAT_DRAIN` 0, or PX4 has two.
Gazebo's `LinearBattery` works as well.

## Event camera

It tells only which pixels got brighter or darker, and when. `<sensor type="custom" gz:type="event_camera">` with a `<camera>` as usual and in it
`<robosim:events threshold="0.2" threshold_noise="0.03" refractory="0.001" noise="0.1"/>`: the step of the logarithm of brightness that makes an event and how it varies from pixel to
pixel; the rest after an event (s); false events a second and pixel. `<update_rate>`, 200 unless given, is how often it looks; the times of events lie between.

TOPIC is a `PointCloudPacked` with `x`, `y`, `t` (ns after the header), `polarity` (1 or -1), TOPIC`/image` a picture of the last ones.
It sees colours and shadows but no textures.

## Motion camera

`<sensor type="custom" gz:type="motion_camera">` with a `<camera>`: the true optical flow of every pixel, for training and for checking an algorithm.
TOPIC (`/flow`) is an image of three floats: pixels to the right, pixels down, both since the previous picture, and the distance; TOPIC`/colored` shows it.

## Sonar

```xml
<sensor name="range" type="custom" gz:type="sonar"> <topic>/range</topic> <update_rate>20</update_rate>
  <gz:sonar><fov>0.52</fov><min_range>0.2</min_range><max_range>5</max_range><resolution>0.01</resolution><noise>0.005</noise></gz:sonar></sensor>
```

An ultrasonic range finder: the nearest echo that is strong enough within its cone, as a `LaserScan` with one ray. A smooth wall that stands slanted
throws the sound away, and it hears nothing, as real ones do.

`gz:type="imaging_sonar"` is that of an underwater robot: a grey picture, each column a direction, each row a distance, with shadows and speckle.
Settings in `<gz:sonar>`: `horizontal_fov`, `vertical_fov`, `min_range`, `max_range`, `beams`, `bins`, `speckle`, `noise`. No second reflections.

## Not there

`rfid`, `wireless_transmitter` and `wireless_receiver`, which Harmonic does not have either (its radio systems work), touch skins, and
infrared pictures with textures.
