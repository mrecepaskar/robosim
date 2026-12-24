# Sensors

Every sensor publishes the topics and messages of Gazebo Harmonic, so `ros_gz_bridge` and PX4 work as they do there.
They are switched on in every world; a world file does not have to load any system for them.

| Sensor (SDF type) | Made by | Checked against |
|---|---|---|
| `imu`: accelerometer, gyroscope, orientation | Gazebo's system, with the vibration of the propellers by robosim | rest, free fall, an arm that turns; real flights ([realism.md](realism.md)) |
| `magnetometer` (compass) | Gazebo's system | strength, declination and inclination in Zurich, within the 10 degree table that Gazebo and PX4 use |
| `navsat` (GNSS) | Gazebo's system | position and speed on a circle |
| `altimeter` | Gazebo's system | free fall; noise |
| `air_pressure` (barometer) | robosim | standard atmosphere, at the elevation of the world |
| `air_speed` (pitot tube) | robosim | with wind, and on a turning arm |
| `force_torque` | Gazebo's system | a weight on an arm |
| `contact` | Gazebo's system | a box on the ground |
| `logical_camera` | Gazebo's system | distance of a model |
| `gpu_lidar`, `lidar` | robosim, rays on the CPU | distances to known shapes, rate, noise |
| `segmentation` | robosim, rays on the CPU | Gazebo's image: the same number of pixels for each label |
| `boundingbox_camera` (`2d`, `full_2d`, `3d`) | robosim, rays on the CPU | Gazebo's boxes, within 1 pixel |
| `thermal` | robosim, rays on the CPU | temperatures of the world file |
| `camera` | Unreal, lens and noise by the core | known colours, `camera_info` |
| `depth_camera`, `rgbd_camera`, with point clouds | Unreal; lens, noise, smoke, fog, drops and flakes by the core | a known wall, with smoke, snow and fog before it |
| `optical_flow` of PX4's models | robosim, from geometry | flights of the x500 without GPS |
| `dvl` (Doppler velocity log) | robosim, rays on the CPU | Gazebo's messages, speeds within 0.001 m/s |
| `wide_angle_camera`, `triggered` cameras | Unreal, lens by the core | fisheye: Gazebo's pixels |
| `radar`, which Gazebo does not have | robosim, rays on the CPU | metal balls: place, speed, cross section, loss in rain |

The tests are `tests/sensor_test.cpp`, `labels_test.cpp`, `lens_test.cpp`, `lidar_test.cpp`, `dvl_test.cpp`, `wide_test.cpp`, `radar_test.cpp`, `vibration_test.cpp`, `smoke_test.cpp`, `drops_test.cpp` and `camera_test.cpp`.

## Differences from Gazebo

- An IMU feels the propellers of its vehicle, as strongly as on a real X500; `<robosim:vibration>0</robosim:vibration>` in the sensor, or the
  environment variable `ROBOSIM_VIBRATION=0`, gives Gazebo's smooth motors back.
- The barometer and the pitot tube know the elevation of the world. Gazebo takes the ground for the level of the sea unless
  the sensor has a `<reference_altitude>`, which also counts here.
- The pitot tube feels the [wind](wind.md), turbulence included, and the speed of the place where it sits.
- `<distortion>` and `<lens><intrinsics>` follow OpenCV and ROS: the numbers in `camera_info` describe the image exactly. The
  corners stay filled, because the picture is drawn larger and then bent.
- Everything except `camera`, `depth_camera` and `rgbd_camera` also works with `--headless` and without a graphics card.
- A thermal camera sees one temperature per visual; an image with a heat pattern counts with its mean.
- Optical flow is computed from the motion and the ground, not from images. It is therefore better than a real sensor above
  plain ground or in the dark.

## Rain on the lens

Before every colour camera of a robot is a small glass, and when it rains drops land on it. In the window of robosim there are none: that is
the naked eye. `<robosim:glass>` tells how wide the glass is in millimetres. The smaller it is, the larger the drops look; 0 is a camera
that stays dry.

```xml
<camera xmlns:robosim="https://github.com/mrecepaskar/robosim"> <robosim:glass>30</robosim:glass> ... </camera>   <!-- unless given: 12 -->
```

As many come as the rain, the wind and the motion bring: many when the camera flies fast, looks up or into the [wind](wind.md), few when it
hovers and looks ahead, none below a roof. Their sizes are those of rain. They lie out of focus, run down, join, and dry within about
20 s. They are in the topic and in the [training data](dataset.md). Nothing wipes the glass.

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

## Not there yet

`sonar`, `rfid`, `wireless_transmitter` and `wireless_receiver`, event cameras, and lens flare.
(Gazebo Harmonic itself has no `sonar`, `rfid` or wireless sensors either.)
