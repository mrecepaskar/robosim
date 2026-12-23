# Sensors

Every sensor publishes the topics and messages of Gazebo Harmonic, so `ros_gz_bridge` and PX4 work as they do there.
They are switched on in every world; a world file does not have to load any system for them.

| Sensor (SDF type) | Made by | Checked against |
|---|---|---|
| `imu`: accelerometer, gyroscope, orientation | Gazebo's system | rest, free fall, an arm that turns |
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
| `depth_camera`, `rgbd_camera`, with point clouds | Unreal, lens and noise by the core | a known wall |
| `optical_flow` of PX4's models | robosim, from geometry | flights of the x500 without GPS |

The tests are `tests/sensor_test.cpp`, `labels_test.cpp`, `lens_test.cpp`, `lidar_test.cpp` and `camera_test.cpp`.

## Differences from Gazebo

- The barometer and the pitot tube know the elevation of the world. Gazebo takes the ground for the level of the sea unless
  the sensor has a `<reference_altitude>`, which also counts here.
- The pitot tube feels the wind, and the speed of the place where it sits.
- `<distortion>` and `<lens><intrinsics>` follow OpenCV and ROS: the numbers in `camera_info` describe the image exactly. The
  corners stay filled, because the picture is drawn larger and then bent.
- Everything except `camera`, `depth_camera` and `rgbd_camera` also works with `--headless` and without a graphics card.
- A thermal camera sees one temperature per visual; an image with a heat pattern counts with its mean.
- Optical flow is computed from the motion and the ground, not from images. It is therefore better than a real sensor above
  plain ground or in the dark.

## Not there yet

`wide_angle_camera`, `dvl`, `sonar`, `rfid`, `wireless_transmitter` and `wireless_receiver`, `triggered` cameras, and lens flare.
(Gazebo Harmonic itself has no `sonar`, `rfid` or wireless sensors either.)
