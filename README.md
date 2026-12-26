# robosim

**A robot simulator with a realistic picture, for drones first.** Unreal Engine draws it, Gazebo's physics moves it, PX4 flies it, and ROS 2
reads it. It is one package that you download and open. Türkçe: [README.tr.md](README.tr.md)

![A multicopter in the city and an aeroplane in an alpine valley, both flown by PX4](docs/images/flights.jpg)

[**Watch the film**](https://github.com/mrecepaskar/robosim/releases/latest/download/robosim-film-en.mp4) (under two minutes; everything in it was filmed in robosim) · [Türkçe](https://github.com/mrecepaskar/robosim/releases/latest/download/robosim-film.mp4)

> Early work by one person, tried on one computer (Ubuntu 24.04, AMD graphics). Please try it and
> [say what is missing or broken](https://github.com/mrecepaskar/robosim/issues). Reports from NVIDIA cards are worth the most.

## Install

You need Ubuntu 24.04 on x86_64, a graphics card with a Vulkan driver, and 4 GB of free disk space. You do not need root, Unreal, Gazebo or PX4.

```bash
git clone https://github.com/mrecepaskar/robosim && cd robosim
./install.sh        # fetches about 1 GB
```

If your terminal does not find `robosim` afterwards, open a new one or write `~/.local/bin/robosim`.

## Fly in one minute

```bash
robosim city --px4 robosim_scout --no-gcs          # a multicopter with a day and a thermal camera
```

The terminal is now PX4's console. When it says `Ready for takeoff!`, type `commander takeoff`, and `commander land` to come down. In the window, hold
the right mouse button to look around and fly with `WASD`; `T` lists the sensors, and a click on one shows what it sees. Leave out `--no-gcs`
when you fly with QGroundControl.

| Try | Command |
|---|---|
| An aeroplane on a runway | `robosim airfield --px4 robosim_trainer --no-gcs` |
| A real one, the X-UAV Talon ([its numbers](docs/talon.md)) | `robosim airfield --px4 robosim_talon --no-gcs` |
| The mountains | `robosim alpine_valley --px4 x500 --no-gcs` |
| A drone with a depth camera, in a hall | `robosim factory_hall --px4 x500_depth --no-gcs` |
| All worlds and vehicles | `robosim --list` |
| Without a window | `robosim industrial_yard --px4 x500 --no-gcs --headless` |

More in the [first steps](docs/first_steps.md).

## What is in it

### Five worlds
![City, alpine valley, airfield, factory hall, industrial yard](docs/images/worlds.jpg)
The valley is made from real height data. Your own SDF worlds and models from Gazebo open, too.

### A library of models
![Eleven cars and seven kinds of trees from the library](docs/images/library.jpg)
Eleven vehicles with clear coat, glass and an interior, and seven kinds of trees grown branch by branch, the broadleaf ones
with scans of real leaves. Put them into your own worlds with one line or from the editor: [models](docs/models.md).

### Weather that the robot feels
![The same street in clear weather, fog, rain, snow, at night and in the evening](docs/images/weather.jpg)
Fog and rain shorten what cameras and LiDARs see, [wind](docs/wind.md) pushes the vehicle, and cold drains the battery. [Weather](docs/weather.md)

### Cameras with real faults
![Day camera and thermal camera of the same drone](docs/images/day_thermal.jpg)
![Four infrared bands](docs/images/infrared.jpg)
![Dirt, crack, distortion, fogged up](docs/images/lens.jpg)
Lens, focus, exposure, noise, dirt and cracks can be set [while it runs](docs/camera.md). [Infrared](docs/infrared.md) knows sun, sky, wind and rain. Every camera
can be [streamed and recorded](docs/video.md).

### Sensors that can fail
![Points of LiDAR scans from eight places in the city, put together](docs/images/lidar.jpg)
LiDAR, depth, radar, sonar, event camera, GNSS, IMU and [more](docs/sensors.md). Jam the GNSS, let the IMU drift, stop a motor in flight, empty the battery.

### An editor in the picture
![The editor with camera, depth, labels and LiDAR points](docs/images/editor.jpg)
Drag models into the world, move them, change every setting, draw curves of any topic. [The editor](docs/editor.md)

### Training data
Pictures with masks, depth and boxes for YOLO and COCO, made by itself. [Training data](docs/dataset.md)

### An AI agent can use it
![An agent has put five red blocks in front of the drone](docs/images/agent.jpg)
*"Put five red blocks in front of the drone and take off."* Tell your agent, for example Claude Code: *"Install the simulator of this repository and connect
yourself to it."* The steps are in [AGENTS.md](AGENTS.md); [docs/ai_agents.md](docs/ai_agents.md) has the rest.

## Why not just Gazebo?

Gazebo is good at physics and at its interfaces, so robosim keeps both: your SDF models, topics and `ros_gz_bridge` go on working, and
[123 of 127 of Gazebo's example worlds](docs/gazebo_parity.md) behave the same to 0.1 mm. What robosim adds is what a camera meets outside: light,
weather, faults and dense places, plus a package that needs nothing else.

## With ROS 2 and Python

```bash
source /opt/ros/jazzy/setup.bash; export GZ_IP=127.0.0.1        # needs ros-jazzy-ros-gz-bridge
ros2 run ros_gz_bridge parameter_bridge /depth_camera@sensor_msgs/msg/Image[gz.msgs.Image     # of x500_depth
```

`import robosim` steps worlds from [Python](docs/python.md), without a window and faster than real time.

## Good to know

- Ubuntu 22.04 does not work: the package needs glibc 2.39. Windows and macOS do not work either.
- Physics is Gazebo's (DART). Several PX4 vehicles at once have not been tried yet.
- It has crashed twice for a reason not found yet. Please send `simulator.log` and `crash.log` from `~/.local/state/robosim`.
- How close it comes to real flights: [realism](docs/realism.md). What is planned: [roadmap](docs/roadmap.md).
- Remove it: delete `~/.local/share/robosim` and `~/.local/bin/robosim`.

## For developers

[Build it yourself, and how it is made](docs/building.md) · [services](docs/services.md) · [aeroplanes](docs/aircraft.md) · [routes](docs/routes.md) ·
[sound](docs/sound.md) · [other simulators](docs/other_simulators.md)

Our code is under the [Apache License 2.0](LICENSE). The package holds parts of Unreal Engine and libraries with licences of their own:
[docs/licensing.md](docs/licensing.md).
