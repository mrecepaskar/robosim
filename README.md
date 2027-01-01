# robosim

**A robot simulator with a realistic picture, for drones first.** Unreal Engine draws it, Gazebo's physics moves it, PX4 flies it, and ROS 2
reads it. It is one package that you download and open. Türkçe: [README.tr.md](README.tr.md)

![A multicopter in the city and an aeroplane in an alpine valley, both flown by PX4](docs/images/flights.jpg)

[**Watch the film**](https://github.com/mrecepaskar/robosim/releases/download/v0.4.0/robosim-film.mp4) (two minutes, in Turkish; everything in it was filmed in robosim) · [An earlier one in English](https://github.com/mrecepaskar/robosim/releases/download/v0.1.2/robosim-film-en.mp4)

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

Start **robosim** from the programs of your desktop, or type `robosim`. Choose a world and a vehicle and press Start; when PX4 is ready, press "Take off".

![The start screen: worlds, vehicles, sky and radio](docs/images/home.jpg)

The same from a terminal:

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

### 36 vehicles that PX4 flies
![Thirteen multicopters, thirteen aeroplanes and one that takes off upright](docs/images/vehicles.jpg)
From a nano drone of 27 g to an observer of 12 m span: thirteen multicopters, thirteen aeroplanes and one that takes off upright, each with its own weight,
aerodynamics and gains, each flown here from take-off to landing. [Their numbers](docs/vehicles.md)

### Twenty worlds
![Village](docs/images/village.jpg)
A village with houses, a farm and a park, a [city, an alpine valley from real height data, an airfield, a factory hall, an industrial yard](docs/images/worlds.jpg) and
a highland pasture come with robosim. The others are in [three add-ons](docs/addons.md), one click away on the start screen: **atmosphere**, **land** and **water**.
Your own SDF worlds and models from Gazebo open, too.

### Land, as an add-on
![Dunes, a canyon, a glacier and an extinct volcano](docs/images/bare_land.jpg)
[Dunes, a canyon, a glacier, an extinct volcano, clay badlands and limestone hills](docs/grounds.md#land-that-nobody-tills), shaped by running water, wind and ice,
hill country with its village, and a plain at harvest with [combines and ploughs at work](docs/routes.md#machines-in-the-fields).

### Water, as an add-on
![A coast, a mountain lake, a waterfall and a delta](docs/images/water.jpg)
A [coast, a mountain lake, a river with a waterfall, a delta](docs/water.md). Waves follow the wind and break on the beach, the sun glitters on them as it was measured from aircraft,
and the bed shows only where it is shallow.

### Fields through the year
![The same fields in May, July, November and January](docs/images/fields.jpg)
`robosim farmland`: 3 km of a plain where wheat, rape, sunflowers, beet and maize are sown, ripen and are cut in their months, wet soil turns dark, wind runs through the crops
and snow leaves the clods of ploughed land bare. [85 surfaces of fields, meadows, soils and rocks](docs/grounds.md) for grounds of your own.

### Forests, as add-ons
![Four forests at two times of the year](docs/images/forests.jpg)
Eight forests of Turkey and 58 kinds of trees through the whole year, set beside [real pictures from drones](docs/trees.md#beside-real-pictures). They are large, so each is
[a download of its own](docs/addons.md), in the window or with `robosim packs`.

### 220 models to build with
![All models of the library](docs/images/library_all.jpg)
Cars with clear coat, glass and an interior, trees grown branch by branch, houses, roads, traffic signs, street lamps that shine at night, fences, rocks,
wind turbines, racing gates. Drag them into the world, or name them in one line: [models](docs/models.md).

### Weather that the robot feels
![The same street in clear weather, fog, rain, snow, at night and in the evening](docs/images/weather.jpg)
Fog and rain shorten what cameras and LiDARs see, [wind](docs/wind.md) pushes the vehicle, and cold drains the battery. [Weather](docs/weather.md)

### The sky of a real place
![Twelve skies with different clouds](docs/images/clouds.jpg)
24 [kinds of clouds](docs/clouds.md) that go with the wind. `robosim sky Ankara --date 2024-06-15 --hour 14 --set` gives the world the weather of that
day; without a date, what is usual there in this season.

### Cameras with real faults
![Day camera and thermal camera of the same drone](docs/images/day_thermal.jpg)
![Four infrared bands](docs/images/infrared.jpg)
![Dirt, crack, distortion, fogged up](docs/images/lens.jpg)
Lens, focus, exposure, noise, dirt and cracks can be set [while it runs](docs/camera.md). [Infrared](docs/infrared.md) knows sun, sky, wind and rain. Every camera
can be [streamed and recorded](docs/video.md).

### Sensors that can fail
![Points of LiDAR scans from eight places in the city, put together](docs/images/lidar.jpg)
LiDAR, depth, radar, sonar, event camera, GNSS, IMU and [more](docs/sensors.md). Jam the GNSS, let the IMU drift, stop a motor in flight, empty the battery.

### Everything in one window
![A model taken apart, with a camera that was added to it](docs/images/parts.jpg)
Build worlds with the mouse, take a model apart, add sensors, joints, lamps or a radio to it, change every value and keep it as your own model. Draw curves of any
topic, send messages, push bodies, see contacts, collision shapes, wind and radio links. [The window](docs/editor.md)

### Radio links that can break
A telemetry radio with power, frequency, antenna and air time of the real module: distance, walls, hills, other senders and jammers cost packets, and PX4 loses its ground station
as it would outside. Ten modules are there, from ESP32 to RFD900x. [Radio](docs/radio.md)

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

`robosim test survey` flies a mission in several winds and weathers and tells what passed; a program of your own can do the flying, also of [many vehicles at once](docs/scenarios.md#with-a-program-of-your-own).
`import robosim` steps worlds from [Python](docs/python.md), without a window and faster than real time.

## Good to know

- Ubuntu 22.04 does not work: the package needs glibc 2.39. Windows and macOS do not work either.
- Physics is Gazebo's: DART, or [MuJoCo, Jolt and Bullet](docs/physics.md). Twenty aeroplanes, each with its PX4, share a sky in
  `robosim test twenty`, or live in the window: `robosim show twenty`. With `--ready` they wait for your program, each on a port of its own.
- It has crashed twice for a reason not found yet. Please send `simulator.log` and `crash.log` from `~/.local/state/robosim`.
- How close it comes to real flights: [realism](docs/realism.md). What is planned: [roadmap](docs/roadmap.md).
- Remove it: delete `~/.local/share/robosim`, `~/.local/bin/robosim` and `~/.local/share/applications/robosim.desktop`.

## For developers

[Build it yourself, and how it is made](docs/building.md) · [services](docs/services.md) · [aeroplanes](docs/aircraft.md) · [routes](docs/routes.md) ·
[sound](docs/sound.md) · [other simulators](docs/other_simulators.md)

Our code is under the [Apache License 2.0](LICENSE). The package holds parts of Unreal Engine and libraries with licences of their own:
[docs/licensing.md](docs/licensing.md).
