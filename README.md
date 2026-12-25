# robosim (working name)

A robot simulator built as one application: Unreal Engine for the picture and the
world editor, an independent C++ core for the simulation, and the interfaces robotics
already uses (SDF, gz-transport, ROS 2, PX4).

**Status: early, but it flies.** An unmodified PX4 takes off, flies a tour and lands in it, with cameras and LiDARs in ROS 2.
There are five realistic worlds, an editor inside the picture, [skies, weather and temperature](docs/weather.md) that reach the sensors, [wind](docs/wind.md) with gusts, set or measured,
[sound](docs/sound.md), [cameras](docs/camera.md) with real lenses and faults, [infrared cameras](docs/infrared.md) from NIR to LWIR, [video](docs/video.md) as H.264, H.265, Motion JPEG or raw over RTSP and RTP and into files,
[sensors that err, batteries, radar, sonar and event cameras](docs/sensors.md),
[training data](docs/dataset.md), an [aeroplane](docs/aircraft.md) and a [Python interface](docs/python.md). Physics is still
Gazebo's. It has been tried on one PC only. Start with the [first steps](docs/first_steps.md); what is missing is in the
[roadmap](docs/roadmap.md).

## Install

Ubuntu 24.04 and a graphics card with a Vulkan driver. No root, no Unreal, no Gazebo, no PX4:

```bash
git clone https://github.com/mrecepaskar/robosim && cd robosim
./install.sh            # fetches the finished package, 1.5 GB on disk, into ~/.local/share/robosim
robosim                 # opens the yard with the editor
```

To build it yourself instead, see [Build and test](#build-and-test), [Unreal](#unreal) and [The package](#the-package).

## With an AI agent

Tell your agent, for example Claude Code: *"Install the simulator of this repository and connect yourself to it."* The steps for it are in
[AGENTS.md](AGENTS.md). Afterwards it can open worlds, fly, build and look by itself, while you watch in the same window: *"Take off with the
drone, put a red box 10 m ahead and fly around it. Show me pictures."* [docs/ai_agents.md](docs/ai_agents.md) has the whole of it.

## Design

| Part | Role |
|---|---|
| `include/robosim/core.h` | The only interface a host sees. Plain C, because Unreal uses libc++ and the robotics stack uses libstdc++ |
| `src/core.cpp` | C interface over the engine |
| `src/backend.hpp` | What an engine must provide |
| `src/gz_backend.cpp` | First engine: gz-sim, in-process. To be replaced part by part |
| `src/mesh.cpp` | Reads mesh files into plain arrays, so the host needs no importer |
| `apps/headless.c` | Host without a window |
| `unreal/` | Unreal project: loads the core, builds the scene from it and moves it every frame |
| `src/systems` | Our own Gazebo systems, some in the place of Gazebo's |
| `config/server.config` | Systems loaded into every world, unless the world file loads them itself. The sensors are listed in [docs/sensors.md](docs/sensors.md) |

The host controls time. The core never sleeps, and a pause request from another program
cannot block it.

## Build and test

Needs Ubuntu 24.04 and Gazebo Harmonic. The flight test also needs a built PX4 in
`~/PX4-Autopilot` (or `PX4_DIR`), the ROS check needs ROS 2 Jazzy.

Use a shell that has not sourced ROS, otherwise CMake may pick up its Gazebo build.

```bash
cmake -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
scripts/px4_flight_test.sh robosim 0   # take off, hover, land; about a minute
scripts/px4_flight_test.sh gazebo 1    # the same flight on stock Gazebo
scripts/ros2_check.sh
```

## Unreal

Needs Unreal Engine 5.9 in `~/UnrealEngine-5.9` (or `UE_ROOT`) and the core built as above.

```bash
scripts/build_unreal.sh
scripts/run_unreal.sh tests/drop.sdf
scripts/px4_flight_test.sh unreal 0    # the flight test, drawn offscreen
```

With cameras: `VEHICLE=x500_depth scripts/px4_flight_test.sh unreal 0`, and meanwhile
`GZ_PARTITION=robosim_test_unreal_0 scripts/camera_check.sh x500_depth_0 logs/camera`, which
checks rate, time stamps and depth over ROS 2. Subscribe to large images with reliable QoS.

## ROS 2

Topics go through the stock `ros_gz_bridge`, as with Gazebo. `ros/simulator_services.py` adds the standard services for
simulators (`simulation_interfaces`): spawn, delete and move entities, read their states, pause, step and reset.

```bash
source /opt/ros/jazzy/setup.bash    # needs ros-jazzy-ros-gz-bridge and ros-jazzy-simulation-interfaces
python3 ros/simulator_services.py   # with the GZ_PARTITION and GZ_IP of the simulator
ros2 service call /step_simulation simulation_interfaces/srv/StepSimulation "{steps: 100}"
```

`scripts/ros2_services_check.sh` calls each of them. The node also works with a plain Gazebo.

## The editor

`scripts/run_unreal.sh WORLD.sdf` opens the world with the editor over the picture:

| | |
|---|---|
| Add | Drag a model from the library to where it should stand. The library lists every model on `GZ_SIM_RESOURCE_PATH` |
| Select | Click it in the picture or in the list, with Ctrl for several; `F` brings it into view |
| Move, turn | `W` and `E` choose the handles; hold Ctrl for steps of 0.25 m and 15 degrees; or type exact numbers |
| Size, colour | Below the numbers, for all that is selected. Models with plugins, such as drones, keep their size |
| Lights | Lamps are in the library and shine in the colour they are given. With nothing selected, two sliders move the sun, down to night |
| Weather | With nothing selected: a sky by name, from clear to blizzard, the temperature and the wind ([weather](docs/weather.md)), or each part alone: fog, rain, clouds, wet ground, falling snow and snow that lies on all that looks up. Saved with the world as `<robosim:weather visibility="300" rain="8" clouds="1" wet="1" snow="2" snow_cover="1"/>` (metres, mm/h, 0 to 1; snow in mm of water). It stays dry under roofs; LiDARs see less far in it, by the same law as the picture, and get false returns from drops and flakes near them |
| Robots in URDF | `Ctrl+O` with a `.urdf` or `.xacro` file puts the robot into the world; those in `~/robosim/robots` are in the library. Meshes of `package://` are found around the file and in the ROS workspace that is set up in the terminal; `.xacro` needs the program xacro of ROS 2. Links without a mass, which Gazebo leaves out, get 10 g |
| Drive | The arrow keys steer the selected robot when one of its systems listens to a velocity (DiffDrive, Ackermann, tracks, Mecanum, VelocityControl, MulticopterVelocityControl); those that fly also have page up and down, and Shift for sideways |
| Routes | `R` or "Route" on a vehicle with wheels, then clicks on the ground: it drives there by itself, slows down in corners and stops before obstacles ([routes](docs/routes.md)) |
| Joints | A slider for each joint of the selected model, also without any controller in it. When it has a JointPositionController, that gets the value on its topic. "Free" lets go |
| Pull | Hold Shift and drag anything that is not static while the time runs: it hangs on a spring |
| Topics | `T` or the tab on the left lists what sensors and programs publish. A click shows a camera's picture, a LiDAR's points in the scene, or the last message |
| Curves | "Plot" on a message lists its numbers, also roll, pitch and yaw of every quaternion. A click draws one over time, up to four a topic; the wheel changes the time span, "CSV" saves them to `~/robosim/curves` |
| Settings | "Settings" on a selected model lists its masses, friction, joints, sensors, lights and plugins, with a search and what SDF says about each. "Apply" makes the model anew with the changes, where it is; undo brings the old one back |
| Contacts | `C` shows where bodies touch and the forces there |
| Frames | `G` shows the links, joint axes, sensors and masses of the selected model. A mass is drawn as the box that has its inertia: one that does not look like the part has wrong numbers |
| Collect | Keeps a picture of every camera each half second, with masks, depth and boxes for YOLO and COCO: [training data](docs/dataset.md) |
| Look along | `V` or "Follow": the camera goes along with the selected model. `1`, `2`, `3` look from the front, the side and above |
| Measure | `M`, then two clicks: the distance, and how much of it is east, north and up |
| Pictures | `P` keeps the picture without the panels in `~/robosim/pictures`; "Rec" at a robot's camera films it into `~/robosim/videos`, "Live" gives the address of its stream ([video](docs/video.md)) |
| Cameras | "Lens" at a camera's picture: field of view, distortion, focus, exposure, dirt and cracks, while it runs ([cameras](docs/camera.md)) |
| Sound | "Sound" turns it on and off; each object's own is in its settings ([sound](docs/sound.md)) |
| Copy, delete | `Ctrl+D`, `Delete` |
| Undo, redo | `Ctrl+Z`, `Ctrl+Shift+Z` |
| Time | Space runs and stops it; the button beside "Step" makes it faster or slower. It also stops while a model is in the hand |
| Files | `Ctrl+O`, `Ctrl+S`. Worlds are plain SDF; by default they are saved in `~/robosim/worlds` |
| Camera | Hold the right button to look and fly with `WASD`, `Q`, `E`; middle button to pan; wheel to come closer |

It is off while the camera follows a model or records. `scripts/editor_test.sh` works it with
simulated mouse and keys and checks the result (`tests/topics.txt`, `tests/change.txt`, `tests/hands.txt`, `tests/insight.txt`, `tests/look.txt`, `tests/devices.txt`, `tests/dataset.txt` and `tests/settings.txt` are more scripts for it); it needs a graphics card but no screen.

## In Python

`import robosim` opens worlds that a program steps itself, pushes joints and reads what happens; twelve processes together
make 216 000 steps a second of a small world here. [docs/python.md](docs/python.md) has the whole of it, and
`api/examples/cart_pole.py` learns to balance a pole.

## People, smoke and marks

What Gazebo's worlds use works here, too:

- `<actor>`: skinned people that walk their paths, also when a system such as `FollowActor` moves them.
  LiDARs and the robot's cameras see each step.
- `<particle_emitter>`: smoke, dust and fog, lit by the sun and soft where it meets things. It listens to
  the same command topic, and a LiDAR gets false returns from it, as many as `particle_scatter_ratio` says.
- `/marker`, `/marker_array` and `/marker/list`: shapes, lines, points and text that a program draws into the
  scene. Robots' cameras see them only when the marker asks for it (`visibility: ALL`).

## Recordings

`-RobosimRecord=FOLDER` in Unreal, `--record FOLDER` with `robosim-headless` and in the package, or `RECORD=1` for the
flight test keep every movement in a new folder, about 1 MB per second. Opened in the place of a world, such a folder plays without PX4 and
without physics, so a flight can be filmed again from another place, or its cameras and LiDARs computed anew:

```bash
RECORD=1 scripts/px4_flight_test.sh robosim 0
scripts/run_unreal.sh logs/robosim_0/recording -RobosimFollow=x500_0 -RobosimChase -RobosimVideo=$PWD/flight.mp4
```

## Aeroplanes

`robosim_trainer` in `vehicles/` is an aeroplane of our own, 2 m of span, for PX4. Its wings, tail and
propeller are computed from their shape by the system in `src/flight`, which any Gazebo model can use:
[docs/aircraft.md](docs/aircraft.md). A take-off, a circuit and a landing on the runway:

```bash
VEHICLE=robosim_trainer WORLD=$PWD/worlds/airfield.sdf scripts/px4_flight_test.sh robosim 0
```

A folder in `vehicles/` holds a model and `px4.params`: the PX4 airframe to start from and the parameters
that differ. PX4 itself stays as it is.

## The package

`scripts/package.sh` (needs patchelf) puts everything into `dist/robosim`, about 1.5 GB, which runs on
Ubuntu 24.04 with a Vulkan driver and without Unreal, Gazebo, ROS or PX4 installed:

```bash
dist/robosim/robosim                       # opens the yard with the editor
dist/robosim/robosim --px4 x500 --no-gcs   # also starts PX4; the terminal is its console: commander takeoff
dist/robosim/robosim --list                # worlds and vehicles; --help shows the rest
```

A PX4 or ROS 2 bridge of your own connects as to Gazebo, with `GZ_IP=127.0.0.1`.
`scripts/package_test.sh headless` and `scripts/package_test.sh picture` fly PX4 from the package in a bare
Ubuntu container without network; `PACKAGE=$PWD/dist/robosim scripts/editor_test.sh` tests its editor.

Unreal's side is a `Shipping` build with nothing of Unreal's editor inside; `scripts/unreal_parts.py` stops the packaging
otherwise. `CONFIG=Development scripts/package_unreal.sh FOLDER` makes one with Unreal's log, to look into a fault.

**Not for distribution yet**: [docs/licensing.md](docs/licensing.md) and `scripts/release_check.sh` say what is missing.

## The industrial yard

```bash
python3 scripts/assets/build.py        # makes the models in assets/models; needs numpy and Pillow
TOUR=1 WORLD=$PWD/worlds/industrial_yard.sdf scripts/px4_flight_test.sh unreal 0 -RobosimChase
```

The first command downloads models and textures of [Poly Haven](https://polyhaven.com) (CC0) and
builds the factory, containers and tanks from them. The second flies a 100 m round between them
under offboard control (needs pymavlink and SciPy) and compares the true path with the plan.
The puddles are part of the ground material, not of the SDF world.

`-RobosimChase` keeps the camera behind the model, `"-RobosimCamera=X=.. Y=.. Z=.."` (cm) places it and
`-RobosimTarget` is what it looks at when it follows nothing.
`-RobosimVideo=FILE.mp4` records what the camera sees (needs ffmpeg). `-RobosimFollow=MODEL` makes the camera follow a model. The first start compiles shaders
and can take several minutes.
