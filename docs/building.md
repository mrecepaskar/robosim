# Building robosim, and how it is made

For those who change robosim. Users take the finished package: [README](../README.md).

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
| `src/still.cpp` | Stands in front of ODE in the package: shapes that rest are not compared with each other in every step. `ROBOSIM_PLAIN_ODE=1` turns it off |
| `src/systems` | Our own Gazebo systems, some in the place of Gazebo's |
| `config/server.config` | Systems loaded into every world, unless the world file loads them itself. The sensors are listed in [docs/sensors.md](sensors.md) |

The host controls time. The core never sleeps, and a pause request from another program
cannot block it.

## Build and test

Needs Ubuntu 24.04, Gazebo Harmonic and `libode-dev`. The flight test also needs a built PX4 in
`~/PX4-Autopilot` (or `PX4_DIR`), the ROS check needs ROS 2 Jazzy.

Use a shell that has not sourced ROS, otherwise CMake may pick up its Gazebo build.

```bash
scripts/get_mujoco.sh   # once: the released MuJoCo, 30 MB, into build/mujoco
scripts/get_jolt.sh     # once: the source of Jolt Physics, 20 MB, into build/jolt
cmake -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
scripts/px4_flight_test.sh robosim 0   # take off, hover, land; about a minute
scripts/px4_flight_test.sh gazebo 1    # the same flight on stock Gazebo
scripts/trees_test.py                  # a tree without wind, in a wind and at night, drawn offscreen; about a minute
scripts/spin_test.py                   # a slow and a fast propeller, drawn offscreen; about half a minute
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

## Recordings

`-RobosimRecord=FOLDER` in Unreal, `--record FOLDER` with `robosim-headless` and in the package, or `RECORD=1` for the
flight test keep every movement in a new folder, about 1 MB per second. Opened in the place of a world, such a folder plays without PX4 and
without physics, so a flight can be filmed again from another place, or its cameras and LiDARs computed anew, also in another weather (`weather`, `temperature`
and `camera` in [services.md](services.md)):

```bash
RECORD=1 scripts/px4_flight_test.sh robosim 0
scripts/run_unreal.sh logs/robosim_0/recording -RobosimFollow=x500_0 -RobosimChase -RobosimVideo=$PWD/flight.mp4
```

## Aeroplanes

`robosim_trainer` in `vehicles/` is an aeroplane of our own, 2 m of span, for PX4. Its wings, tail and
propeller are computed from their shape by the system in `src/flight`, which any Gazebo model can use:
[docs/aircraft.md](aircraft.md). A take-off, a circuit and a landing on the runway:

```bash
VEHICLE=robosim_trainer WORLD=$PWD/worlds/airfield.sdf scripts/px4_flight_test.sh robosim 0
```

`robosim_talon` is a real one, the X-UAV Talon: [talon.md](talon.md). Both are written by scripts in `scripts/assets`; what the next aeroplane can share
(weighing the parts, the pieces of the SDF) is in `aeroplane.py`.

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

It builds Gazebo's message library itself, with a patch without which some of many vehicles never hear their motor commands: [third_party/gz-transport](../third_party/gz-transport/README.md).

A PX4 or ROS 2 bridge of your own connects as to Gazebo, with `GZ_IP=127.0.0.1`.
`scripts/scenario_test.sh` flies `robosim test` from the package and checks its verdicts, about 30 s. `scripts/package_test.sh headless` and `scripts/package_test.sh picture` fly PX4 from the package in a bare
Ubuntu container without network; `PACKAGE=$PWD/dist/robosim scripts/editor_test.sh` tests its editor.

Unreal's side is a `Shipping` build with nothing of Unreal's editor inside; `scripts/unreal_parts.py` stops the packaging
otherwise. `CONFIG=Development scripts/package_unreal.sh FOLDER` makes one with Unreal's log, to look into a fault.

What may be given to whom: [docs/licensing.md](licensing.md) and `scripts/release_check.sh`; the script says what a release still lacks.

## The industrial yard

```bash
python3 scripts/assets/build.py        # makes the models in assets/models; needs numpy and Pillow
TOUR=1 WORLD=$PWD/worlds/industrial_yard.sdf scripts/px4_flight_test.sh unreal 0 -RobosimChase
```

The cars, the trees and the other worlds have builders of their own, to be run in this order from `scripts/assets`: `cars.py`, `plants.py`,
`airfield.py`, `swiss.py`, `city.py`. `plants.py spruce` grows one tree anew; what it may look like is written in `grow.py`.
`clouds.py` makes the maps of the [clouds](clouds.md). `trees.py` makes the 58 species of [trees](trees.md) in about ten minutes, `forest.py` then the eight forests; together they take 2.5 GB.
`surfaces.py` makes the [grounds](grounds.md) in about seven minutes; `machines.py` makes what works on them. `airfield.py`, `village.py`, `farmland.py` (with `harvest`) and `highland.py` lay them out and need both first.
`coast.py`, `lake.py`, `river.py` and `delta.py` make the worlds with [water](water.md), `dunes.py`, `canyon.py`, `glacier.py` and `volcano.py` the bare ones, each in one to three minutes. `canyon.py` and `lake.py` are real places: `real.py` fetches their heights and pictures from the servers of the USGS and of swisstopo and takes the shadows of that day out. Another place in the United States or in Switzerland needs little more than other coordinates.
`badlands.py`, `pasture.py` and `limestone.py` make land without fields; they compile `erode.cpp`, so they need `c++` and NumPy, SciPy and OpenCV.

The first command downloads models and textures of [Poly Haven](https://polyhaven.com) (CC0) and
builds the factory, containers and tanks from them. The second flies a 100 m round between them
under offboard control (needs pymavlink and SciPy) and compares the true path with the plan.
The puddles are part of the ground material, not of the SDF world.

`-RobosimChase` keeps the camera behind the model, `"-RobosimCamera=X=.. Y=.. Z=.."` (cm) places it and
`-RobosimTarget` is what it looks at when it follows nothing.
`-RobosimVideo=FILE.mp4` records what the camera sees (needs ffmpeg). `-RobosimFollow=MODEL` makes the camera follow a model. The first start compiles shaders
and can take several minutes.
