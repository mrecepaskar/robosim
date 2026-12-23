# robosim (working name)

A robot simulator built as one application: Unreal Engine for the picture and the
world editor, an independent C++ core for the simulation, and the interfaces robotics
already uses (SDF, gz-transport, ROS 2, PX4).

**Status: early.** The core runs headless, flies an unmodified PX4 x500, and can
add, move, remove and save models. It also runs inside Unreal Engine 5.9, where the same
PX4 x500 flies and its colour and depth cameras reach ROS 2. LiDARs are ray cast in the
core. `worlds/industrial_yard.sdf` is a first realistic scene. There is no editor interface yet.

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
| `config/server.config` | Systems loaded into every world. No camera sensors: Unreal will render those |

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
