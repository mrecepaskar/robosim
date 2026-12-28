# Roadmap

What people do with Gazebo, taken from the 60 systems, 50 window plugins and 128 example worlds of Harmonic that are
installed here, from its release notes, and from surveys of simulator users, set against what robosim does.
"Works" was tried here. [gazebo_parity.md](gazebo_parity.md) goes through Gazebo sensor by sensor and system by system,
[other_simulators.md](other_simulators.md) through the others.

## What is there

| Use | State |
|---|---|
| Open, run, pause, step and reset a world, also from other programs | works |
| Models and worlds in SDF, 123 of the 128 example worlds open | works |
| ROS 2 through `ros_gz_bridge`; PX4, bundled or your own | works |
| Multicopters and aeroplanes; other people's plugins | works |
| Sensors | [sensors.md](sensors.md) |
| Wind: with turbulence and gusts, set or measured | works, [wind.md](wind.md) |
| Without a window, faster than real time | works |
| Add, move, turn, copy, delete, undo, save | works |
| Wheels, tracks, joints, trajectories, buoyancy, thrusters, battery, radio, lifts | works: the example worlds move as in Gazebo |

## What is missing, in this order

The order is: what stops somebody from using robosim for the work they do today, then what makes it better than Gazebo.

The plan with its order, reasons and open decisions is in Turkish in [notlar/YOL_HARITASI.md](../notlar/YOL_HARITASI.md).

**1. A daily tool**
- [x] Sensors keep working after a reset; record a run and play it back
- [x] The standard services of ROS 2 for simulators (`simulation_interfaces`: spawn, state, step, reset), as in Gazebo and Isaac Sim
- [x] See what the sensors see: camera pictures and LiDAR points
- [x] Topics in the window: a list and the last message
- [x] Contacts, frames of the links, and a plot of a topic's numbers in the window
- [x] Several models at once, size, colour, lamps, the sun's place
- [x] Edit mass and the settings of plugins and sensors
- [x] Drive by keyboard, move joints with sliders, pull at a body with the mouse
- [x] Markers (`/marker`), particles (smoke, dust), actors (walking people), which Gazebo's worlds use
- [x] URDF and xacro robots
- [x] Systems written in Python, also in the package
- [x] Worlds in SDF 1.12 (without their start states; models they include must be 1.11 or older)

**2. Better than Gazebo**
- [x] Time of day by the sun's height, night with a moon
- [x] Clouds, rain, fog, wet ground, which also reach cameras and LiDAR
- [x] Snow; false LiDAR returns from drops and flakes
- [x] Drops on the lens of a camera; depth cameras see smoke, fog and snow
- [ ] Fog that stays out of rooms, tracks in the snow
- [x] A library with pictures: 36 vehicles, 220 models ([vehicles.md](vehicles.md), [models.md](models.md)); a start screen
- [x] A model taken apart in the window, with parts to add, and kept as one's own ([editor.md](editor.md))
- [x] Radio links with walls, antennas and jammers ([radio.md](radio.md)); several PX4 vehicles in one world
- [x] A map: the world from above, with vehicles, ways and flying by a click; models that one can see through
- [x] Building a room from walls, doors and windows (Gazebo Classic had it, the new one does not); missions drawn on the map ([editor.md](editor.md))
- [x] Camera effects: motion blur, exposure, rolling shutter, lens flare, faults ([camera.md](camera.md))
- [x] Infrared cameras ([infrared.md](infrared.md)); video as streams and films ([video.md](video.md)); sound ([sound.md](sound.md))
- [x] Temperature that falls with height; skies by name ([weather.md](weather.md)); batteries and errors of sensors ([sensors.md](sensors.md))
- [x] DVL, wide-angle and triggered cameras
- [x] Radar with speeds, which sees through fog and snow
- [x] Sonar, event cameras
- [x] Data for training: pictures with masks, depth and boxes for YOLO and COCO, straight to files ([dataset.md](dataset.md))
- [x] Worlds that a Python program steps, many at once, for learning and tests ([python.md](python.md))

**3. Our own engine**
- [x] The physics engine is a choice: DART, MuJoCo, Jolt, Bullet, measured against each other ([physics.md](physics.md))
- [x] Physics of our own making behind Gazebo's interface: [Jolt](https://github.com/jrouwe/JoltPhysics), bodies, contacts, joints (`src/jolt/`)
- [ ] Our own world state in the place of gz-sim's, with SDF and gz-transport still at the edge
- [ ] A plugin interface of our own, in C, C++ and Python, next to Gazebo's

**4. For others**
- [x] Epic's current licence read; a Shipping build without anything of Unreal's editor; list of library sources; a users' licence; our code under Apache-2.0
- [x] AI agents install and use it ([ai_agents.md](ai_agents.md))
- [x] Comparison with real flights: X500 quadcopters and the Mini Talon ([realism.md](realism.md))
- [x] Missions that test themselves in many winds and weathers, also in CI; twenty aeroplanes with a PX4 each in one world ([scenarios.md](scenarios.md))
- [x] The name: it stays robosim
- [ ] Tried on NVIDIA and Intel graphics, Ubuntu 22.04 and 26.04, later Windows
- [x] First steps in ten minutes ([first_steps.md](first_steps.md))
- [x] A film
- [ ] Example robots on the ground, an arm

## What we know is wrong

- Actors move and carry sensors, but cannot be selected in the editor. Our own worlds have no people yet: that needs figures with a clear licence.
- PX4 leaves the planned path by up to 1.3 m on the 100 m tour. That is its own tuning, and the same in Gazebo.
- `3k_shapes` and `tunnel`, worlds with thousands of parts, open slowly.
- Saving pictures every second costs the ROS cameras frames.
- Only one graphics card (AMD RX 7800 XT) and one system (Ubuntu 24.04) have been tried.
