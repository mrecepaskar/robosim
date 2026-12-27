# Which physics engine?

Gazebo can calculate motion with several engines. robosim brings them all; nothing else changes: the same worlds, topics, sensors and PX4.

```bash
robosim airfield --px4 x500 --physics mujoco
```

In the window it stands on the start screen, in a [scenario](scenarios.md) `physics = "mujoco"`, in [Python](python.md)
`World(file, physics="mujoco")`. Without a choice it is what the world file says, else `dart`.

| | For | Not for |
|---|---|---|
| **`dart`** (default) | Everything here is tested with it: flying, driving, height maps, meshes, water | Piles of things: a hundred boxes that touch run 60 to 80 times slower than with the next two |
| **`mujoco`** | Many contacts: grippers, legs, heaps of parts. As exact as `dart` for flying | Under water (it has no added mass). Meshes of more than 20,000 triangles that are not convex |
| **`jolt`** | Heaps, rubble, large terrain meshes, heavy things on light ones: the fastest and firmest with contacts | Long chains of joints, whose energy it loses. Under water (no added mass). Screws and gearboxes, which it holds fixed |
| `bullet-featherstone` | Comparing with other simulators that use Bullet | Flying from uneven ground: height maps do not hold. Friction differs from what the model says |
| `bullet` | Old worlds made for it | New work: joints and velocities cannot be set |

## Measured

`scripts/compare_physics.py` sets each engine against what mechanics says. Steps of 4 ms, as PX4 flies; smaller is better but in the last two rows.

| | `dart` | `mujoco` | `jolt` | `bullet-featherstone` | `bullet` |
|---|---|---|---|---|---|
| Free fall, error after 2 s (mm) | 39.2 | 39.2 | 39.2 | 39.1 | 39.1 |
| A box that tumbles for 10 s, drift of its angular momentum (%) | 9.8 | 8.2 | 1.1 | 9.8 | fails |
| Pendulum, error of its period (%) | 0.0008 | 0.0008 | 0.03 | 0.0009 | fails |
| Two swinging rods, energy gained or lost in 10 s (%) | 10.5 | 10.5 | 30.6 | 10.6 | fails |
| Braking distance with friction 0.5, error (%) | 0.39 | 0.39 | 0.39 | 380 | fails |
| Creeping on a slope of 20° in 5 s (mm) | 0.05 | 0.5 | 0 | slides | slides |
| 200 kg at rest, depth in the ground (mm) | 0 | 0.1 | 0 | 0 | 0 |
| 1 kg below 100 kg, depth in the ground (mm) | 0.03 | 9.9 | 0.4 | 13.9 | 1.2 |
| A tower of six boxes, its top after 10 s (mm) | 0.04 | 0 | 0 | 0.02 | 4.6 |
| Steps per second, one box in the air | 53,000 | 53,000 | 53,000 | 59,000 | 55,000 |
| Steps per second, 100 boxes on a heap | 37 | 2,270 | 3,100 | 580 | 2,450 |

Gravity, joints and friction come out the same with `dart` and `mujoco`; `jolt` turns loose bodies better and joints worse. Only much heavier things on light ones sink in with `mujoco`. The error of the fall, 39 mm after 2 s, is that of the step and
the same everywhere; it goes with it (10 mm at 1 ms).

On a terrain mesh of 180,000 triangles, with ten boxes on it, a step takes 0.49 ms with `dart` and 0.20 ms with `jolt`; the boxes rest at the same heights.

**Why `dart` stays the default:** joints, propellers and wheels are what robots are made of, and there it is exact; it alone knows added mass in water.
Its one weakness is heaps, and for these the other two are one word away.

With PX4, a quadcopter flew the four lanes of `scenarios/survey.toml`, in calm air and in wind of 6 m/s with gusts:

| | `dart` | `mujoco` | `jolt` |
|---|---|---|---|
| Flights that passed | 8 of 8 | 6 of 6 | 6 of 6 |
| Farthest from the planned way (m) | 2.3 to 2.9 | 2.5 to 2.6 | 2.3 to 2.6 |
| Lands beside the point (m) | 0.0 to 0.4 | 0.1 to 0.3 | 0.1 to 0.3 |

With `bullet-featherstone` PX4 did not get ready there: the vehicle fell through the ground, which is a height map.

All tests of robosim (`ctest`) run with all three: `ROBOSIM_PHYSICS=jolt ctest --test-dir build`.

## What robosim changes

- **DART** is Gazebo's own. In front of its collision library stands `src/still.cpp`: things that rest are not compared with each other in
  every step.
- **MuJoCo** is Gazebo's coming plugin, brought to Harmonic. Hollow and scattered meshes, corners on height maps, friction as in the model
  file, the accelerations that an IMU needs and more came with robosim; the list is in
  [its README](../third_party/gz-physics-mujoco/README.md).
- **Jolt** is robosim's own plugin, `src/jolt/`, on [Jolt Physics](https://github.com/jrouwe/JoltPhysics) 5.7. Links that are fixed to each other move as one
  body. Planes and height maps cannot move; friction has no direction; velocities have single precision, positions double.
