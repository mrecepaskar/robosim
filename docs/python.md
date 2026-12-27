# robosim in Python

`api/robosim.py` lets a program open worlds and step them itself, without a window: for tests, for control, for learning.
It needs Python 3.12 (the one of Ubuntu 24.04) and no other packages.

```python
import sys; sys.path.insert(0, "/path/to/robosim/api")
import robosim

with robosim.World("api/examples/cart_pole.sdf") as world:
    cart = world.model("cart")
    slide, hinge = cart.joints["slide"], cart.joints["hinge"]
    hinge.place(0.2)                       # radians; joints that slide: metres
    while world.time < 5:
        slide.push(60 * hinge.position + 12 * hinge.velocity + 3 * slide.position + 6 * slide.velocity)  # newtons
        world.step()                       # as fast as it goes; step(5) for five at once
```

| | |
|---|---|
| `World(file, record=None, sensors=True, physics=None)` | `time`, `dt`, `name`, `step(n)`, `reset()`, `models`, `model(name)`, `spawn(source, name, position, rotation)`, `build_walls(points, openings, height=2.6)`, `look(origin, direction)` (a ray), `watch_contacts()`, `contacts()`, `set_weather(...)`, `set_wind(speed=6, direction=270, record=...)`, `gust(speed)`, `wind_at(place)` ([wind](wind.md)), `tell(what, words)`: weather, temperature, camera, video, sound, sensor, battery ([settings](services.md)), `save(file)` |
| `Model` | `position`, `rotation` (w, x, y, z), `velocity`, `joints`, `place(position, rotation, velocity, spin)`, `drive(forward, turn)` for robots with DiffDrive and the like, `sdf()`, `remove()` |
| `Joint` | `position`, `velocity`, `lower`, `upper`, `strongest`, `push(effort)` from now on, `place(position, velocity)` at once |
| `turn(roll, pitch, yaw)`, `pool(processes)` | a quaternion; a multiprocessing pool whose processes can open worlds |

Sensors, ROS 2 and other programs reach such a world through its topics. Each process has a `GZ_PARTITION` of its own unless
that variable is set, so that many can run side by side. Pictures of cameras need Unreal: record the run, then play the
[recording](building.md#recordings) in the window or make [training data](dataset.md) of it.

`physics` is the engine: `dart`, `mujoco`, `jolt`, `bullet-featherstone` or `bullet` ([compared](physics.md)).

A room of 4 m by 3 m with a door and a window; an opening is (wall, middle along it, width, sill, top):

```python
world.build_walls([(0, 0), (4, 0), (4, 3), (0, 3)], openings=[(0, 1.5, 0.9, 0, 2.05), (2, 2, 1.2, 0.9, 2.1)])
```

## Many worlds at once

`api/examples/cart_pole.py` learns to balance a pole in all processor cores, a world in each process. With `sensors=False`
a world leaves out all that works in every step for sensors and for programs that listen. Measured with this small world on
a Ryzen 5 7600 (6 cores), steps per second of all processes together:

| Processes | `sensors=True` | `sensors=False` |
|---|---|---|
| 1 | 31 000 | 46 000 |
| 6 | 36 000 | 197 000 |
| 12 | 54 000 | 216 000 |

A step here is 4 ms, so 216 000 of them are 14 minutes of simulation in each second.

## Limits

- Systems written in Python (`gz-sim-python-system-loader-system`) work in the window and with `--headless`, but not in a
  world that Python steps: there the loop of the program can do their work.
- `reset()` brings back everything that the world file holds. What was added since is gone.
- `push` adds to what the systems of the model do with the same joint.
