# Settings while it runs

Everything that can be set while a world runs goes through one kind of service. The window, the Python interface and the tools for AI agents
use the same.

`/world/WORLD/WHAT/set` takes a `gz.msgs.StringMsg` with words like `key=value key="two words"` and answers with another one: how things are now.
Without words it only answers. A mistake comes back as `error: ` and what is wrong, and then nothing has changed. A setting counts from the next step on.

| WHAT | About |
|---|---|
| `weather`, `temperature` | [weather.md](weather.md) |
| `clouds` | [clouds.md](clouds.md) |
| `wind` | [wind.md](wind.md) |
| `camera` | [camera.md](camera.md), [infrared.md](infrared.md), [sensors.md](sensors.md#event-camera) |
| `video` | [video.md](video.md) |
| `sound` | [sound.md](sound.md) |
| `sensor`, `battery` | [sensors.md](sensors.md) |
| `map` | [below](#a-map-for-nav2) |
| `motor` | [aircraft.md](aircraft.md#motors-that-fail) |
| `launch` | [aircraft.md](aircraft.md#planes-that-are-thrown) |
| `route` | [routes.md](routes.md) |
| `radio` | [radio.md](radio.md) |
| `push` | [below](#pushing-and-sending) |
| `publish` | [below](#pushing-and-sending) |

```bash
export GZ_IP=127.0.0.1
gz service -s /world/industrial_yard/weather/set --reqtype gz.msgs.StringMsg --reptype gz.msgs.StringMsg \
  --timeout 3000 --req 'data: "sky=fog visibility=120"'
```

```python
world.tell("temperature", "ground=-5 lapse=7")     # the same from Python; returns the answer
```

What is set for the weather, the clouds, the wind, the temperature, sounds and routes is saved with the world. The settings of cameras, sensors and batteries belong to
the model: put them into its SDF, as the pages above show, to keep them.

## A map for Nav2

`map` writes the plan of the world as the map server of ROS 2 reads it, without a run of SLAM; good for tests of planners, and to compare a
map that a robot made with the truth.

```python
world.tell("map", "to=~/maps/hall.yaml size=60x40 centre=0,0 resolution=0.05 low=0.1 high=0.6 from=0,0")
```

Occupied is what stands between the heights `low` and `high` above z = 0 and never moves (with `all=yes` also what can move); free is what can be
reached from the place `from`; the rest is unknown. Without `size` it is as large as what stands there. It is made for flat ground: a slope
higher than `low` counts as a wall. AI agents call it `write_map`. Checked in `tests/map_test.cpp`.

## Pushing and sending

`push` presses on a body, as a hand does:

| Words | |
|---|---|
| `model=crate force=20,0,0` | newtons along the axes of the world, for a tenth of a second |
| `torque=0,0,5 seconds=2` | newton metres, for two seconds; `seconds=0`: until `stop` |
| `link=arm at=0,0,0.3 body=yes` | on that link, at this point of it, along the axes of the body |
| `stop` | |

`publish` sends a message on any topic, for programs that do not speak Gazebo's protocol:

| Words | |
|---|---|
| (nothing) | the types it knows |
| `type=gz.msgs.Twist` | all fields of that type, to fill in |
| `topic=/model/rover/cmd_vel type=gz.msgs.Twist message="linear { x: 1 }"` | sends it; the answer says whether anybody listens (`heard=yes`). Use single quotes inside of the message |

Checked in `tests/parts_test.cpp`.
