# Settings while it runs

Everything that can be set while a world runs goes through one kind of service. The window, the Python interface and the tools for AI agents
use the same.

`/world/WORLD/WHAT/set` takes a `gz.msgs.StringMsg` with words like `key=value key="two words"` and answers with another one: how things are now.
Without words it only answers. A mistake comes back as `error: ` and what is wrong, and then nothing has changed. A setting counts from the next step on.

| WHAT | About |
|---|---|
| `weather`, `temperature` | [weather.md](weather.md) |
| `wind` | [wind.md](wind.md) |
| `camera` | [camera.md](camera.md), [infrared.md](infrared.md), [sensors.md](sensors.md#event-camera) |
| `video` | [video.md](video.md) |
| `sound` | [sound.md](sound.md) |
| `sensor`, `battery` | [sensors.md](sensors.md) |

```bash
export GZ_IP=127.0.0.1
gz service -s /world/industrial_yard/weather/set --reqtype gz.msgs.StringMsg --reptype gz.msgs.StringMsg \
  --timeout 3000 --req 'data: "sky=fog visibility=120"'
```

```python
world.tell("temperature", "ground=-5 lapse=7")     # the same from Python; returns the answer
```

What is set for the weather, the wind, the temperature and sounds is saved with the world. The settings of cameras, sensors and batteries belong to
the model: put them into its SDF, as the pages above show, to keep them.
