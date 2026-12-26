# Sound

The window plays what one would hear at the place of the view: louder when near, from the right side, later when far, higher when it comes nearer.

| What | How it sounds |
|---|---|
| Propellers | tones of the blades and noise of the air, from the real speed of each motor: throttle up, and it gets higher and louder |
| Vehicles with wheels or tracks | from 400 kg on a combustion engine whose speed follows the drive, below that electric motors; tyres; `robosim_car` and `robosim_van` in the library are such ([routes.md](routes.md)) |
| Crashes | from the force of the contact and the masses |
| Weather | rain, wind, thunder, which comes later than its flash |
| Everything else | what you give it |

## A sound for an object

In the window: select the object, "Sound" in its settings. An AI agent: `set_sound(model="hall", kind="hum", level=70)`. In a model, a link or the world:

```xml
<robosim:sound kind="siren" level="95"/>                        <!-- as loud, in dB, as it is 1 m away -->
<robosim:sound file="sounds/pump.wav" level="80" loop="yes"/>
```

`kind` is `auto` (what fits, the usual), `none` (silent), `rotor`, `engine`, `motor`, `fan`, `hum`, `siren`, `beep` or `file` (WAV). `pitch` makes it higher or lower.
SDF's own `<audio_source>` in a link works too.

While it runs, `sound` in [services.md](services.md) takes the same words with `model=NAME`, and `volume=0.5`, `on=no` for all of it.
"Sound" in the window's menu turns it off; so does the option `-nosound`.

## Microphones

```xml
<sensor name="mic" type="custom" gz:type="microphone" xmlns:gz="http://gazebosim.org/schema">
  <topic>/robot/mic</topic> <robosim:microphone rate="16000" noise="30" loudest="120"/>
</sensor>
```

`rate` is 8000, 12000, 16000, 24000 or 48000 a second, `noise` its own noise in dB, `loudest` the level (dB) at which it clips. It publishes the sound as
`gz.msgs.Float_V`, -1 to 1, and works with `--headless`. `record=FILE.wav microphone=MODEL/SENSOR` to the service `sound` writes a file, `stop=all` ends it.
Films have sound, too: `sound=yes` or `sound=MODEL/SENSOR` to the service `video` ([video.md](video.md)).

## Limits

Levels follow distance and the loss in air. Walls neither dampen nor throw sound back, and engines are made of formulas, not recorded.
Levels of the propellers follow the tip speed and thrust, and were not measured on a real drone.

`tests/sound_test.cpp` and `hearing_test.cpp` measure pitch, levels, Doppler shift and delays.
