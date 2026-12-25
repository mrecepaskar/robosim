# Infrared and thermal cameras

```xml
<sensor name="thermal" type="thermal_camera">
  <topic>/robot/thermal</topic> <update_rate>30</update_rate>
  <camera> <horizontal_fov>0.8</horizontal_fov> <image><width>640</width><height>512</height><format>L16</format></image>
    <robosim:infrared band="lwir" palette="ironbow" netd="0.05"/> </camera>
</sensor>
```

| `band` | Wavelength | What it sees |
|---|---|---|
| `nir` | 0.7 to 1.0 µm | sunlight thrown back: leaves are bright, water dark. At night only with its `lamp` |
| `swir` | 0.9 to 1.7 µm | sunlight thrown back, less hindered by haze; wet things are dark; very hot things glow |
| `mwir` | 3 to 5 µm | warmth, hot engines above all, and some sunlight by day |
| `lwir` | 8 to 14 µm | warmth: people, houses, motors, by day and night |

| Key | |
|---|---|
| `palette` | `white_hot`, `black_hot`, `ironbow`, `green` |
| `low`, `high` | temperatures (°C) of the darkest and the brightest colour; without them, or with `gain=auto`, they follow the picture |
| `gain` | how bright NIR and SWIR pictures are, or `auto` |
| `netd` | noise, kelvin |
| `blur` | of the lens, pixels |
| `lamp` | of NIR and SWIR: so many metres far it lights the scene |

Two topics: TOPIC has the numbers (for `mwir` and `lwir` kelvin times 100 in 16 bits, as cameras for measuring give them), TOPIC`/colored` the picture
for people. Fields of view and settings can be changed while it runs: `camera` in [services.md](services.md), "Lens" in the window, `set_camera` of AI
agents. A film or a stream shows the coloured picture: [video.md](video.md).

## Where the temperatures come from

- A `<plugin filename="gz-sim-thermal-system">` with a `<temperature>` on a visual counts first.
- Otherwise the sun, the air, the sky and the material decide: at noon in summer dark ground gets hotter than white, a white roof stays near the
  temperature of the air, and at night with a clear sky the ground is colder than the air. The material is known from colour, metalness and name.
- Motors, engines and brakes of robots warm up while they work, and cool down.
- What a pixel shows is Planck's radiation of the band, times how well the surface radiates, plus the sky that it mirrors, less what air, haze and fog
  take on the way. A polished metal box therefore looks cold, as in reality.

It works with `--headless` and without a graphics card, because rays on the processor make the picture; so there are no textures in it, only one
material for each visual, and shadows of the sun but no memory of where a shadow was before.

`tests/infrared_test.cpp` compares radiation with Planck's law and temperatures with the balance of heat.
