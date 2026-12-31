# Sky, weather and temperature

## The sky by name

```xml
<world name="field" xmlns:robosim="https://robosim.dev">
  <robosim:weather sky="partly_cloudy"/>
```

| | |
|---|---|
| Clouds | `clear`, `few_clouds`, `partly_cloudy`, `mostly_cloudy`, `overcast` |
| Air | `haze` (5 km of sight), `mist` (1.5 km), `fog` (200 m), `dense_fog` (50 m) |
| Rain | `drizzle` (0.5 mm an hour), `rain` (4), `heavy_rain` (20), `storm` (40, with gusts, lightning and thunder) |
| Snow | `light_snow`, `snow`, `blizzard`, `after_snow` (a clear sky over white ground) |

Which kinds of clouds these are, and how to get the sky of a real place and day: [clouds.md](clouds.md).

In the window the list "Sky" stands in the panel on the right when nothing is selected. An AI agent says `set_weather(sky="fog")`, Python
`world.tell("weather", "sky=fog")`. Every part can be set alone, too, also together with a name, which it then changes:

| Key | |
|---|---|
| `visibility` | metres; 0 is clear air |
| `rain` | mm an hour |
| `snow` | mm of water an hour |
| `clouds`, `wet`, `snow_cover` | 0 to 1: how much of the sky, how wet and how white the ground is |
| `season` | `spring`, `summer`, `autumn`, `winter`, or a month with its share such as 10.5 |

## A season and a sky are enough

`season=winter sky=snow` is all that has to be said while robosim runs. The rest follows:

- [The trees](trees.md), the temperature through the day, the humidity and the way of the sun are those that are usual in this month, at the latitude and height of the
  world, below this sky. Say how warm it is (`temperature ground=5`), and that stays; `temperature usual=yes` lets it follow again.
- Grass is pale and brownish in winter, fresh in spring, and dry at the end of a hot summer: by the usual temperatures of the months there, so meadows on a warm
  coast stay greener in January than those on a plateau. The leaf trees of all worlds are fresh in spring, turn in autumn and stand bare in winter.
  Where summers are dry although the averages do not tell so, a world says `<robosim:dry_summer>0.9</robosim:dry_summer>` (0 to 1): from June to October wild grass is straw then.
- [The clouds](clouds.md) fit the season, the hour, the temperature, the wind and what falls. `rain=4` alone brings a rain cloud along.
- Where it rains depends on the clouds. Out of a closed sky it falls everywhere. `rain=8 clouds=0.4` makes showers: it rains below the towers, as hard as
  asked for in the middle, and is dry in the sun between them. From afar such a shower is a grey curtain below its cloud. The first one stands over the middle
  of the world and moves on with the wind; `clouds pattern=3` puts them elsewhere. In a storm it pours below the thundercloud and rains a third as hard beside it.
- What hardly occurs in nature is possible for who asks for it: `sky=clear`, then `rain=4 clouds=0` is rain out of a blue sky. The answer then says so,
  `unusual="it rains or snows out of an almost clear sky"`.

The usual temperature is a formula of month, latitude, height and clouds for places inland, not a record of the place; [the sky of a real place](clouds.md) has that.
In a world file `season` alone changes only trees, grass and clouds, because the temperature there is part of the experiment.

The weather reaches the sensors: fog and rain take range from LiDAR and depth cameras, drops land on lenses, radar loses a little in rain,
infrared cameras see a cold clear sky and wet ground, microphones hear the rain. Each sensor gets the rain of its own place: a drone that flies out of a shower
sees farther again and its lens dries. `rs_air_at`, in Python `world.air_at((x, y, z))`, tells how much falls somewhere.

The ground is wet, or white, where a shower went along: a track behind it, with dry land on both sides, that dries within hours when the temperature is given
(`season` in words gives it). Pictures, infrared cameras and `air_at` (`wet`, `snow_cover`) agree about it. The `wet` of the weather is then that of the wettest place;
whoever sets `wet` or `snow_cover` sets it everywhere. A `sky` brings a whole weather of its own, what else is said in the same words changes that. What [fields](grounds.md) make of it is told there.

## Temperature

```xml
<robosim:temperature ground="4" lapse="6.5" swing="6" warmest="15" hour="7" day="600" humidity="0.7"/>
```

| Key | |
|---|---|
| `ground` | degrees Celsius at z = 0; with `swing` the mean of the day |
| `lapse` | how many degrees it gets colder for each kilometre up; 6.5 is usual, below 0 for warm air above cold |
| `swing` | the warmest hour is so much warmer than the mean, the coldest so much colder |
| `warmest`, `hour`, `day` | the warmest hour; the hour when the simulation begins; how many seconds of simulation a day takes |
| `humidity`, `pressure` | 0 to 1; hPa at the level of the sea |
| `sun`, `month` | `yes`: the sun moves with the hour, as it does in this month at the latitude of the world |
| `latitude` | another one than that of the world, for the sun |
| `record` | a CSV file with time (s) and temperature in the place of all that |
| `to`, `in` | only while it runs: change evenly to so many degrees within so many seconds |

A world that says nothing has 15 degrees at the level of the sea and the standard atmosphere.

What follows from it:

- **Rain is snow below 0 degrees.** Between 0 and 2 both fall. It counts where the camera is: a drone can climb out of the rain into the snow.
- **Freezing rain** falls when the air above is warm: a negative `lapse`, such as `ground=-6 lapse=-6`. It freezes on the glass of cameras.
  Snow gathers on the ground when it is cold and melts when it is warm; the ground gets wet in the rain and dries.
- The air gets thinner when it is warm or high. Propellers and wings feel that, and so do the barometer and the pitot tube.
- Batteries give less in the cold, sensors drift, pitot tubes freeze: [sensors.md](sensors.md).
- Heat pictures change: [infrared.md](infrared.md).
- Sound travels with the speed of the air's temperature.

`/world/WORLD/temperature/set` sets it, see [services.md](services.md).

Checked in `tests/climate_test.cpp`. Not there: weather that differs from place to place, clouds that rain only below themselves, ice on wings.
