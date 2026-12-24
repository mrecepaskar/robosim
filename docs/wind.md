# Wind

The wind is a field: every propeller, every wing, the pitot tube, each rain drop asks for the air at its own place and time. An arm that
meets a gust first is lifted first, as outside. Without a setting it is calm, or the `<wind>` of the world blows, as in Gazebo.

## Set it

- **In the window:** the button "Wind" on the card of the weather. Speed, direction, turbulence, gusts, "Gust now", and the measured winds. The curve shows the last
  minute, or the whole recording with a line at the present. The arrow shows where the air goes, with x to the right.
- **In a world file:**

  ```xml
  <world name="field" xmlns:robosim="https://github.com/mrecepaskar/robosim">
    <robosim:wind speed="6" direction="270" turbulence="1" gust="4"/>
  ```

- **While it runs,** from any program, with or without a window:

  ```bash
  gz service -s /world/field/wind/set --reqtype gz.msgs.StringMsg --reptype gz.msgs.StringMsg --timeout 2000 --req 'data: "speed=8 direction=90 gust=5"'
  gz service ... --req 'data: "blow=8 for=3"'              # one gust now: 8 m/s more, 3 s long
  gz service ... --req 'data: "record=mountain_gusts"'     # a measured wind; "record=" ends it
  gz topic -e -t /world/field/wind/now                     # the mean wind of the moment, 10 times a second
  ```

- **From Python:** `world.set_wind(speed=6, direction=270)`, `world.gust(8)`, `world.wind_at((0, 0, 10))`; for an AI agent the tool `set_wind`.

| | Meaning | Unless given |
|---|---|---|
| `speed` | m/s, the mean at `height` | 0 |
| `direction` | where it blows from, like a compass: 0 from +y (north), 90 from +x (east) | 270 |
| `turbulence` | 0 smooth, 1 as usual for this wind over open ground, 2 very rough | 1 |
| `gust` | single gusts on top, m/s; each between 0.6 and 1 of it | 0 |
| `gust_every`, `gust_duration` | seconds between them on average, and how long each lasts | 20, 4 |
| `height` | metres above z = 0 where the wind has this speed | 10 |
| `roughness` | of the ground in metres: 0.0002 sea, 0.03 grass, 0.5 suburb, 1 town | 0.03 |
| `record` | a measured wind instead of `speed` and `direction` | |

## Play a measured wind

Measure for five minutes and put the CSV file into `~/robosim/wind`. It appears in the window, and as `record="NAME"`. At its end it starts again;
the last 3 seconds lead over to the beginning, so there is no jolt. The header says what is what:

```
time,speed,direction        or        time,east,north,up
0.0,4.2,265                           0.0,4.18,0.37,0.1
0.1,4.6,268                           0.1,4.60,0.16,0.0
```

Seconds, m/s, and degrees it blows *from*; `east` and `north` are the way the air *goes*. `up` may be missing, `direction` too (then the setting counts).
Commas, semicolons, tabs or spaces, any rate, lines with `#` are remarks. If the anemometer stood 2 m high, set `height="2"`: higher up it blows more, by the profile.

A slow recording has no quick gusts. robosim adds the turbulence that is quicker than its points, and nothing where the recording has it itself:
one with 10 points a second stays nearly as it is, one with a point every 5 s gets the gusts between. `turbulence="0"` leaves it alone.

Three come along:

| | Mean, most | |
|---|---|---|
| `mountain_gusts` | 7.2, 16.5 m/s | squalls; anemometer 5 m high in the Alps, 10 times a second |
| `mountain_strong` | 9.1, 13.3 m/s | strong and even; the same place, a day before |
| `field_calm` | 2.0, 2.6 m/s | what the estimator of a real X500 felt, once a second |

The first two are cut out of A. D. Alexa and N. Wildmann, *TEAMx-PC22: Eddy covariance station data from Nafingalm*,
[doi 10.5281/zenodo.20070499](https://doi.org/10.5281/zenodo.20070499), CC BY 4.0; the third out of a public log of
[Flight Review](https://logs.px4.io/plot_app?log=767d81d2-21ba-4fbf-a495-48d743df227f), CC BY 4.0.
`scripts/wind_record.py LOG.ulg OUT.csv` makes such a file from a PX4 log of your own.

## What is behind it

- **Height:** the logarithmic profile. At 2 m above grass there is 72 % of the wind at 10 m.
- **Turbulence:** 48 waves for each axis and height after the von Karman spectrum, strengths and lengths after MIL-F-8785C, carried along by the mean wind.
  `tests/wind_test.cpp` checks strength, spectrum, profile, and that two propellers feel nearly the same while two drones 200 m apart do not.
  Set beside `mountain_strong` with the same mean, `turbulence="1"` swings as much in all (1.9 against 1.7 m/s) but about twice as much within seconds: that valley is
  smoother than the rule. For such a place take 0.5; best is a recording of your own.
- **Single gusts:** a smooth rise and fall (1 - cos), as the rules for aircraft use it.
- **Propellers:** the air at each one. Wind from the side drags on it and tilts the drone; air from above or below changes its thrust, so a gust
  shakes the vehicle. Gazebo's motor model has the first only, with one wind for all.
- **The body of a multicopter** is pushed with the drag of an area of its own, by default a fifth of its propeller discs. Another one:
  `<robosim:body_drag_area>` (m² for each propeller) in the motor's `<plugin>`; `<robosim:zero_thrust_advance>0</robosim:zero_thrust_advance>` leaves the thrust alone.
- **Aeroplanes** feel it at each strip of a wing ([aircraft.md](aircraft.md)); those with Gazebo's `LiftDrag` and `AdvancedLiftDrag` once for each surface. **Rain and snow** slant and drift with it, and more drops hit a lens that looks into it.

## Flown in it

PX4, unchanged, with the wind across the way:

| | Result |
|---|---|
| `x500`, 102 m between the buildings, calm | at most 0.71 m beside the path |
| 5 m/s | 0.94 m |
| 8 m/s with gusts of 5 m/s | 1.13 m |
| `mountain_gusts` | 0.75 m |
| `robosim_trainer`, take-off, circuit, landing, 6 m/s with gusts of 3 m/s from ahead | lands on the runway |
| the same, 4 m/s straight across | touches down 1 m beside the middle, then the wind turns it off the runway while it rolls out, 16 m |
| the same, `mountain_strong` (13 m/s at the height of the circuit) | flies the circuit but gives up the landing: too much for 2 m of wings |

## Limits

- PX4's own `rc_cessna` has no pitot tube: PX4 makes its airspeed up from the speed over ground. It flies up to about 3 m/s and gets lost at 5. `robosim_trainer`
  has a real one.
- An aeroplane in PX4 does not steer against a wind from the side while it rolls out.

- No shelter behind buildings, no updraft at slopes: the air goes through everything.
- Heights count from z = 0, not from the terrain.
- Other things (boxes, cars, balloons) feel only Gazebo's `<wind>` with its `WindEffects`, not this field.
- When a recording plays, everything within it is carried along at one speed; the real eddies change while they travel.
