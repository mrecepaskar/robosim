# Scenarios that test themselves

One file says who flies where; robosim flies it in every wind and weather you name, several at once and faster than real time, without a window,
and tells what passed. For a mission before the first real flight, for a change in PX4 or in your own program, and for every push in CI.

```bash
robosim test survey          # comes along; for your own: robosim test my_mission.toml
```

```
survey: 3 cases, 3 at once, ~/robosim/tests/survey-20261227-203100
  PASS  calm               5/5 points, 2.6 m beside the way, lands 0.1 m off at 0.4 m/s  (71 s in 26 s)
  PASS  cold rain          5/5 points, 2.7 m beside the way, lands 0.1 m off at 0.5 m/s  (72 s in 27 s)
  PASS  gusts              5/5 points, 2.9 m beside the way, lands 0.1 m off at 0.5 m/s  (77 s in 29 s)
3 of 3 passed. ~/robosim/tests/survey-20261227-203100/report.html
```

It ends with 0 when all passed, 1 when one failed, 2 when the file has a mistake. It judges by where the vehicle really was in the simulation, not by
where PX4 believed it to be: a wrong GNSS is found out.

## The file

[TOML](https://toml.io), metres and degrees, x east, y north, z up. This is the whole of [scenarios/survey.toml](../scenarios/survey.toml):

```toml
name = "survey"
world = "airfield"                  # from robosim --list, or an .sdf file
speed = 3                           # times real time, at most; on a busy computer it goes slower by itself, so that PX4 can follow

[[vehicle]]                         # one or more, each with a PX4 of its own
type = "x500"                       # from robosim --list
at = [0, -20, 0.05]                 # x, y, z, and if wanted roll, pitch, yaw
points = [[0, -20, 12], [40, -20, 12], [40, -32, 12], [0, -32, 12], [0, -20, 12]]
speed = 6                           # m/s

[limits]
time = 200
off_route = 3
landing = 2
tilt = 40

[[case]]
name = "calm"

[[case]]
name = "gusts"
wind = {speed = 6, direction = 200, gust = 4}

[[case]]
name = "cold rain"
sky = "rain"
temperature = 3
wind = {speed = 4, direction = 90}
```

**A vehicle** also takes `name` (otherwise `x500_0`, `x500_1` ...), `after` (seconds that it starts later than the first), `land = false` (it stays at the last point, and the case
ends when all are there), `reach` (how near to a point counts; 10 m, as PX4
has it in NAV_ACC_RAD, for aeroplanes 90 m), and `parameters = {MPC_XY_VEL_MAX = 8}` for its PX4. A multicopter lands at its last point, an aeroplane where it took off, in the same direction.

**A case** takes `sky` or `weather = {...}` ([weather](weather.md)), `wind = {...}` ([wind](wind.md), also measured ones: `{record = "mountain_gusts"}`), `temperature`, `parameters`,
`limits` that differ from the others, `events`, `physics = "mujoco"` ([engines](physics.md)), and `repeat = 5`: the same again, each time in another stretch of the wind.

A start inside the ground, where it rises, is put onto it; `events.txt` tells by how much.

**Events** happen so many seconds after the first mission has begun, in one case, or in all when they stand at the top of the file:

```toml
[[case]]
name = "a motor stops"
events = [{at = 30, set = "motor", to = "model=x500_0 motor=1 speed=0"}]

[[case]]
name = "jammed"
events = [{at = 25, set = "sensor", to = "sensor=x500_0/navsat_sensor jamming=30"}, {at = 40, set = "px4", to = "commander mode auto:rtl"}]
```

`set` is one of the [settings](services.md): `motor`, `sensor`, `battery`, `wind`, `weather`, `temperature`, `radio`; or `px4` for a command of PX4's console, to all vehicles.

## Limits

| | It fails when | Unless given |
|---|---|---|
| `time` | not all have landed after so many seconds | 300 |
| `off_route` | it was farther beside the way between two points, metres. PX4 cuts corners: about 3 m at 6 m/s; a smaller NAV_ACC_RAD makes it go nearer | no limit |
| `landing` | it stands farther from where it should land | no limit |
| `touchdown` | it touches the ground faster, m/s downwards | 2.5 |
| `tilt` | it tilted more in the air, degrees | no limit |
| `battery` | less is left, %; for vehicles with a battery of their own | no limit |
| `apart` | two vehicles came nearer in the air, metres | no limit |
| `hits` | it touched walls, trees, or another vehicle more often | 0 |

A point that was not reached, a PX4 that does not arm, and a vehicle that lies on its side fail always.

## To look on

`robosim show FILE` flies the same file live in the window: it opens the world, puts the vehicles there with the wind and weather of the first case (or of `--case NAME`),
gives each a PX4, and draws the way each has flown in a colour of its own. It judges nothing. The window stays open afterwards, and a click on a vehicle works as always;
Ctrl+C in the terminal ends all. `--headless` flies without a window, `--close` ends by itself when all have landed.

## With a program of your own

Your program can fly the vehicles instead of PX4's missions: name it in the scenario, and it is started in every case and judged like a mission.

```toml
program = "python3 my_program.py"   # started in the folder of the scenario
```

It starts when all PX4s are ready to fly. The environment variable `ROBOSIM_VEHICLES` names a JSON file with a list of the vehicles, each with

| | |
|---|---|
| `name`, `type`, `at`, `points` | as in the scenario; points are not needed then, but without them there is no `off_route` |
| `mavlink` | where to listen, `udpin:127.0.0.1:14720`: a connection of its own for each vehicle, also beyond the tenth, where PX4 puts all on one port. For MAVSDK `udpin://127.0.0.1:14720` |
| `system` | its MAVLink system id |
| `ros` | before its topics in ROS 2 when a Micro XRCE-DDS agent runs on port 8888: `/px4_20/fmu/out/...` |

A case ends when every vehicle has landed and switched off, or the program ends with an error, which fails the case. What it prints stands in `program.txt`.
`speed` is 1 then unless you set it, as most programs go by the clock on the wall; `ROBOSIM_SPEED` tells it.
[fleet.toml](../api/examples/fleet.toml) and [fleet.py](../api/examples/fleet.py) fly three multicopters at once, with pymavlink.

`robosim show FILE --ready` puts the vehicles there with their PX4s, flies nothing, and prints where each listens; the same list is in `~/.local/state/robosim/vehicles.json`.
Then start your program, by hand and as often as you like. `robosim show twenty --ready`: twenty aeroplanes that wait for you.

## What it leaves

`~/robosim/tests/NAME-TIME`, or the folder after `--out`:

- `report.html`: the table, and each flight from above and from the side; one file that opens anywhere
- `report.json`: the same for programs; `junit.xml` for CI
- for each case a folder: the true track of each vehicle (`x500_0.csv`), `events.txt`, and PX4's own logs (`state/robosim/px4/*/log`)
- with `--record` also a [recording](building.md#recordings): `robosim FOLDER/gusts/recording` shows the flight in the window

`--case gusts` flies only that one, `--jobs 2` two at once. Otherwise as many run as processor and memory bear.

## Twenty at once

`robosim test twenty` sends twenty different aeroplanes of less than 5 kg round the airfield, each with a PX4 of its own, in calm air and in gusts. All take off, fly
their four points and land on strips of their own; for a minute all twenty are in the air together. On a Ryzen 5 7600 (6 cores)
the calm flight runs in real time, the one in gusts at 0.9 of it; beside other heavy work both fall to about half. It takes about 2 GB of memory. To see it live: `robosim show twenty`
(another 4 GB). To look at it later: `robosim test twenty --case calm --record --out FOLDER`, then `robosim FOLDER/calm/recording`, which needs no PX4 and less computer;
that recording is 4.5 GB.

## In CI

It needs no graphics card. A step for GitHub Actions on `ubuntu-24.04`:

```yaml
- run: |
    git clone --depth 1 https://github.com/mrecepaskar/robosim && robosim/install.sh
    ~/.local/bin/robosim test tests/survey.toml --out report
- uses: actions/upload-artifact@v4
  if: always()
  with: {name: flights, path: report}
```

An AI agent has the tool `test_scenario`, which takes the same file.

## Limits of its own

- The vehicles are those that PX4 flies. Cameras make no pictures here; record the flight and play it for them.
- A second run is close to the first, but not the same to the last digit: PX4 runs as a program of its own beside the simulation.
