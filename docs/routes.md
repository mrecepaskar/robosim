# Vehicles that drive by themselves

A car that crosses the picture, a robot that patrols a hall: give a vehicle with wheels some points, and it drives along them.

```xml
<robosim:route model="robosim_van" points="0,0 60,0 60,40 0,40" speed="10"/>   <!-- in the world, or without `model` in a <model> -->
```

| Key | |
|---|---|
| `points` | `X,Y X,Y ...`, metres of the world |
| `speed` | m/s on straight pieces, 5 when it is not given; corners are rounded and passed so slowly that nothing slides |
| `loop` | `yes`: round and round (the usual), `no`: once, and it stops at the last point |
| `heeds` | `yes`: it brakes and waits before what stands in its way, and goes on when that is gone; `no`: it does not look |

In the window: select the vehicle, press `R` or "Route" and click the places on the ground. The first place again closes a round, Enter ends a way
that is driven once, one click alone sends it there. "Stop" ends it, and `Ctrl+Z` takes it back. An AI agent: `set_route`. Everything else:
`route` in [services.md](services.md), with `model=NAME` and the same keys, or `stop=NAME`. The answer tells where it is (`along`, of `length`), how
far beside its way (`off`) and whether it `drives`, `waits` (`before=`: for what) or is `there`. It is saved with the world.

It works with every model that has a DiffDrive, AckermannSteering, MecanumDrive or TrackedVehicle system, headless, too.

## A car and a van

`robosim_car` in the library is an SUV with an interior, 4.3 m long; it drives around the park of `city`. `robosim_van` is a delivery van, 5 m long and 2 t heavy.
The motor sounds by the speed ([sound.md](sound.md)), infrared cameras see
the bonnet and tyres get warm ([infrared.md](infrared.md)), and boxes and labels are there for detectors ([dataset.md](dataset.md)). Good as
something to find and to follow from a drone.

## Limits

It knows neither roads nor right of way, and looks only straight ahead of its nose. On steep ground (over 20 degrees) it takes the hill for a wall.
Its wheels have no springs.

`tests/routes_test.cpp` measures how near the van stays to its way (0.7 m at 10 m/s, in corners) and that it waits before a wall.
