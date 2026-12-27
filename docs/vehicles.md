# Vehicles

Twenty-seven of robosim's own fly with PX4, besides those that PX4 brings along (`x500`, `x500_depth`, `rc_cessna`, `standard_vtol` ...).
`robosim --list` names them, `robosim airfield --px4 NAME --no-gcs` starts one, `commander takeoff` flies it.

![All of them](images/vehicles.jpg)

## Multicopters

Weight and size are the makers' where the name of a product is given; the power is what the battery gave while PX4 hovered here.

| Name | What it is | Weight | Hovers with |
|---|---|---|---|
| `nano_27g` | Nano quadrotor for indoors, after the Crazyflie 2.1 | 27 g, 92 mm | 7 W |
| `quad_80g` | Small quadrotor for lessons, after the Ryze Tello | 87 g | 21 W |
| `mini_249g` | Folding camera drone, after the DJI Mini 4 Pro | 249 g | 36 W |
| `cinewhoop` | Ducted quadrotor to film indoors | 310 g | 121 W |
| `racer_5inch` | Five-inch racer, seven times its weight in thrust | 650 g | 235 W |
| `camera_folder` | Folding camera drone, after the DJI Mavic 3 | 895 g | 106 W |
| `quad_phantom` | Camera quadrotor on fixed legs, after the DJI Phantom 4 Pro | 1.39 kg | 183 W |
| `hexa_550` | Hexacopter to build oneself, in the size of a DJI F550 | 2.1 kg | 339 W |
| `quad_inspire` | Film quadrotor with raised arms, after the DJI Inspire 2 | 4.0 kg | 493 W |
| `quad_matrice` | Industrial quadrotor, after the DJI Matrice 350 RTK | 7.3 kg | 706 W |
| `octo_1000` | Octocopter that lifts a film camera, after the DJI S1000+ | 9.5 kg | 1.26 kW |
| `hexa_sprayer` | Farm hexacopter with 30 litres, after the DJI Agras T30 | 66.5 kg | 10.9 kW |
| `robosim_scout` | PX4's X500 with a day and a thermal camera and a battery that gets empty | 2.1 kg | |

## Aeroplanes

The speeds are the slowest, the usual and the fastest in level flight; how it stalls, turns and climbs follows from its shape ([aircraft.md](aircraft.md)).

| Name | What it is | Weight, span | Stall / cruise / fastest | Take-off |
|---|---|---|---|---|
| `glider_1500` | Foam glider with a pusher motor, of the kind of the Bixler | 1.05 kg, 1.50 m | 6.8 / 13.0 / 27.7 m/s | hand |
| `wing_820` | Small delta wing with a camera for flying by video | 0.64 kg, 0.82 m | 9.2 / 17.0 / 32.3 m/s | hand |
| `mapper_1160` | Mapping wing, after the senseFly eBee X | 1.5 kg, 1.16 m | 10.4 / 15.0 / 32.0 m/s | hand |
| `soarer_3000` | Thermal glider with a folding propeller | 2.1 kg, 3.00 m | 6.5 / 11.0 / 24.9 m/s | hand |
| `ranger_1900` | Long-range pod and boom, after the Skywalker 1900 | 2.7 kg, 1.90 m | 8.3 / 16.0 / 30.4 m/s | hand |
| `wing_2120` | Flying wing, after the Skywalker X8 | 3.3 kg, 2.12 m | 9.2 / 20.0 / 33.8 m/s | catapult |
| `twin_1960` | Survey aeroplane with two motors, after the MakeFlyEasy Believer | 4.3 kg, 1.96 m | 9.6 / 20.0 / 38.0 m/s | catapult |
| `scan_3100` | Long-endurance observer, after the ScanEagle | 18.5 kg, 3.11 m | 22.9 / 27.0 / 48.4 m/s | catapult |
| `aero_1500` | Aerobatic aeroplane, after the Extra 300 | 2.45 kg, 1.49 m | 7.2 / 20.0 / 38.0 m/s | runway, 23 m |
| `bush_2100` | Bush plane with big tyres and flaps | 4.8 kg, 2.11 m | 8.2 / 17.0 / 34.2 m/s | runway, 38 m |
| `vtol_2500` | Four rotors to lift, one to push | 8.2 kg, 2.49 m | 12.2 / 20.0 / 38.0 m/s | upright |
| `male_12m` | Observer of 12 m span, after the Bayraktar TB2; it carries nothing | 650 kg, 11.84 m | 26.3 / 38.0 / 60.6 m/s | runway, 540 m |
| `robosim_talon` | [X-UAV Talon](talon.md), measured part by part | 2.73 kg, 1.72 m | 8.6 / 15 / 36 m/s | runway, 43 m |
| `robosim_trainer` | High wing for a first flight on wheels | 2 m | | runway, 33 m |

Planes without wheels are lifted and thrown by the simulator as soon as PX4 is armed: [how](aircraft.md#planes-that-are-thrown).

## How near to the real ones

- They are models **after** these products: not made, checked or endorsed by their makers, whose names belong to them.
- Taken from what the makers publish: weight, span or diagonal, size of the propellers, battery, highest speed. Sources: DJI's pages of
  [Mini 4 Pro](https://www.dji.com/mini-4-pro/specs), [Mavic 3](https://www.dji.com/mavic-3-classic/specs) and [Matrice 350](https://enterprise.dji.com/matrice-350-rtk/specs),
  [Bitcraze](https://www.bitcraze.io/products/crazyflie-2-1/), [ArduPilot on the Believer](https://ardupilot.org/plane/docs/airframe-believer.html),
  [Insitu](https://www.insitu.com), [AgEagle](https://ageagle.com), [Wikipedia on the TB2](https://en.wikipedia.org/wiki/Bayraktar_TB2).
- Estimated: airfoils, places of the parts and so the inertia, efficiency of the motors, everything about `glider_1500`, `wing_820`, `bush_2100`, `aero_1500`, `soarer_3000`
  and `vtol_2500`, the wing area of `male_12m` and `scan_3100`. The combustion engines of those two are electric here, with the same power.
- PX4's gains are computed from the model by `scripts/assets/planes.py` and `copters.py`; they are not the makers' and not for the real vehicle.
- Only the Talon was compared with a real one in detail.

`python3 scripts/vehicle_test.py NAME...` flies any of them with PX4 without a picture: take-off, hovering or circling, a fast leg, landing. All of the above pass.

## One of your own

A folder in `vehicles/` with `model.sdf` and `px4.params` is a vehicle; the first line of the parameters, `AIRFRAME=`, says which of PX4's airframes it starts from
(4001 quadrotor, 4003 aeroplane, 4004 one that takes off upright). Its origin lies on the ground under it. `scripts/assets/fleet.py` and `copters.py`
show how a vehicle of twenty lines gets its shape, weight, inertia, aerodynamics and gains; `build/tools/trim` (from `scripts/aero/trim.cpp`) tells how a model flies: stall, trim, stability.
