# How close to a real flight?

This page is about how things fly. How pictures compare with those of real drones: [trees and forests](trees.md#beside-real-pictures).

`scripts/compare_flights.py REAL.ulg,... SIMULATED.ulg,...` sets PX4's logs of real and simulated flights against each other. Real ones come
from [Flight Review](https://logs.px4.io), where everybody's public logs lie (CC BY).

Compared so far: 14 flights of 14 Holybro X500 V2 (PX4 1.15 to 1.17, July 2025 to December 2026, with 1 to 8 minutes in mission mode and
no logged errors) with two tours of the `x500` in robosim, 102 m between the buildings of the industrial yard at 3 m/s. The real ones flew other
paths in unknown wind, and some have other gains, so this shows whether the simulation lies inside what real vehicles do, no more.

| | Real: middle | from, to | flights | robosim | |
|---|---|---|---|---|---|
| accelerometer noise in hover, x and y (m/s²) | 1.91 | 0.406 to 5.34 | 11 | 1.46 | |
| accelerometer noise in hover, z (m/s²) | 2.23 | 0.292 to 4.36 | 11 | 1.84 | |
| gyroscope noise in hover, x and y (deg/s) | 3.73 | 0.812 to 7.07 | 11 | 2.67 | |
| gyroscope noise in hover, z (deg/s) | 1.38 | 0.494 to 7.51 | 11 | 1.06 | |
| barometer noise in hover (m) | 0.13 | 0.108 to 0.229 | 9 | 0.216 | |
| GNSS speed against the estimate (m/s) | 0.146 | 0.0565 to 10.8 | 13 | 0.0908 | |
| tilt follows after (ms) | 160 | 0 to 260 | 14 | 240 | |
| and reaches of it (1: all) | 0.941 | 0.148 to 0.994 | 14 | 0.946 | |
| tilt error (deg) | 1.09 | 0.648 to 8.31 | 14 | 1.59 | |
| rate error (deg/s) | 5.02 | 2.56 to 19.1 | 14 | 2.14 | outside |
| behind the planned place in flight (m) | 0.237 | 0.1 to 12.9 | 12 | 0.193 | |
| tilt at 2.5 to 5.5 m/s (deg) | 7.35 | 2.68 to 16.8 | 12 | 6.46 | |

## What came of it

- **Vibration.** Gazebo's IMU read 0.003 m/s² of noise in hover, the real ones 1.9: propellers are never balanced. robosim now adds what each
  propeller does, from its speed: a tone, and noise that grows with the frequency as in the real logs. PX4's filters have something to do, and
  an algorithm that works here has met the noise of a real frame. `<robosim:vibration>` in a `<sensor type="imu">` sets how much (1: an ordinary
  quadcopter; 0: none), the environment variable `ROBOSIM_VIBRATION` does so for all.
- **Wind.** Without it the rates stayed closer to what is asked than in any real flight. With the [wind](wind.md) they do as the real ones:

  | | Real: middle | from, to | calm | 5 m/s | 8 m/s, gusts of 5 | `mountain_gusts` |
  |---|---|---|---|---|---|---|
  | rate error (deg/s) | 5.02 | 2.56 to 19.1 | 2.48 (outside) | 3.16 | 3.72 | 2.82 |
  | tilt error (deg) | 1.09 | 0.648 to 8.31 | 1.79 | 1.92 | 1.97 | 1.66 |
  | behind the planned place in flight (m) | 0.237 | 0.1 to 12.9 | 0.237 | 0.308 | 0.360 | 0.277 |
  | tilt at 2.5 to 5.5 m/s (deg) | 7.35 | 2.68 to 16.8 | 6.71 | 8.42 | 9.78 | 7.08 |

  One tour each. How strong the wind was in the real flights nobody wrote down, so this shows that the size is right, no more.
- **Not yet right:** the vehicle follows its attitude about 80 ms later than the real ones, and the barometer is a little noisier.

| Frequency (Hz) | 0.5-2 | 2-5 | 5-10 | 10-20 | 20-40 | 40-60 | 60-80 | 80-100 |
|---|---|---|---|---|---|---|---|---|
| real, x | 0.070 | 0.049 | 0.051 | 0.064 | 0.10 | 0.16 | 0.20 | 0.23 |
| robosim, x | 0.046 | 0.047 | 0.057 | 0.078 | 0.13 | 0.18 | 0.18 | 0.14 |
| real, z | 0.15 | 0.072 | 0.055 | 0.077 | 0.13 | 0.26 | 0.23 | 0.30 |
| robosim, z | 0.061 | 0.067 | 0.082 | 0.11 | 0.16 | 0.22 | 0.23 | 0.18 |

Accelerometer in flight, m/s²/√Hz, the middle of the flights.

## The logs

Thanks to those who shared them. Each opens as `https://logs.px4.io/plot_app?log=ID`.

- `14688e3b-54ba-484f-a013-ad8cd2e3a96a`
- `146f1ac8-d378-4c64-844b-06ed5e61f5a6`
- `164cf100-cb2f-4720-9ff3-d9360c971e4a`
- `51bbd6ed-89d3-4765-9977-08c7ede4d89f`
- `5dc2189c-77b4-4cbb-933b-290c35479d7d`
- `5e68ce84-cb1e-4c9e-a2d7-1c0cb6648b71`
- `767d81d2-21ba-4fbf-a495-48d743df227f`
- `9bd016f6-52a8-4920-b449-7b44683d97b7`
- `acf0067a-8bf2-4a10-91d2-0e72f906fe22`
- `b6b0f83f-1a96-48c1-bb3b-62ebbf200149`
- `d3a38a62-a907-42af-9a6d-f53f7eaa5819`
- `d92331f9-36f4-40e3-ac1f-34fd9eec14b5`
- `de6d6bdc-2c47-4b48-8f58-70b880d30ecb`
- `ecca8a17-40c1-44ae-92a4-868afb7e0c90`

# Aeroplanes

The same with the X-UAV Mini Talon, an aeroplane of 1.3 m span and about 1.5 kg that many fly with PX4: 14 real flights from three people against `talon_1300`, whose shape
and motor were set down before from the sellers' data. In the simulation PX4 flew level at 13 to 25 m/s, then glided at each speed with the motor off. `scripts/compare_planes.py` takes
the numbers from both in the same way.

| | Real: middle | from, to | flights | robosim | |
|---|---|---|---|---|---|
| power in level flight at 13 m/s (W) | 43 | 37 to 55 | 5 | 39 | |
| power in level flight at 15 m/s (W) | 49 | 37 to 55 | 8 | 44 | |
| power in level flight at 17 m/s (W) | 58 | 33 to 70 | 10 | 54 | |
| power in level flight at 19 m/s (W) | 82 | 48 to 89 | 4 | 69 | |
| accelerometer noise, along and across (m/s²) | 0.64 | 0.34 to 0.79 | 14 | 0.50 | |
| accelerometer noise, up (m/s²) | 0.93 | 0.63 to 1.78 | 14 | 0.63 | |
| sinks with the motor off at 13 m/s (m/s) | 1.10 | 0.81 to 1.40 | 47 glides | 1.49 | outside |
| sinks with the motor off at 15 m/s (m/s) | 1.47 | 1.24 to 1.71 | 47 glides | 1.86 | outside |
| sinks with the motor off at 17 m/s (m/s) | 2.01 | 1.64 to 2.23 | 47 glides | 2.39 | outside |

For the glides "from, to" is where the middle lies with 95 % certainty, by a curve through all of them; single ones went from 1 m/s upwards to 4 m/s downwards, because the air rises and falls.

- **Vibration.** The first run had 0.004 m/s²: what a propeller shakes did not reach the IMU of our aeroplanes at all. Corrected; it is now as in the real ones.
- **Power** is right within the spread, 7 to 15 % below the middle.
- **Gliding,** the model comes down faster by about 0.4 m/s. Of its sinking, 0.35 (13 m/s) to 0.61 m/s (17 m/s) is the propeller, which the wind turns; without that it would lie within the real ones. All
  glides are from one aeroplane, whose propeller may fold, and pilots like to glide where the air rises. So nothing was changed: that would need a log with the propeller written down.
- **Rolling:** real ones reach 139 to 150 degrees a second with full aileron at 17 m/s and settle in about 0.12 s; ours does 220 and 0.08 s, with a throw of the ailerons that nobody has measured on the real ones.
  Set `FW_RR_*` and the throw by your own aeroplane.

To compare your own flight, a pitot tube and a calibrated current sensor are needed:

```bash
python3 scripts/compare_planes.py MY_FLIGHT.ulg                                             # what the log says
python3 scripts/vehicle_test.py talon_1300 --speeds 13,15,17,20 --speed 3 --keep flown      # the same flown here
python3 scripts/compare_planes.py MY_FLIGHT.ulg flown/px4_20/log/*/*.ulg                    # side by side
```

The real flights, from [logs.px4.io](https://logs.px4.io), public under CC BY; thanks to those who shared them:
[1abd518b](https://logs.px4.io/plot_app?log=1abd518b-b29c-43ff-ac66-8e2b408aa7a0), [214f9cc3](https://logs.px4.io/plot_app?log=214f9cc3-7a17-40ef-9549-271ad8f30f70), [2a2661c4](https://logs.px4.io/plot_app?log=2a2661c4-81ed-4a9a-9636-24786c369a9d), [308d1daa](https://logs.px4.io/plot_app?log=308d1daa-fec9-46dc-829a-11f4995309f0), [413909f0](https://logs.px4.io/plot_app?log=413909f0-179b-4322-b337-628e93daff87), [668f84f0](https://logs.px4.io/plot_app?log=668f84f0-6fe4-4fdb-a9bc-69459ac90c91), [6bd36ed0](https://logs.px4.io/plot_app?log=6bd36ed0-76d7-4551-b72c-e2193b51d4cc), [74a5a35a](https://logs.px4.io/plot_app?log=74a5a35a-1120-47ce-a2d7-91f9ed63bafb), [7c738d21](https://logs.px4.io/plot_app?log=7c738d21-6bc7-43fb-8715-658cc5c73d91), [7ece89e0](https://logs.px4.io/plot_app?log=7ece89e0-a9b2-42c3-9a69-266a30a8d949), [96147cc1](https://logs.px4.io/plot_app?log=96147cc1-9630-4092-844d-ecb35c6cb221), [a35803cc](https://logs.px4.io/plot_app?log=a35803cc-548e-49eb-9ffb-fea0b601c0ce), [d16e2750](https://logs.px4.io/plot_app?log=d16e2750-5f62-4ac8-b4a5-e932b18fc9a8), [eca30c45](https://logs.px4.io/plot_app?log=eca30c45-1c4b-4f93-8991-ab8892c4f3a9).
