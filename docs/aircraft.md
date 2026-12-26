# robosim::Aircraft

A gz-sim system for aeroplanes. The model gives the shape of the wings and the propeller; lift, drag, stall,
prop wash and the current of the motor follow from it. It runs in robosim and in Gazebo Harmonic.

```xml
<plugin filename="robosim-aircraft" name="robosim::Aircraft">
  <link_name>base_link</link_name>
  <surface>...</surface>        <!-- as many as needed -->
  <propeller>...</propeller>    <!-- as many as needed -->
  <body_drag>0.014 0.07 0.05</body_drag>
  <body_centre>-0.08 0 0</body_centre>
  <turbulence>0</turbulence>
</plugin>
```

All in SI units and radians, in the frame of the link: x forwards, y left, z up.

| Element | Meaning | Default |
|---|---|---|
| `link_name` | The link that all forces act on | `base_link` |
| `body_drag` | Drag area (coefficient times area, m²) along x, y, z of what is no surface | 0 |
| `body_centre` | Where that drag acts | 0 |
| `body_volume` | Volume of the body (m³), for the moment that turns a long body further away from the air (Munk); it moves the neutral point forwards | 0 |
| `turbulence` | Wind speed 6 m above the ground (m/s) for gusts after the Dryden model; 0: none. An older way, on top of the [wind](wind.md) of the world, which each strip and propeller feels at its own place | 0 |
| `seed` | Of the gusts | 1 |

## surface

| Element | Meaning | Default |
|---|---|---|
| `name` | | |
| `pose` | Middle of the quarter chord line; the span runs along y. A fin has a roll of 1.5708. Nose up is a negative pitch | 0 |
| `span`, `chord`, `tip_chord` | The chord changes evenly from the middle to both ends | 1, 0.2, `chord` |
| `strips` | Each sees its own air, so rolling, turning and a stall of one wing come out by themselves | 6 |
| `main` | A wing: its downwash reaches the tail | false |
| `aspect_ratio` | Of the whole wing, when this is a half | span / mean chord |
| `zero_lift_angle`, `stall_angle`, `drag`, `moment` | Of the airfoil | -0.05, 0.26, 0.012, -0.04 |
| `control` | A flap that a joint moves | |

`control` has `joint`, `chord_share` (0.25), `from` and `to` (shares of the span, 0 at the negative y end) and
`gain`: joint angle times `gain` is the deflection, trailing edge down.

## propeller

| Element | Meaning | Default |
|---|---|---|
| `joint` | Turned for the eye only | |
| `pose` | The hub; x is the direction of the thrust | 0 |
| `diameter`, `pitch`, `blades` | In metres | 0.254, 0.127, 2 |
| `chord` | Times the chord of a common model propeller | 1 |
| `turning_direction` | `cw` or `ccw`, seen from behind | `cw` |
| `kv`, `resistance`, `idle_current`, `battery_voltage`, `inertia` | The motor: rpm per volt, ohm with battery and wires, A, V, kg m² of all that turns | 900, 0.05, 0.8, 14.8, 6e-5 |
| `motor_number`, `max_command` | The entry of the command and its value at full throttle | 0, 1000 |
| `visual_slowdown` | The drawn propeller turns this many times slower | 10 |

## Topics

- In: `/<model>/command/motor_speed` (`gz.msgs.Actuators`), as Gazebo's motor model; PX4 sends it.
- Out: `/model/<model>/aircraft` (`gz.msgs.Param`, 10 Hz): `airspeed`, `angle_of_attack`, `side_slip`, `lift`,
  `drag`, `thrust`, `current`, `air_density`, `rpm`.

## How good it is

`tests/flight_test.cpp` compares the propeller with wind tunnel measurements of the APC 10x5 and 10x7
(UIUC Propeller Data Site; J. B. Brandt, R. W. Deters, G. K. Ananda, O. D. Dantsker, M. S. Selig). The thrust
coefficient is off by at most 0.008 and the power coefficient by 0.004. The blade profile was fitted to these
same two, so other propellers will be less exact. The surfaces follow W. Khan and M. Nahon, "Real-time modeling
of agile fixed-wing UAV aerodynamics" (2015); they are not compared with measurements yet.

Not modelled: the swirl of the prop wash, ground effect, and flutter.

## Motors that fail

The service `motor` ([services.md](services.md)), or `set_motor` of AI agents, breaks motors of multicopters and aeroplanes while they fly:

| Key | |
|---|---|
| `model`, `motor` | the vehicle; the number of the motor in its model, all without it |
| `speed` | share of the speed that it is told to turn with; 0 stands still |
| `thrust` | share of the thrust that a damaged propeller still gives |
| `vibration` | how many times as rough as a good one it runs; the IMU feels it |
| `good` | repaired |

`motor=1 thrust=0.7 vibration=10` is a chipped propeller. PX4 is not told of it; its own detection of failures has to notice.
