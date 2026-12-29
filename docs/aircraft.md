# robosim::Aircraft

A gz-sim system for aeroplanes. The model gives the shape of the wings, the body and the propeller; lift, drag, stall,
prop wash and the current of the motor follow from it. It runs in robosim and in Gazebo Harmonic.

It stands in for two systems of Gazebo, `LiftDrag` and `MulticopterMotorModel`:

| | `LiftDrag` and `MulticopterMotorModel` | `robosim::Aircraft` |
|---|---|---|
| Lift | one straight line per surface, another one after the stall | each strip of the wing by itself, from its own air; the strips and the tail feel each other through their vortices |
| Stall | at one angle, at once, for the whole surface | begins at some strips and spreads, comes late when the nose rises quickly, goes back late; one wing alone can stall, so the plane drops it, and rolling keeps itself going (autorotation) |
| Induced drag | none, or a constant | from the vortices; less of it near the ground (ground effect) |
| Turning, rolling, side-slip | what the places of the surfaces give | damping of roll, pitch and yaw, a wing in the wake of the other, the body that wants to turn across the air |
| Thrust | speed of the motor squared, whatever the speed of the plane | the blades meet the air at a smaller angle the faster it flies: the thrust falls, and there is a highest speed |
| Motor | takes the speed that it is told, after a delay | volts, amperes, torque: heavy air, a tired battery or a big propeller slow it down |
| Propeller | thrust and torque | also wind milling and standing, slanting air (P-factor), gyroscopic moments, its wash and swirl over wing and tail |
| Servos | hold everything | the air pushes back on the flaps; a servo that is too weak gives way |
| Wings | hold everything | break when their root is bent harder than `wing_strength` |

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
| `body_station` | A cross-section of the body, from the nose to the tail, as many as needed: `at` (x y z), the area of that slice seen from the `side` and from the `top` (m²). They give the forces of the body in a side-slip and at large angles | |
| `wing_strength` | Moment (Nm) at the root that breaks a wing; 0: it never breaks | 0 |
| `wing_mass` | Mass (kg) of one half of the wing; its weight and inertia work against the lift that bends them | 0 |
| `turbulence` | Wind speed 6 m above the ground (m/s) for gusts after the Dryden model; 0: none. An older way, on top of the [wind](wind.md) of the world, which each strip and propeller feels at its own place | 0 |
| `seed` | Of the gusts | 1 |

## surface

| Element | Meaning | Default |
|---|---|---|
| `name` | | |
| `pose` | Middle of the quarter chord line; the span runs along y. A fin has a roll of 1.5708. Nose up is a negative pitch | 0 |
| `span`, `chord`, `tip_chord` | The chord changes evenly from the middle to both ends | 1, 0.2, `chord` |
| `strips` | Each sees its own air, so rolling, turning and a stall of one wing come out by themselves | 6 |
| `main` | A wing; its area, chord and span are those of the plane, and it can break | false |
| `aspect_ratio` | Of the whole wing, when this is a half | span / mean chord |
| `zero_lift_angle`, `stall_angle`, `drag`, `moment` | Of the airfoil in a wind tunnel, wall to wall: what the wing makes of it comes out by itself | -0.05, 0.26, 0.012, -0.04 |
| `slope`, `highest_lift` | Lift per radian, and the most there is | 6.0, 1.3 |
| `lowest_lift`, `low_stall_angle` | The same upside down | as above for a section without camber |
| `stall_return` | How much smaller the angle must get before the air lies on again (rad) | 0.035 |
| `reynolds` | That `drag` belongs to; slower and smaller has more | 200 000 |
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
| `ramp` | Seconds that the speed controller takes from nothing to full throttle | 0.1 |
| `highest_current` | Amperes that it lets through the motor | no limit |
| `motor_number`, `max_command` | The entry of the command and its value at full throttle | 0, 1000 |
| `visual_slowdown` | The drawn propeller turns this many times slower; faster than 30 rad/s it is drawn as the haze that eyes and cameras see | 10 |

## Topics

- In: `/<model>/command/motor_speed` (`gz.msgs.Actuators`), as Gazebo's motor model; PX4 sends it.
- Out: `/model/<model>/aircraft` (`gz.msgs.Param`, 10 Hz): `airspeed`, `angle_of_attack`, `side_slip`, `lift`,
  `drag`, `thrust`, `current` (A from the battery), `air_density`, `rpm`, `stalled` (share of the wing), `load_factor` (g, upwards from the plane),
  `wing_load` (share of `wing_strength`), `height` (over the ground, up to 200 m).

## How good it is

The wing is a lifting line with horseshoe vortices, solved at every step, over sections that remember (stall that comes and goes late after
Goman and Khrabrov, lift that lags after Jones). The propeller is computed from its blades. Checked in `tests/`, at every change:

| Against | |
|---|---|
| Theory of a plain wing of aspect ratio 6 | slope of the lift 4.60, theory 4.53; induced drag 0.0073, theory 0.0075; near the ground within 0.06 of Wieselsberger's formula |
| Wind tunnel, Clark Y ([UIUC](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/)) | lift within 0.05 until the stall |
| Wind tunnel, propellers APC 10x5 and 10x7 (UIUC Propeller Data Site; J. B. Brandt, R. W. Deters, G. K. Ananda, O. D. Dantsker, M. S. Selig) | thrust coefficient within 0.008, power coefficient within 0.004; the blade section was fitted to these two |
| The maker's data of the APC 12x6E, 0 to 35 m/s ([APC](https://www.apcprop.com/technical-information/performance-data/)) | thrust within 4 % of that at rest, torque 5 to 12 % too high; nothing was fitted |

Two more by hand, with other programs that are not part of robosim (`scripts/aero`):

- `compare_vlm.py`: the Talon in the vortex lattice of [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox). Lift 4.58 and 4.51 per radian, damping in roll
  -0.48 and -0.43, in pitch -3.4 and -3.0, roll by side-slip -0.074 and -0.091. The neutral point is 3 % of the chord further forwards here, since the lattice has no body.
- `compare_jsbsim.py`: the same Talon with the same sticks in [JSBSim](https://github.com/JSBSim-Team/jsbsim), which gets the coefficients of our model as a table. After
  12 s of an elevator pulse the two are 0.5 m/s and 1.6 m apart, after aileron or rudder at most 4 degrees of bank and 5 of heading. This checks the
  equations of motion, not the coefficients.

`scripts/fly_aerobatics.py` flies the Talon in the simulator by servos and motor alone: full speed, loop, rolls, stall, tight turn, landing.

Not modelled: flutter and bending wings, the heat of motor and speed controller, blade tips near the speed of sound, air that moves along with the
plane (added mass), a pusher propeller in the wake of the wing. A full spin is not compared with anything.

## Planes that are thrown

```xml
<model name="glider">
  <robosim:launch speed="10.4" pitch="15" height="1.7" length="1.6"/>
```

A model with this line, and `xmlns:robosim="https://robosim.dev"` in its `<sdf>`, takes off as from a hand or a catapult. One second after one of its motors
is told to turn, it is lifted `height` metres, held with its nose `pitch` degrees up, and thrown forwards: `speed` m/s after `length` metres. Then it is on its own.
PX4 has to idle when it is armed (`FW_THR_IDLE=0.06`) and to wait for the throw (`FW_LAUN_DETCN_ON=1`, `RWTO_TKOFF=0`).

The service `launch` ([services.md](services.md)) tells how it stands (`waits`, `lifted`, `held`, `thrown`, `flies`) and changes it: `model=glider speed=12`, `model=glider now`, `model=glider auto=no`.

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
