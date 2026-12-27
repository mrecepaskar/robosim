# robosim_talon

![The model in the air, and its motor and keel](images/talon.jpg)

The X-UAV Talon of 1718 mm span, a V-tail pusher made of EPO foam, for PX4. It is the first of a library of real aircraft.

```bash
robosim airfield --px4 robosim_talon --no-gcs
```

It rolls on the wheels of the kit, takes off, flies missions, does loops, rolls and stalls, and lands on the runway. The nose holds an industrial
camera with a global shutter behind the dome (topic `.../robosim_talon_0/link/base_link/sensor/camera/image`), and 20 lithium-ion cells feed a motor
of 250 g.

It was made from public pictures and data; X-UAV had no part in it and does not endorse it. "X-UAV" and "Talon" belong to their owners.
The markings are drawn after the photographs, not copied. The model carries the name and sign of the ANATEK team, the Turkish flag and the number
ANT-001: `TAIL_NUMBER` and the lines with `stick(` in `scripts/assets/talon.py` change them.

## Where each number is from

**Published**

| | Value | Source |
|---|---|---|
| Span, length | 1718 mm, 1100 mm | [Flash Army](https://flasharmy.com.ua/en/komplekt-dlya-zbirki-aviamodeli-x-uav-talon-epo-1718mm-11687), [ReadyMadeRC](https://www.readymaderc.com/products/details/xuav-talon-kit) |
| Flying weight | 2.5 to 3.0 kg | the same |
| Centre of gravity | 75 mm behind the leading edge at the root | manual of the kit, quoted by [Team-Legit](https://team-legit.com/x-uav-talon-v3-1718mm-airplane-kit-epo.html) |
| Servos, propeller | two of 17 g and two of 9 g, up to 12 inches | the sellers above |
| Motor | SunnySky X3525 KV880: 250 g, 42.5 mm wide, 50 mm long; thrust and current with an APC 12x6E | [BuddyRC](https://www.buddyrc.com/products/sunnysky-x3525-brushless-motors-520kv-880kv), [ReadyMadeRC](https://www.readymaderc.com/products/details/85638) |
| Propeller | APC 12x6E, its thrust and torque in moving air | [APC](https://www.apcprop.com/technical-information/performance-data/) |
| Battery | 5S4P of 18650 cells, 13.4 Ah, 1.0 kg | an owner's [film of his Talon](https://youtu.be/02VKJyb0P8c), whose motor and propeller are these, too |
| Camera | Basler ace 2 a2A1920-160ucBAS: 1920 x 1200, global shutter, 29 x 29 mm box; drawn at 960 x 600 | [Basler](https://docs.baslerweb.com/a2a1920-160ucbas) |
| Airfoil | lift, stall and moment of the Clark Y at a Reynolds number of 300 000 | [UIUC low-speed airfoil tests, volume 3](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/) |

The kit is sold without a motor. The sellers name a smaller one (2814 KV900 with an 11x7).

**Measured from photographs**

Outline of the wing and tail, the body, hinges, seams, wheels, plywood parts and markings. The cameras of four photographs were solved together with the
shape; the published span and length give the scale. The body, a tube with a keel that begins and ends at the rear, was fitted to frames of the film above. Laid over three of the photographs, the outline of the model covers 93 to 97 % of theirs (intersection over union).

| | |
|---|---|
| Wing | 0.500 m², aspect ratio 5.9, mean chord 302 mm, 3.8° up against the body |
| V-tail | 0.098 m², each half 32.6° up, about 1.9° nose down (within 1°) |
| Both together | 0.598 m²; the sellers write 60 dm² |

**Estimated**

- The airfoil: a section like the Clark Y looks right in the photographs, but its maker does not name it.
- The weight of each part. `scripts/assets/talon.py` adds them up: foam at 28 kg/m³, carbon tubes, plywood, electronics, wires, glue. The battery
  is moved until the centre of gravity is right, and it ends up in the nose, where it fits.
- What a wing bears (40 Nm at its root, from its carbon tube), and what a servo holds (0.2 Nm).
- The resistance of a cell (13 mΩ) and the limit of the speed controller (80 A).
- The drag of body and wheels, and which autopilot, radio and wires are inside.

## What comes out

| | |
|---|---|
| Mass | 2.83 kg, 1.83 kg without the battery |
| Inertia about the centre of gravity | roll 0.10, pitch 0.33, yaw 0.42 kg m² |
| Full throttle, standing | 32 N at 61 A with a full pack that does not sag |
| Highest speed in level flight | 30 m/s with this battery, which sags to 16 V under the load; 36 m/s if it kept 19 V |
| Why it ends there | the thrust falls from 32 N to 16 N at 36 m/s, and that is the drag |
| Stall | 8.7 m/s, highest lift coefficient 1.18 at 13.6 degrees; it begins between body and ailerons |
| Power in level flight | 104 W at 14 m/s, 136 W at 16 m/s, 177 W at 18 m/s; the film shows 126 to 180 W at 14 to 17 m/s |
| Gliding | 7.4 m for each metre of height at 10 m/s, with the propeller turning in the wind |
| Diving with the motor off | 42 m/s |
| Rolling | 230 degrees a second at 20 m/s with 20 degrees of aileron |
| Turn at 60 degrees of bank | 2.0 g, radius 44 m at 27 m/s; theory 42 m |
| Full elevator at 45 m/s | 14 g if the servos could hold it: the wings break |
| Neutral point | about 11 % of the chord behind the centre of gravity |

`tests/flight_test.cpp` compares the drive with the maker's table from 500 gf to full throttle: 3170 gf at 53 A, measured 3100 gf at 50 A; at part load the current is within
10 %. One number was fitted for that: 50 mΩ, which stands for all losses. `tests/airframe_test.cpp` flies what the table above says.
[aircraft.md](aircraft.md) tells how the forces are found and what they were compared with.

**Not compared with a flight log of a real one of this size.** Its small sister of 1.3 m, `talon_1300`, was, and came out well: [realism.md](realism.md#aeroplanes). Whoever has a log of the
large one with a pitot tube and a current sensor: the same script compares it.

## Flown

| `scripts/fly_plane.py`, PX4: runway take-off, circuit, landing | |
|---|---|
| Calm | touches down at 1.1 m/s, stops 0.5 m beside the middle line |
| Head wind with gusts (6 m/s, 3 m/s) | touches down at 1.1 m/s, stops 2.1 m beside it |
| 4 m/s straight across | touches down at 1.3 m/s, 0.7 m beside the middle, then the wind takes it 20 m aside while it rolls out: the wheel of the kit does not steer |

| `scripts/fly_aerobatics.py`, servos and motor alone | |
|---|---|
| Full throttle at 10 m | 30 m/s |
| Loop from 32 m/s | 38 m high |
| Stall with the wings level | the nose drops at 8.2 m/s, 19 m lost until it flies again |
| Turn at 62 degrees of bank | 2.1 g, held at full throttle |

The main wheels of the kit stand 15 cm behind the centre of gravity, so the elevator lifts the nose only at 20 m/s: it leaves the ground late.
Real ones are mostly thrown by hand; that is not modelled yet.
