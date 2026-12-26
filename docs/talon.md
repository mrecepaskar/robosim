# robosim_talon

![The model in the air, from the front and from behind](images/talon.jpg)

The X-UAV Talon of 1718 mm span, a V-tail pusher made of EPO foam, for PX4. It is the first of a library of real aircraft.

```bash
robosim airfield --px4 robosim_talon --no-gcs
```

It rolls on the wheels of the kit, takes off, flies missions and lands on the runway. The nose holds a camera (topic
`.../robosim_talon_0/link/base_link/sensor/camera/image`) behind the dome, and four cells of 10 Ah feed the motor.

It was made from public pictures and data; X-UAV had no part in it and does not endorse it. "X-UAV" and "Talon" belong to their owners.
The markings are drawn after the photographs, not copied.

## Where each number is from

**Published**

| | Value | Source |
|---|---|---|
| Span, length | 1718 mm, 1100 mm | [Flash Army](https://flasharmy.com.ua/en/komplekt-dlya-zbirki-aviamodeli-x-uav-talon-epo-1718mm-11687), [ReadyMadeRC](https://www.readymaderc.com/products/details/xuav-talon-kit) |
| Flying weight | 2.5 to 3.0 kg | the same |
| Centre of gravity | 75 mm behind the leading edge at the root | manual of the kit, quoted by [Team-Legit](https://team-legit.com/x-uav-talon-v3-1718mm-airplane-kit-epo.html) |
| Servos, propeller, battery | two of 17 g and two of 9 g, up to 12 inches, 4S 10 Ah | the sellers above |
| Motor | SunnySky X2820 KV920: 138 g, 35 mm wide, thrust and current with an APC 11x7 | [SunnySky](https://en.rcsunnysky.com/x-fixedwingseries/1104.html) |
| Battery | 940 g, 169 x 65 x 39 mm | [Tattu 10 Ah 4S](https://www.buddyrc.com/products/tattu-14-8v-25c-4s-10000mah-lipo-battery-pack-without-plug) |
| Airfoil | lift, stall and moment of the Clark Y at a Reynolds number of 300 000 | [UIUC low-speed airfoil tests, volume 3](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/) |

The kit is sold without a motor. This one lies in the class that the sellers name (2814 KV900 with an 11x7), and its maker publishes measurements.

**Measured from photographs**

Outline of the wing and tail, the body, hinges, seams, wheels, plywood parts and markings. The cameras of four photographs were solved together with the
shape; the published span and length give the scale. Laid over three of the photographs, the outline of the model covers 93 to 97 % of theirs (intersection over union).

| | |
|---|---|
| Wing | 0.500 m², aspect ratio 5.9, mean chord 302 mm, 3.8° up against the body |
| V-tail | 0.098 m², each half 32.6° up, about 1.9° nose down (within 1°) |
| Both together | 0.598 m²; the sellers write 60 dm² |

**Estimated**

- The airfoil: a section like the Clark Y looks right in the photographs, but its maker does not name it.
- The weight of each part. `scripts/assets/talon.py` adds them up: foam at 28 kg/m³, carbon tubes, plywood, electronics, wires, glue. The battery
  is moved until the centre of gravity is right, and it ends up in the nose, where it fits.
- The places of the servos: no photograph shows them.
- The drag of body and wheels, and which autopilot, radio and wires are inside.

## What comes out

| | |
|---|---|
| Mass | 2.53 kg, 1.59 kg without the battery |
| Inertia about the centre of gravity | roll 0.099, pitch 0.217, yaw 0.305, roll with yaw 0.014 kg m² |
| Full throttle, standing | 25 N at 45 A |
| Stall | about 8 m/s |
| Neutral point | 122 mm behind the leading edge at the root; an owner writes that his Talon was neutral at 110 mm ([HobbyKing](https://hobbyking.com/en_us/x-uav-talon-fpv-v-tail-drone-epo-1718mm-kit-v2.html), comments) |
| Lift over drag at 14 m/s | 8 |
| Power in a circuit at 14 m/s | 97 W, so 10 Ah last a little over an hour |

`tests/flight_test.cpp` compares the drive with the table of SunnySky from 500 gf to full throttle: the thrust at full throttle is right within 1 %, the
current within 2 A. One number was fitted for that: 73 mΩ instead of the 28 mΩ of the windings, which stands for the losses in the speed controller, the
iron and the heat.

**Not compared with a flight log of a real Talon.** Whoever has one: it would show how good the drag and the estimated numbers are.

## Flown with PX4

| `scripts/fly_plane.py`: runway take-off, circuit, landing | |
|---|---|
| Calm | touches down at 1.2 m/s, stops 0.5 m beside the middle line |
| 6 m/s ahead with gusts of 3 m/s | touches down at 1.2 m/s, stops 0.1 m beside it |
| 4 m/s straight across | touches down 0.4 m beside the middle, then the wind takes it 14 m aside while it rolls out: the wheel of the kit does not steer |

Real ones are mostly thrown by hand; that is not modelled yet.
