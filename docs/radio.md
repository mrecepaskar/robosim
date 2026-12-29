# Radio links

Two vehicles, or a vehicle and its ground station, talk through a radio module here: a packet takes time in the air, gets lost behind a hill, collides
with somebody else's, and is drowned by a jammer. The model comes from the owner's swarm project, where it was built for 24 drones; robosim adds the
walls and hills of the world.

```xml
<model name="scout" xmlns:robosim="https://robosim.dev">
  <robosim:radio profile="esp32c5_6m" at="0,0,0.1"/>          <!-- on a model -->
</model>
<world>
  <robosim:radio name="ground" place="0,0,2" profile="esp32c5_6m"/>   <!-- on a mast, without a model -->
  <robosim:radio_air wall_loss="10" noise="10"/>
  <robosim:jammer name="noise" at="50,0,2" power="30" frequency="2442"/>
</world>
```

While it runs the same goes through the service `radio` ([services.md](services.md)), in the window under Settings of a model, from Python
(`world.tell("radio", ...)`) and as `set_radio` for AI agents:

| Words | |
|---|---|
| (nothing) | which radios, jammers and profiles there are |
| `model=x500_0 profile=sik_433` | gives a model a radio, or changes the one it has |
| `radio=x500_0/radio power=10` | changes one; without values it tells all of them |
| `radio=ground place=0,0,2` | one that stands somewhere |
| `radio=ground remove` | |
| `from=x500_0 to=ground bytes=60` | the budget of that link: distance, power, noise, margin, share of packets lost, and what each effect takes |
| `links` | all of them, short: `link="FROM TO metres dBm margin loss blocked walls"` |
| `air exponent=2.2 noise=10` | what holds for all links |
| `jammer=noise at=50,0,2 power=30` | with `model=NAME` it goes along; `remove` |

## Settings of a radio

| Key | Meaning | Default |
|---|---|---|
| `profile` | the module, see below; it sets all that follows, and what stands beside it changes that | `esp32c5_6m` |
| `net` | only radios of the same net and frequency hear each other | `main` |
| `power`, `legal` | dBm it sends with, and the most that antenna and power together may have (EIRP) | profile |
| `frequency`, `bandwidth` | MHz | profile |
| `bit_rate` | Mbit/s | profile |
| `sensitivity`, `noise_figure`, `capture` | dBm that a packet needs; dB; how much stronger the better one of two at once must be | profile |
| `access` | `csma`: listens before it talks; `tdma`: takes turns | profile |
| `preamble`, `overhead`, `sense`, `queue` | µs, bytes, dBm above which it waits, packets | profile |
| `delay`, `jitter` | ms in cables and drivers on either side | 1, 0.3 |
| `relay_hops`, `relay_beyond` | others pass a packet on so often; only for those farther away than so many metres | 0, 0 |
| `antenna`, `gain`, `null`, `axis` | `dipole` or `all`; dBi; the hole along the rod in dB; direction of the rod | `dipole`, 2.15, -20, `0,0,1` |
| `at`, `link` | place on the model; on this link of it | `0,0,0.1`, the model |
| `airframe` | whether a body around it takes something | yes on a model |
| `address`, `peer` | its name in messages; to whom goes what comes from its port | the model, all |
| `listen`, `to` | UDP, see below | |
| `reach`, `reach_first` | for modules that choose rate and power: how many metres away it should be heard, 0 for as far as they can; whether every datagram begins with it | 30, no |
| `on` | | yes |

| Profile | |
|---|---|
| `esp32c5_1m`, `esp32c5_6m`, `esp32c5_5g_6m`, `esp32c5_6m_tdma` | ESP32-C5 with broadcast frames (ESP-NOW), 2.4 or 5.2 GHz |
| `esp32c5_auto`, `esp32c5_5g_auto` | the same module, 2.4 or 5.2 GHz, choosing 6, 9, 12 or 18 Mbit/s and the power for every packet: only as loud as `reach` needs, so that many radios have room beside each other |
| `microhard_pmddl2450` | Microhard pMDDL2450, 8 MHz wide |
| `sx1262_lora_sf7` | LoRa at 869.5 MHz: slow and far |
| `sik_433`, `sik_915` | Holybro SiK telemetry radio, 100 mW, 64 kbit/s |
| `rfd900x` | RFDesign RFD900x, 1 W, 64 kbit/s |
| `elrs_24_250hz` | ExpressLRS 2.4 GHz, 250 packets a second |

Power and sensitivity are those of the makers' data sheets. What the makers do not say is assumed: noise figure, capture margin, delays, and
the lengths of turns and headers of the SiK family.

## Talking

- **Topics:** send a `gz.msgs.Dataframe` to `/model/MODEL/radio/NAME/send` (a place without a model: `/radio/NAME/send`); `dst_address` is empty for
  all, or an address. What arrives comes on `.../received`, with `rssi`, `delay` and `hops` in its header. `.../state` tells twice a second how well each other
  radio is heard (`gz.msgs.Param_V`). `ros_gz_bridge` knows these types.
- **UDP:** with `listen="14650"` a radio takes datagrams from a program on this computer and sends them; with `to="127.0.0.1:14550"` it hands on what it
  hears. Without `to` it answers to whoever spoke to it last. So MAVLink, or your own protocol, runs through the air without a change.
- **Rate and power for every packet:** with `reach_first="yes"` the first two bytes of a datagram are for the module, not for the air: the reach in metres, low byte
  first. A real module gets such a word from its computer too.
- **For one receiver, such as video:** with the highest bit of these two bytes set, a byte with the length of an address and the address follow. Such
  a packet waits until nothing else has to be sent, goes out as fast as the reach allows (up to 36 Mbit/s with the ESP32-C5), and is sent again up to three
  times until the receiver has it, as Wi-Fi does. That a confirmation gets lost is left out.
- **PX4 and QGroundControl:** `robosim WORLD --px4 --datalink sik_433` puts a radio on the vehicle and one on the ground and leads MAVLink through them.

## What it reckons with

| Effect | How |
|---|---|
| Distance | free space, exponent 2.05 |
| Ground | the reflected ray with its phase, over the ground below the two |
| Walls, hills, vehicles | from the shapes of the world: 10 dB for each surface (`wall_loss`), or the way over the top or past the sides, bent at one edge (ITU-R P.526), whichever takes less; the ground lets nothing through |
| Trees | 0.2 f^0.3 d^0.6 dB, f in MHz, d in metres of crown |
| Antenna | its pattern turns with the vehicle; two rods across each other hear little |
| Airframe | up to 10 dB when the other one is on the far side of the body |
| Fading | fast (Rice, 13 dB) and slow (2 dB over 20 m), the same in both directions |
| Channel | air time, back-off, collisions, hidden stations, a queue that overflows |
| Jammers | their power within the channel, through the same walls |

Checked in `tests/radio_test.cpp` (free space, wall and edge by hand, UDP, jammer) and `tests/radio_link_test.cpp` (text books and data sheets).
**Not compared with a real radio:** real boards with small antennas lose 10 to 20 dB more; `air extra_loss=15` is a careful plan. One material
for all walls; several edges behind each other count as one; radios of the same net are taken to know nothing of other nets on their frequency.
The wall between two radios is looked at anew every second, or when one of them has moved by half a metre.

Gazebo's own `RFComms` and `CommsEndpoint` work as before, apart from this.
