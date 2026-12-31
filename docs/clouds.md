# Clouds, and the sky of a real place

24 kinds of clouds. They are volumes that the sun lights, that throw shadows on the ground and go with the wind of their height. A drone can fly through them.
Usually nobody has to choose them: the weather, the month, the hour and the temperature do.

![Twelve skies](images/clouds.jpg)

*From the left: cumulus mediocris, streets of cumulus, cumulus congestus from among them; cumulonimbus calvus, altocumulus, altocumulus undulatus; cirrus fibratus, broken stratus from
above, stratocumulus from above; the same in the evening, stratus, cirrocumulus.*

## The sky of a real place

```bash
robosim sky Ankara                                  # what is usual there in this month at noon
robosim sky Rize --month 10 --hour 15 --draw 7      # one of the real skies of such months by chance; the same number, the same sky
robosim sky 39.9,32.9 --date 2024-06-15 --hour 14   # that day, by the record
robosim sky Ankara --set                            # and the robosim that runs gets it
```

It sets weather, clouds, temperature, wind and the sun's way at that latitude. In Python it is `world.set_sky_of("Ankara", date="2024-06-15", hour=14)`; an AI
agent has the tool `sky_of_place`. With another `draw` for each flight, a data set gets the skies of a region as often as they really occur there.

- **With a date** the hour comes from ERA5, the reanalysis of the European weather centre, through `archive-api.open-meteo.com`. That needs the internet;
  only the coordinates and the date are sent. The record is about five days behind.
- **Without one** it comes from a table of real hours of 2022 to 2024 that robosim brings along, so it works offline. The usual sky is a real hour, too, out of
  the most frequent sort: a mean of clear and grey days would be a sky that nobody ever saw.
- Places of the table: Adana, Ankara, Antalya, Beijing, Berlin, Bolu, Bursa, Cairo, Cape Town, Delhi, Denver, Diyarbakir, Dubai, Edirne, Erzurum, Istanbul, Izmir, Kayseri, Konya, Lagos, London, Madrid, Miami, Moscow, Mugla, Nairobi, New York, Oslo, Reykjavik, Rize, Rome, Samsun, San Francisco, Sanliurfa, Sao Paulo, Singapore, Sydney, Tokyo, Van, Zurich. Other coordinates take the climate of the nearest one, and the answer says how far that is.

What the record knows and what is concluded from it: temperature, humidity, rain, snow, wind and the share of the sky that low, middle and high clouds cover are
from the record. **The kinds of clouds are not**; they follow from rules: heaps when the sun heats the ground, flat or towering by how much; sheets when it does
not; a thundercloud when the record tells of thunder; ripples in strong wind; the base from temperature and humidity (125 m for each degree between them and the dew
point). So the sky is one that fits the day, not a photograph of it. A record is the mean of about 10 to 30 km; a shower may be missing.
The table does not know whether old snow lay on the ground: set `snow_cover` yourself.

## Choose the clouds

In the window: *Weather*, *Kinds of clouds*. In a world file:

```xml
<robosim:clouds cumulus_mediocris="0.4" cumulus_mediocris.base="1500" cirrus_uncinus="0.3" pattern="7"/>
```

While it runs, the [service](services.md) `clouds` takes the same words; Python has `world.tell("clouds", "altocumulus=0.6")`, an AI agent `set_clouds`.

| Key | |
|---|---|
| `KIND` | the share of the sky it covers, 0 to 1; without a number its usual share |
| `KIND.base`, `KIND.thick` | metres above z = 0 to its underside, and from there to its top |
| `pattern` | another number, another arrangement |
| `auto=yes` | the weather chooses again; so does any new `sky` or `clouds` of the weather |

Up to three low and middle kinds and one high kind at a time.

| Kind | Height | Base in summer / winter, m | Thick, m | |
|---|---|---|---|---|
| `cumulus_humilis` | low | 1300 / 700 | 480 | flat fair-weather clouds |
| `cumulus_mediocris` | low | 1300 / 800 | 1250 | heaps as high as wide |
| `cumulus_congestus` * | low | 1100 / 700 | 4850 | towers like cauliflowers, a shower may follow |
| `cumulus_fractus` | low | 500 / 350 | 380 | torn shreds in wind or below rain |
| `cumulus_radiatus` * | low | 1200 / 800 | 750 | streets along the wind |
| `stratocumulus` | low | 1100 / 700 | 840 | a sheet of soft lumps with gaps |
| `stratocumulus_undulatus` * | low | 1200 / 800 | 590 | rolls side by side |
| `stratocumulus_cells` * | low | 900 / 700 | 1410 | wide cells with clear lanes, cold air over sea |
| `stratus` | low | 300 / 200 | 520 | a grey sheet, low |
| `nimbostratus` | low | 700 / 450 | 3500 | thick and dark, rain or snow for hours |
| `cumulonimbus_calvus` * | low | 1000 / 700 | 13200 | a tower that still has a round top |
| `cumulonimbus` | low | 1000 / 700 | 13200 | a thundercloud with its anvil |
| `altocumulus` | middle | 3600 / 3000 | 160 | many small lumps, a mackerel sky |
| `altocumulus_floccus` * | middle | 3900 / 3200 | 640 | tufts with ragged feet |
| `altocumulus_castellanus` * | middle | 3500 / 3000 | 1220 | small turrets in rows; thunder later |
| `altocumulus_undulatus` * | middle | 3800 / 3200 | 150 | ripples |
| `altocumulus_lenticularis` * | middle | 3800 / 3300 | 700 | smooth lenses that stand still behind mountains |
| `altostratus` | middle | 3200 / 2700 | 1500 | a grey veil, the sun like behind ground glass |
| `cirrus_fibratus` | high | 9500 / 8000 | 600 | long fine threads |
| `cirrus_uncinus` * | high | 9200 / 7800 | 900 | hooks: heads that trail falling ice |
| `cirrus_spissatus` * | high | 9800 / 8200 | 1200 | dense patches, left over from anvils |
| `cirrocumulus` * | high | 8500 / 7200 | 200 | tiny grains and ripples |
| `cirrostratus` * | high | 9000 / 7500 | 1000 | a milky veil, often with a ring around the sun |
| `contrails` * | high | 10500 / 9500 | 250 | trails of airliners, fresh and spread |

Those with a * come with the add-on `skies` (66 MB): `robosim packs add skies`, or *Add-ons* in the window. Without it robosim draws the nearest relative in their place.

## Wind

Set another wind, and the clouds follow within a minute or two:

- They go faster or slower, and another way.
- Towers and heaps lean with it, and a strong wind tears their edges.
- When the weather chooses the kinds, a wind of 5 to 14 m/s sets the heaps in streets, more than that tears them to shreds, and a closed layer gets rolls.

Clouds go with the wind at their own height, which is stronger than on the ground and turned to the right of it, south of the equator to the left; the one near the ground is that of
[wind.md](wind.md). Even over a calm ground it blows up there. Lenticular clouds stand still, as they do behind mountains. The way they go depends on the time of the simulation alone:
the same run gives the same sky.

## What it costs

A window of 1280 x 720 on a Radeon RX 7800 XT over the airfield: 4.3 ms a picture without clouds, 6 to 9 ms with them, 11 to 21 ms for a viewer among the clouds, where they are
drawn in much finer steps. A low sun costs a little more. A kind takes 17 to 34 MB of the card's memory.

## Not there

- A thunderstorm that comes up is dark and flat below when it has its base: `cumulonimbus=0.5 nimbostratus=0.75 nimbostratus.base=1000`. `sky=storm` has both, behind its rain. A shelf that is bent like a bow is not there.
- While robosim runs, clouds move but do not form, grow or dissolve: each kind is a moment of a computation made beforehand, whose pattern repeats after 13 to 80 km. The ground becomes wet everywhere alike, also beside a shower. They do not carry a plane up.
- High clouds are drawn on the sky: a plane at 10 km does not fly through them.

## Where the shapes come from

Nobody drew or sculpted the heaps, sheets and thunderclouds. `scripts/assets/les.py` computes them: a large eddy simulation, as weather science uses it, of air
over warm ground (or below a cloud top that cools). Moist air rises, cools, and its water condenses; that warms it, so it rises on, mixes with the dry air around
it and evaporates at its edges. So undersides are flat and all at one height, tops bulge, old clouds tear into shreds. The grid is 512 x 512 x 80 to 128 points,
12 to 110 m apart. Each kind has its own air: how warm and moist it is at which height, how the wind grows, how much heat the ground gives off.
Nimbostratus, altostratus and lenticular clouds are layers with waves of all lengths, and the high clouds are ice that falls out of heads and is drawn into threads by
the wind; those are made by `scripts/assets/clouds.py`.

The air is as hazy as on a fair day over land (optical depth of its dust about 0.06), so clouds pale with the distance.

## Make a kind

1. One line in `src/cloud_kinds.inc` describes it.
2. Heaps and sheets: an entry in `CASES` of `les.py`, then `les.py KIND` (PyTorch and a graphics card, 2 to 15 minutes). It writes a moment every five minutes to `build/les`;
   the best is usually the one when most clouds still grow. Enter it in `AIRS` of `clouds.py`.
3. `clouds.py KIND` writes `assets/skies/KIND.png` and prints the thickness and period for `cloud_kinds.inc`.

The file of a low or middle kind is a grey picture of 8 squares a row: first the order in which clouds come in as the share of the sky grows, then 63 or 127 layers from below.
A value of 0.4 is the edge of a cloud; above it stands the root of its water, 3 g/kg at 1, below it the root of what is missing to a cloud, 2 g/kg at 0. High clouds are
one map of 2048 x 2048: order, thickness and grain. What is finer than the grid is added while drawing; `LookOf` in `RobosimWeather.cpp` says how much.
`scripts/assets/climates.py` makes the table of climates. Checked in `tests/clouds_test.cpp`, `tests/sky_test.py` and `tests/change.txt`.
To try another light without building: `-RobosimClouds="Again=0.6 Deep=0.2 Mie=0.03"`.
