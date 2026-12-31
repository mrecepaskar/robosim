# Clouds, and the sky of a real place

24 kinds of clouds. They are volumes that the sun lights, that throw shadows on the ground and go with the wind of their height. A drone can fly through them.
Usually nobody has to choose them: the weather, the month, the hour and the temperature do.

![Twelve skies](images/clouds.jpg)

*From the left: cumulus humilis, cumulus congestus, cumulonimbus; stratocumulus, altocumulus floccus, altocumulus undulatus; altocumulus lenticularis, cirrus
uncinus, cirrocumulus; contrails, rain, an evening in June.*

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
| `cumulus_humilis` | low | 1300 / 700 | 450 | flat fair-weather clouds |
| `cumulus_mediocris` | low | 1300 / 800 | 1100 | heaps as high as wide |
| `cumulus_congestus` * | low | 1100 / 700 | 3600 | towers like cauliflowers, a shower may follow |
| `cumulus_fractus` | low | 500 / 350 | 260 | torn shreds in wind or below rain |
| `cumulus_radiatus` * | low | 1200 / 800 | 700 | streets along the wind |
| `stratocumulus` | low | 1100 / 700 | 420 | a sheet of soft lumps with gaps |
| `stratocumulus_undulatus` * | low | 1200 / 800 | 350 | rolls side by side |
| `stratocumulus_open` * | low | 900 / 700 | 600 | rings behind a cold front, over sea |
| `stratus` | low | 300 / 200 | 320 | a grey sheet, low |
| `nimbostratus` | low | 700 / 450 | 3500 | thick and dark, rain or snow for hours |
| `cumulonimbus_calvus` * | low | 1000 / 700 | 7000 | a tower that still has a round top |
| `cumulonimbus` | low | 1000 / 700 | 10000 | a thundercloud with its anvil |
| `altocumulus` | middle | 3600 / 3000 | 260 | many small lumps, a mackerel sky |
| `altocumulus_floccus` * | middle | 3900 / 3200 | 350 | tufts with ragged feet |
| `altocumulus_castellanus` * | middle | 3500 / 3000 | 900 | small turrets in rows; thunder later |
| `altocumulus_undulatus` * | middle | 3800 / 3200 | 250 | ripples |
| `altocumulus_lenticularis` * | middle | 3800 / 3300 | 700 | smooth lenses that stand still behind mountains |
| `altostratus` | middle | 3200 / 2700 | 1500 | a grey veil, the sun like behind ground glass |
| `cirrus_fibratus` | high | 9500 / 8000 | 600 | long fine threads |
| `cirrus_uncinus` * | high | 9200 / 7800 | 900 | hooks: heads that trail falling ice |
| `cirrus_spissatus` * | high | 9800 / 8200 | 1200 | dense patches, left over from anvils |
| `cirrocumulus` * | high | 8500 / 7200 | 200 | tiny grains and ripples |
| `cirrostratus` * | high | 9000 / 7500 | 1000 | a milky veil, often with a ring around the sun |
| `contrails` * | high | 10500 / 9500 | 250 | trails of airliners, fresh and spread |

Those with a * come with the add-on `skies` (12 MB): `robosim packs add skies`, or *Add-ons* in the window. Without it robosim draws the nearest relative in their place.

## Wind

Clouds go with the wind at their own height, which is stronger than on the ground and turned to the right of it, south of the equator to the left; the one near the ground is that of
[wind.md](wind.md). Even over a calm ground it blows up there. Lenticular clouds stand still, as they do behind mountains. The way they go depends on the time of the simulation alone:
the same run gives the same sky.

## What it costs

A window of 1280 x 720 on a Radeon RX 7800 XT over the airfield: 4.3 ms a picture without clouds, 6 to 7 ms with them. A low sun costs a little more.

## Not there

- Inside of a thick cloud the picture is too blue; a real one is white or grey there.
- Clouds do not form, grow or rain by physics, and rain falls everywhere, not only below its cloud. They do not carry a plane up.
- High clouds are drawn on the sky: a plane at 10 km does not fly through them.

## Make a kind

One line in `src/cloud_kinds.inc` describes a kind, `scripts/assets/clouds.py KIND` makes its map `assets/skies/KIND.png` (1024 x 1024, it repeats): red says in which order places
fill with cloud as the share grows, green how high the cloud is there, blue how firm its edge is, alpha where an anvil spreads. How billows look stands in `LookOf` in
`RobosimWeather.cpp`. `scripts/assets/climates.py` makes the table of climates. Checked in `tests/clouds_test.cpp`, `tests/sky_test.py` and `tests/change.txt`.
