# Fields, meadows and rocks

What lies on the ground: 85 surfaces, from a seedbed to ripe wheat, from a salt crust to ledges of rock, and the year of a farm that says when each of them is seen.
`robosim farmland` is a plain of 3 km with all of it: 287 fields, tracks, a dry stream, a salt pan, a stony ridge with steppe. The airfield and the village stand among such fields too.
`robosim highland` is hill country: narrow fields that follow the slopes, banks with thorns between them, gullies, a village, a road in the valley. `robosim harvest` is the plain in
July with [machines at work](routes.md#machines-in-the-fields).

![The same fields in May, July, November and January](images/fields.jpg)

Seven worlds have no field at all: [land that nobody tills](#land-that-nobody-tills).

`pasture` comes with robosim. The others are in one [add-on](addons.md): `robosim packs add land`. All 85 surfaces come with robosim.

## It follows the year and the weather

```
weather season=5.2          # rape in blossom, wheat in ear, maize just up
weather season=7.7          # stubble, straw in swaths, sunflowers in blossom
weather season=11 wet=1     # winter wheat comes up, the rest is ploughed; dark wet soil
weather season=1.5 snow_cover=0.4
```

(the words of the service `weather`, see [weather](weather.md))

| What changes | How |
| --- | --- |
| Month | Each crop is sown, grows, blossoms, ripens, is cut, and the soil is worked again; neighbours are some weeks apart. Meadows and steppe turn green and brown with the warmth of the place |
| Drought | Crops turn pale, first where the soil is thin. Clay shows its cracks |
| Rain | Soil gets dark, straw less so; water stands in ruts, in the yard and on the salt pan. The cracks close |
| Snow | It fills the seedbed first; clods, stubble and grass look out of it longest |
| Wind | Waves run through standing crops with the gusts that also reach the aircraft. A share of the ripe cereals lies flat |

Fields are pictures, not things: a drone flies through the wheat and lands on the soil. From near one looks between the plants, and the crop stands up at the edge of its field; whole stalks
to touch are not there. Lidars and depth cameras see the ground.

## Land that nobody tills

![Badlands, a mountain pasture and limestone hills](images/wild.jpg)

| World | What it is |
| --- | --- |
| `robosim badlands` | 2 km of bare clay hills in grey, red and cream layers, cut by runnels; a dry wash, steppe with low bushes at their feet |
| `robosim pasture` | 3 km of a highland pasture in June: turf with heaps of stones and the paths of animals, a brook, walls of rock with scree below them, the last snow |
| `robosim limestone` | 2.5 km of limestone hills in late summer: ledges and pavements of grey rock, red earth, dry grass, kermes oak and juniper |
| `robosim dunes` | 2 km of sand: crescents up to 40 m high that the wind piled up, with a sharp edge and a slope of 33 degrees in their lee, gravel and dry clay between them |
| `robosim canyon` | A real place as it was measured from the air: Horseshoe Bend of the Colorado River in Arizona; you start at the edge, 330 m above the water, and the river turns back on itself below |
| `robosim glacier` | A tongue of ice between peaks at 3200 m: crevasses, blue ice, bands of stones, drifts of packed snow |
| `robosim volcano` | A volcano that went out long ago: its worn cone, 200 m high, under grass and junipers, a lake of 100 m in the crater, and old lava under moss at its foot |

![Dunes, a canyon, a glacier and an extinct volcano](images/bare_land.jpg)

Their land is not noise: `erode.cpp` lets rain run over it for ages. Water gathers, cuts valleys, hard layers stand out as steps, and what gets too steep slides.
The same numbers then say what lies where: stones below the walls, green where water gathers, bare rock on the steps. Each boulder is a thing that stops a drone;
each world has tens of thousands of them, and a step of the simulation still takes well under a millisecond.

`badlands.py`, `pasture.py` and `limestone.py` are examples for land of your own, and with the class `Land` of `wilds.py` a world such as `glacier.py` has 90 lines; with `look OUT.jpg` they draw it from above in less than a minute and write nothing. `F.paint` takes a map of numbers
instead of polygons, and `drawn=True` says that the photo from above has the colour and the surface only the grain.

## A ground of your own

`scripts/assets/farmland.py` is the example. A field is a polygon and what grows on it:

```python
import fields as F
mine = [F.Field([(0, 0), (180, 0), (180, 90), (0, 90)], "wheat", angle=0, lines=24),        # tramlines each 24 m
        F.Field([(0, 95), (180, 95), (180, 160), (0, 160)], "sunflower", shift=.4),         # sown twelve days later
        F.Field([(200, 0), (260, 20), (240, 90)], "rock_ledges")]                           # a surface that stays
F.write(models, "my_ground", mine, west=-500, north=500, size=1000)
```

Crops with a calendar: `wheat` `barley` `wheat_dry` `maize` `sunflower` `canola` `beet` `potato` `cotton` `pulses` `alfalfa` `lavender` `vineyard` `black` `fallow_poppy` `fallow_white` `fallow_violet` `hay` `pasture` `steppe`. A calendar of your own is a dictionary of months and looks, like those in `scripts/assets/fields.py`.
`centre=(x, y)` lets the rows run in arcs about a place, as they do along a hill; `round=True` is for a field below an arm that turns about its middle. `F.late("wheat")` is the calendar
of the part of a field that the machines reach some days later. `F.quilt` covers a whole land with fields of the usual shares.

## The surfaces

Our own ones are grown plant by plant as geometry and drawn from above with colour, height, slope and shade, so the sun of the simulator lights them. The 18 with a name of Poly Haven behind them are photographs
from [Poly Haven](https://polyhaven.com) (CC0). `scripts/assets/surfaces.py NAME` makes one anew.

| Name | What it is | Metres it covers |
| --- | --- | --- |
| `soil_seedbed` | Fine soil, harrowed and rolled for the seed | 4.0 |
| `soil_harrowed` | Soil after the cultivator: clods in shallow stripes | 4.0 |
| `soil_ploughed` | Ploughed land: furrow slices, open and rough | 4.0 |
| `soil_cracked` | Clay that dried out: plates with open cracks | 4.0 |
| `salt_crust` | Salt lake in summer: white plates with raised seams | 4.0 |
| `asphalt` | Asphalt of a country road, with patches and cracks | 4.0 |
| `gravel` | Gravel of a dry stream: round stones on sand | 4.0 |
| `yard` | Trodden earth of a farmyard | 4.0 |
| `track` | Lanes of a farm track, pale with dust | 4.0 |
| `cereal_sprout` | Cereal two weeks after sowing: thin green lines | 4.0 |
| `cereal_tillers` | Winter cereal in early spring | 4.0 |
| `cereal_stems` | Wheat in April, knee-high | 4.0 |
| `wheat_green` | Wheat in ear | 4.0 |
| `wheat_turning` | Wheat that turns yellow | 4.0 |
| `wheat_ripe` | Ripe wheat | 4.0 |
| `barley_green` | Barley in ear, silky with awns | 4.0 |
| `barley_ripe` | Ripe barley | 4.0 |
| `cereal_poor` | Wheat of a drought: short, thin and pale | 4.0 |
| `stubble` | Stubble with chaff | 4.0 |
| `straw` | Straw in a swath | 4.0 |
| `stubble_burnt` | Stubble that was burnt | 4.0 |
| `maize_young` | Maize, knee-high, in rows | 4.0 |
| `maize` | Maize with tassels, higher than a man | 4.0 |
| `maize_dry` | Ripe maize, dry | 4.0 |
| `sunflower_young` | Sunflowers, knee-high | 4.0 |
| `sunflower` | Sunflowers in flower, all looking one way | 4.0 |
| `sunflower_dry` | Ripe sunflowers with hanging heads | 4.0 |
| `canola_young` | Canola as rosettes in autumn and winter | 4.0 |
| `canola` | Canola in flower | 4.0 |
| `canola_pods` | Canola with ripe pods | 4.0 |
| `beet` | Sugar beet, closed | 4.0 |
| `beet_young` | Rows of young beet on open soil | 4.0 |
| `potato` | Potatoes in bloom on their ridges | 4.0 |
| `cotton_green` | Cotton in leaf | 4.0 |
| `cotton` | Cotton ready to pick: white bolls | 4.0 |
| `pulses` | Chickpeas or lentils: low, fine-leaved, soil between | 4.0 |
| `alfalfa` | Alfalfa before a cut, with violet heads | 4.0 |
| `lavender` | Lavender in flower, cushion beside cushion | 4.0 |
| `pasture` | Grazed pasture: short turf with herbs and molehills | 4.0 |
| `meadow` | Meadow before the cut, tall grass | 4.0 |
| `meadow_flowers` | Meadow in flower: buttercups, daisies, clover | 4.0 |
| `meadow_poppies` | Fallow land red with poppies | 4.0 |
| `meadow_chamomile` | Fallow land white with chamomile | 4.0 |
| `fallow_violet` | Fallow land violet with vetch and larkspur | 4.0 |
| `weeds` | Land left alone: thistles, dry stalks, bare spots | 4.0 |
| `steppe` | Steppe in summer: dry tussocks, thorny cushions, stones | 4.0 |
| `steppe_green` | Steppe in spring | 4.0 |
| `grass_dry` | Dry standing grass of late summer | 4.0 |
| `reeds` | Reeds and rushes of wet ground | 4.0 |
| `vineyard` | Vines in leaf | 4.0 |
| `vineyard_bare` | Vines in winter | 4.0 |
| `turf_grazed` | Mountain pasture that sheep keep short, with low herbs and their droppings | 4.0 |
| `turf_stony` | Pasture with half sunk stones | 4.0 |
| `scree` | Slope of broken stones, from fist to bucket | 4.0 |
| `scree_fine` | Grit and small stones that frost broke from the rock | 4.0 |
| `stone_plates` | Stony desert: plates and stones pressed into baked earth | 4.0 |
| `limestone` | Bare limestone: blocks that rain furrowed, with earth and grass in the joints | 4.0 |
| `clay_crust` | Clay of bare hills: a swollen crust of crumbs over fine cracks, with runnels | 4.0 |
| `wash` | Bed of a dry wash: silt with ripples, curled flakes and pebbles | 4.0 |
| `soil_red_stony` | Red earth of limestone land with pale stones and dry grass | 4.0 |
| `snow_old` | Snow of last winter: cups that the sun melted, with dust in them | 4.0 |
| `rock_slope` | Pasture on a slope with outcrops of rock (`rocky_terrain_02`) | 90 |
| `rock_ledges` | Blocks and ledges of bedrock (`rocky_terrain`) | 90 |
| `rock_broken` | Broken rock (`aerial_rocks_02`) | 50 |
| `rock_boulders` | Boulders and broken bedrock (`rocky_terrain_03`) | 90 |
| `grass_rock` | Turf with stones in it (`aerial_grass_rock`) | 15 |
| `ground_rock` | Stony ground (`aerial_ground_rock`) | 20 |
| `rock_plates` | Plates of rock with sand between (`coast_land_rocks_01`) | 20 |
| `sand_ripples` | Sand with ripples of wind and water (`aerial_beach_01`) | 30 |
| `sand` | Sand (`aerial_sand`) | 15 |
| `mud` | Mud with the tracks of tyres (`aerial_mud_1`) | 8 |
| `dirt` | Trodden earth (`dirt_aerial_02`) | 20 |
| `river_stones` | Pebbles of a river (`ganges_river_pebbles`) | 2 |
| `soil_red` | Red soil with stones (`red_laterite_soil_stones`) | 2 |
| `forest_soil` | Forest floor with twigs (`forrest_ground_01`) | 2 |
| `rock_mossy` | Rock with moss and lichen (`mossy_rock`) | 3 |
| `mud_cracked` | Bed of a river that fell dry (`mud_cracked_dry_riverbed_002`) | 2 |
| `sandstone` | Sandstone with joints (`sandstone_cracks`) | 2 |
| `tuff` | Pitted tuff (`rock_pitted_mossy`) | 1 |

What they look like from above was checked against films of drones over Anatolian fields; nothing of these films is in robosim.
