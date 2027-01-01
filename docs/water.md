# Water

`robosim packs add water` brings four worlds:

| World | What it is |
| --- | --- |
| `robosim coast` | A sandy bay between cliffs, hills with pines behind it, the open sea before it |
| `robosim lake` | A real place as it was measured from the air: the Stellisee above Zermatt with the Matterhorn behind it, 2539 m above the sea; meadows, moraines of a glacier, pines and larches where they stand |
| `robosim river` | A river in a wooded valley: rapids, gravel banks and pools |
| `robosim delta` | The mouth of a muddy river: arms, ponds, reeds, salt flats, a shallow sea |

![The coast, the lake, the river and the delta](images/water.jpg)

## What it does

- **Wind** raises the waves, in some minutes at sea and hardly at all on a pond: how steep they are, and how far the sun glitters, follow what was measured from aircraft (Cox and Munk). `wind speed=12`
  ([wind](wind.md)) brings white horses, about 2 % of the sea at 12 m/s (Monahan).
- **The sun** makes a path of sparks where the slopes of the waves turn it towards the camera; a calm lake shows the walls behind it instead.
- **Depth** decides the colour: one sees the sand only near the shore. Each water has its own clearness.
- **The shore**: waves get steep, break, and run up the sand as foam, which goes back with the water. Ponds and lakes have none of that.
- **A river** carries its ripples along, slower at its banks; it foams where it is steep.

Water is for the eyes of the cameras. Lidars, sonars and depth cameras see its flat surface, a real lidar often sees less. It carries nothing: what falls in
sinks to the bed. In [training data](dataset.md) it has a class of its own.
Snow that lies on the shore does not lie on the bed, but the water does not freeze.

## Water of your own

Put a text file beside a flat mesh, `pond.obj.finish`:

```
water clear 6 fetch 200
```

| Word | Meaning | Unless given |
| --- | --- | --- |
| `clear` | metres down to which one sees a white disc | 8 |
| `fetch` | metres over which the wind can raise waves | 300000, a sea |
| `swell` | waves from far away: height and length in metres, and where they run to in degrees from x to y | none |
| `mesh` | metres between the points of the mesh, and how far from its middle that holds: there the surface itself moves | 0 0 |

The colour of the material is that of deep water. Its picture, when there is one, tells for each place the current (red and green, 128 is none, 8 m/s in all), how far the shore is (blue, from 12 m inland to 64 m out)
and in its cover what is open sea, sheltered or foaming. `water()` in `scripts/assets/water.py` makes all of it from a map of heights; `lake.py` is a short example.
