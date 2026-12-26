# Models: files beside a mesh

A model for robosim is an SDF model of Gazebo. Text files beside a mesh, with its whole name in front, make its picture better or cheaper.
Physics and Gazebo itself do not read them.

| File | A line holds | |
|---|---|---|
| `MESH.instances` | `x y z yaw scale` of a copy, for paint also `r g b` | the mesh is drawn once for each line instead of once: all windows of a street, all trees of a park |
| `MESH.levels` | distance in metres, file or `-` | a simpler mesh from that distance on; `-`: nothing |
| `MESH.finish` | `paint`, or `glass 0.3` | the varnished paint of a car; glass that hides 0.3 of what lies behind it |
| `MESH.glow` | `r g b luminance share`, for a lamp also `candela range x y z` | shines after sunset |

`luminance` is in cd/m² (a lit window 3, the glass of a street lamp 60), `share` says how many of the copies shine: with 0.3 about every third window is lit.
With `candela` and `range` (metres) each copy also lights what is around it, from the point `x y z` of the mesh. The 64 lamps nearest to the camera
do so, the six nearest of them with shadows.

```
1 0.66 0.33 60 1 500 28 0.25 0.25 2.98
```

## The library

These models can be dragged into any world in the editor, or put there with `add_model` and with `<include><uri>model://NAME</uri></include>`:

| Models | |
|---|---|
| `car_saloon` `car_suv` `car_hatchback` `car_coupe` `car_compact` `car_luxury` | cars of today, with an interior behind the glass |
| `car_saloon_80s` `car_estate_80s` | cars of the eighties |
| `car_pickup` `car_box_truck` `car_ambulance` | vehicles for work |
| `robosim_car` | the SUV with wheels that turn: [it drives](routes.md) |
| `tree_linden` `tree_maple` `tree_hornbeam` `tree_oak` | broadleaf trees, 8 to 15 m high |
| `tree_fir_large` `tree_fir_slim` `tree_spruce` | conifers |

The vehicles are works of Daniel Zhabotinsky and ministephen under CC BY 4.0: whoever passes them on names the authors, see NOTICE.
`scripts/assets/cars.py` made them ready: metres, x forward, wheels on z = 0, three simpler meshes for the distance.

The broadleaf trees are grown by `scripts/assets/grow.py`. Limbs follow the habit of the species, twigs grow towards free space in the crown,
and every branch is as thick as all those it carries together. The leaves are scans of real ones. Another height, another crown or another seed there
gives another tree. Conifers put a whorl of branches around their stem every year, and their needles are drawn.
From 45 m on a tree has fewer sprays, each with more leaves on it, so that these stay as large as they are; from 250 m on it is a picture.
