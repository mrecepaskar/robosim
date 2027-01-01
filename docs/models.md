# Models: files beside a mesh

A model for robosim is an SDF model of Gazebo. Text files beside a mesh, with its whole name in front, make its picture better or cheaper.
Physics and Gazebo itself do not read them.

| File | A line holds | |
|---|---|---|
| `MESH.instances` | `x y z yaw scale` of a copy, for paint also `r g b` | the mesh is drawn once for each line instead of once: all windows of a street, all trees of a park |
| `MESH.levels` | distance in metres, file or `-` | a simpler mesh from that distance on; `-`: nothing |
| `MESH.finish` | `paint`, or `glass 0.3` | the varnished paint of a car; glass that hides 0.3 of what lies behind it |
| `IMAGE.season` | see [trees](trees.md) | leaves that open, turn and fall with the time of the year |
| `MESH.glow` | `r g b luminance share`, for a lamp also `candela range x y z` | shines after sunset |

`luminance` is in cd/m² (a lit window 3, the glass of a street lamp 60), `share` says how many of the copies shine: with 0.3 about every third window is lit.
With `candela` and `range` (metres) each copy also lights what is around it, from the point `x y z` of the mesh. The 64 lamps nearest to the camera
do so, the six nearest of them with shadows.

```
1 0.66 0.33 60 1 500 28 0.25 0.25 2.98
```

## The library

![All of them](images/library_all.jpg)

About 400 models in 18 groups can be dragged into any world in the window, or put there with `add_model` and with `<include><uri>model://NAME</uri></include>`. The world
`village` is built of them. `robosim_car` and `robosim_van` have wheels that turn: [they drive](routes.md). Sizes are real ones in metres.

| Group | Models |
|---|---|
| Cars | `car_ambulance` `car_box_truck` `car_compact` `car_coupe` `car_estate_80s` `car_hatchback` `car_luxury` `car_pickup` `car_saloon` `car_saloon_80s` `car_suv` `covered_car` `robosim_car` `robosim_van` |
| Houses | `garage` `house_cottage` `house_earth_roof` `house_family` `house_row` `house_ruin` `house_rural_blue` `house_rural_brick` `house_rural_cream` `house_rural_rough` `house_rural_white` `house_villa` `house_village` `shed` |
| Apartments | `flats_five` `flats_old` `flats_shop` `flats_ten` |
| Public | `control_tower` `fuel_station` `kiosk` `mosque` `school` `shop_corner` |
| Work | `building_shell` `cardboard_box` `compressor` `crate_plastic` `factory_large` `factory_small` `generator` `guard_house` `hangar_large` `hangar_small` `ladder` `office_glass` `pallet_boxes` `warehouse` `wet_floor_sign` |
| Farm | `barn` `combine` `combine_yellow` `corn_20` `greenhouse` `hay_bales` `pivot_150` `silo` `sprinkler_line` `tractor` `tractor_drill` `tractor_plough` `tractor_trailer` `wheat_20` |
| Roads | `bridge_ramp` `bridge_road` `footpath` `guard_rail` `highway_40` `parking_lot` `rail_track` `road_cross` `road_crossing` `road_curve_45` `road_curve_90` `road_dirt` `road_end` `road_straight_10` `road_straight_20` `road_straight_40` `road_tee` `roundabout` |
| Street | `aircon` `bench` `bike_stand` `bollard` `bollard_lamp` `bus_stop` `charging_station` `fire_hydrant` `flood_light` `fountain` `litter_bin` `manhole_cover` `old_tyre` `park_lamp` `planter` `playground` `post_box` `road_barrier` `street_lamp` `street_lamp_double` `street_lamp_old` `traffic_cone` `traffic_light` `traffic_light_green` `trash_can` `wheelie_bin` `wheelie_bin_blue` |
| Signs | `billboard` `sign_children` `sign_crossing` `sign_curve_ahead` `sign_direction` `sign_no_entry` `sign_parking` `sign_priority` `sign_roadworks` `sign_roundabout` `sign_speed_30` `sign_speed_50` `sign_speed_90` `sign_stop` `sign_yield` |
| Fences | `fence_iron` `fence_steel` `fence_wood` `gate_steel` `wall_brick` `wall_concrete` `wall_stone` |
| Trees | `log_dry` `log_small` `quiver_tree` `stump_cut` `stump_moss` `tree_bush` `tree_fir_large` `tree_fir_slim` `tree_hornbeam` `tree_linden` `tree_maple` `tree_maple_autumn` `tree_oak` `tree_palm` `tree_palm_small` `tree_poplar` `tree_spruce` `tree_willow`, and 58 species of Turkey, each young, grown and old: [trees and forests](trees.md) |
| Plants | `bushes_8` `ferns_3` `flower_bed` `grass_10` `grass_dry_10` `grass_tall_10` `hedge_4` `hedge_low` `meadow_10` `nettles_3` `reeds_5` `rooibos_group` |
| Rocks | `cliff` `rock_block` `rock_flat` `rock_large` `rock_low` `rock_moss` `rock_needle` `rock_round` `rock_wall` `rock_wide` `rocks_moss` `rocks_row` `rubble_4` `stones_10` |
| Garden | `garden_chair` `garden_table` `picnic_table` `potted_plant` `wooden_crate` |
| Power | `electricity_pole` `pole_wires_40` `pole_wood` `pylon_lattice` `pylon_wires_200` `solar_table` `transformer_box` `utility_box_01` `utility_box_02` `wind_turbine` |
| Works | `barrel_01` `barrel_02` `barrel_03` `cell_tower` `chimney` `chimney_stack` `container_blue` `container_green` `container_grey` `container_red` `hand_truck` `industrial_storage_cart` `oil_tank` `pipe_rack` `propane_tank` `storage_tank` `water_tower` |
| Building site | `cable_drum` `concrete_pipes` `pallet_bricks` `scaffolding` `site_fence` `site_office` `tower_crane` |
| Robotics | `calibration_board` `drone_dock` `flag_race` `gate_arch` `gate_round` `gate_square` `ground_station` `helipad` `landing_pad` `marker_0` `marker_1` `marker_2` `marker_3` `target_board` `wind_sock` |

Houses, roads, signs, fences, street furniture, towers and gates are made by `scripts/assets/*.py` out of measures; so another width, another number of storeys or another colour is one line there.
The signs follow the Vienna Convention. Garden furniture, barrels, crates, rocks and some plants are scans of [Poly Haven](https://polyhaven.com) (CC0).

Most cars are works of Daniel Zhabotinsky and ministephen under CC BY 4.0: whoever passes them on names the authors, see NOTICE.
`scripts/assets/cars.py` made them ready: metres, x forward, wheels on z = 0, three simpler meshes for the distance.

The leaf trees that stand in the worlds are species of [trees.md](trees.md), put there by `stand` of `scripts/assets/trees.py`; they follow the season.
The older broadleaf trees of the library, such as `tree_oak`, are green all year and are grown by `scripts/assets/grow.py`. Limbs follow the habit of the species, twigs grow towards free space in the crown,
and every branch is as thick as all those it carries together. The leaves are scans of real ones. Another height, another crown or another seed there
gives another tree. Conifers put a whorl of branches around their stem every year, and their needles are drawn.
From 45 m on a tree has fewer sprays, each with more leaves on it, so that these stay as large as they are; from 250 m on it is a picture.
