# Training data

robosim writes what the cameras of the robots see to files, each picture with everything that is known about it.

```bash
robosim industrial_yard --px4 x500_mono_cam --dataset ~/data/yard --every 0.5
```

In the window "Collect" in the toolbar starts and stops it, a picture each 0.5 s in `~/robosim/datasets`. With the Unreal
project the arguments are `-RobosimDataset=FOLDER -RobosimDatasetEvery=SECONDS`; a host of its own calls `rs_collect`.
A [recording](building.md#recordings) works as the world, too: fly once, then make the pictures.

| File | What is in it |
|---|---|
| `images/CAMERA/000001.png` | the picture, with the lens and the noise of the camera |
| `instances/CAMERA/000001.png` | 16 bit: which thing a pixel shows, 0 for none; the numbers are `instance` in the annotations |
| `semantic/CAMERA/000001.png` | 8 bit: what a pixel shows: 0 nothing (the sky, or hidden by weather), 1 ground, 2 wood, 3 crowns, 4 low plants, 5 things with a number, 6 all else, such as buildings, 7 water |
| `ground/CAMERA/000001.png` | 8 bit: what the ground is: 0 no ground, 1 soil, 2 grass (and herbs, reeds, moss), 3 crops, 4 rock, 5 stones, 6 sand, 7 snow and ice, 8 water, 9 road, 10 unknown |
| `depth/CAMERA/000001.png` | 16 bit, as in KITTI: metres = value / 256, 0 for the sky, at most 256 m |
| `trees.csv` | with `--trees`: every labelled tree of the world, its number, species, place, height, crown and trunk |
| `labels/CAMERA/000001.txt`, `data.yaml` | boxes for YOLO |
| `annotations.json` | COCO: boxes and masks (run lengths), and for each thing its number through all pictures (`track_id`), and its place, size and turn as a 3D box relative to the camera; for each picture the time and the pose of the camera; for each camera its lens |

## What counts as a thing

- When something in the world has a label (`gz-sim-label-system`), all that has one, with the label as its number.
- Otherwise every model, up to 20 m in size, named like the model without the number behind it: `barrel_3` is a `barrel`.
  Larger ones are part of the landscape, and so is what was merged into one model, such as the things in `city`.
- Not the robot that carries the camera, and nothing with fewer than 9 pixels.
- Not what fog, rain or snow hides: beyond the visibility only 2 % of the contrast are left. `contrast` in the annotations says how
  much is left of each thing, 1 in clear air, so you can choose a stricter limit.

Boxes and masks hold what can be seen, not what another thing hides.

In a forest rocks and stumps are models of their own and so become classes. Give your targets a label when you do not want
that. The trees belong to the landscape until you ask for them.

## What the ground is

`ground/` tells it pixel by pixel, from the same map that the ground is drawn with, and by the month: a field is `crops` while something stands or lies on it and `soil` once it is
ploughed. Where snow covers more than half of a place it is `snow`, on all but cliffs. It is known for every world with a map of its ground ([grounds](grounds.md)): the landscapes, the farmland, the village and
the airfield. `unknown` are plain planes and images without such a map, the land beyond the edge of a world, and strips between fields. What machines harvest or plough while the simulation runs is not in it.

## Tree by tree

```bash
robosim forest_black_sea --dataset ~/data/wood --trees 150
```

Each tree up to 150 m away is a thing of its own then: a mask of its wood and its crown, a box, its species as the class, and in the annotations

```json
"tree": {"height": 27.4, "crown_diameter": 7.9, "trunk_diameter": 0.52, "place": [31.2, -14.8, 6.3]}
```

in metres, with the trunk measured at breast height and the place of its foot in the world. `track_id` is the same in all pictures, and stands in
`trees.csv` with every tree, also those no picture shows. So one flight gives data for finding single trees, for telling species, for measuring
height, crown or trunk, and with `depth` for estimating timber.

The rays meet trees as they stand in calm air. In a strong wind the tops in the picture are some decimetres beside their masks. In winter the thin twigs of a bare crown
count as crown, limbs and trunks as wood; dead trees are wood altogether.

## How it is made

Masks and depth are rays through the same lens, from the place where the camera was when its picture was drawn. So they fit
to the pixel, also with `<distortion>` and with fisheye lenses (where depth is the distance along the ray). Rays do not know
smoke or what lies behind glass, and the depth is that without weather. All colour cameras are used, whether anybody listens to them or not; a picture is late
rather than lost. In a world with trees everything stands still for nine drawings until a picture has come to rest: leaves are smaller than a pixel, and one drawing
alone is full of dots. Then the world goes on to the next moment asked for and no farther, so `--every 0.033` gives 30 pictures for each second of the flight, however long they take.
Trees change into simpler ones only far away then, too, so a forest needs more time. When the disk or the processor cannot keep up, the window waits. One of 1280 x 720 takes about 0.3 s.
`annotations.json` is brought up to date every second, so little is lost when the program is stopped hard.

`data.yaml` names the same pictures for training and validation. Better take another world, or another flight, to validate.
