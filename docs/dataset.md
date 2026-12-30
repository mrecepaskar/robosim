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
| `depth/CAMERA/000001.png` | 16 bit, as in KITTI: metres = value / 256, 0 for the sky, at most 256 m |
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

## How it is made

Masks and depth are rays through the same lens, from the place where the camera was when its picture was drawn. So they fit
to the pixel, also with `<distortion>` and with fisheye lenses (where depth is the distance along the ray). Rays do not know
smoke or what lies behind glass, and the depth is that without weather. All colour cameras are used, whether anybody listens to them or not; a picture is late
rather than lost: trees change into simpler ones only far away then, so a forest needs more time, and when the disk or the processor cannot keep up, the window waits. One of 1280 x 720 takes about 0.3 s.
`annotations.json` is brought up to date every second, so little is lost when the program is stopped hard.

`data.yaml` names the same pictures for training and validation. Better take another world, or another flight, to validate.
