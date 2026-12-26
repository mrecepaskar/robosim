# Models: files beside a mesh

A model for robosim is an SDF model of Gazebo. Text files beside a mesh, with its whole name in front, make its picture better or cheaper.
Physics and Gazebo itself do not read them.

| File | A line holds | |
|---|---|---|
| `MESH.instances` | `x y z yaw scale` of a copy | the mesh is drawn once for each line instead of once: all windows of a street, all trees of a park |
| `MESH.levels` | distance in metres, file or `-` | a simpler mesh from that distance on; `-`: nothing |
| `MESH.glow` | `r g b luminance share`, for a lamp also `candela range x y z` | shines after sunset |

`luminance` is in cd/m² (a lit window 3, the glass of a street lamp 60), `share` says how many of the copies shine: with 0.3 about every third window is lit.
With `candela` and `range` (metres) each copy also lights what is around it, from the point `x y z` of the mesh. The 64 lamps nearest to the camera
do so, the six nearest of them with shadows.

```
1 0.66 0.33 60 1 500 28 0 0 -0.25
```
