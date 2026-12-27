Gazebo's physics on MuJoCo: the plugin `mujoco/` of https://github.com/gazebosim/gz-physics (Apache-2.0, `LICENSE`), as of
commit 63bd83ab, with its open pull request 1149 (height maps, by Davide Faconti). Both are written for the Gazebo after
Harmonic; here they are built against Harmonic's libraries and the released MuJoCo 4.1, which `scripts/get_mujoco.sh` fetches.
Changed here:

- Strings and vectors of `mjSpec` are read and written by MuJoCo's functions only. The released `libmujoco.so` holds LLVM's C++
  library, whose `std::string` differs from GCC's, so touching them ended the program (`GetShape`, meshes, height maps).
- What gz-physics 7 and gz-math 7 do not have: the engine's version, `gztrace`, copying a vector as an array.
- `gz/` holds the headers of the newer gz-physics that it needs.
- Friction comes from the SDF file (`ode`, else `bullet`), and of two shapes that touch the lower one counts, as in the other
  engines; `rolling_friction` is left out, as with `dart`. An elliptic friction cone and `impratio` 10, so that things at rest do not creep.
- `MeshPieces.cc`: MuJoCo collides the convex hull of a mesh, so a wood was one solid block. A mesh is cut into its connected
  parts; a part that is not convex is taken triangle by triangle (up to 20,000).
- Accelerations of links, without which an IMU felt nothing, and the force and torque that a joint transmits.
- The force and normal of a contact are those on the first shape; the sign was turned.
- `<gravity>false</gravity>` of a link.
- A height map has the same spacing of its samples as in the other engines (size / samples).
- `Heightfield.cc`: boxes and cylinders stand on a height map with their corners. MuJoCo makes one contact for each triangle of the
  ground, so a drone on a cell of 4 m stood on one point and rocked for ever.

What it lacks: the added mass of water, so models for under water need `dart`.
