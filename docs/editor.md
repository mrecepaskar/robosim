# The editor

`robosim WORLD` opens the world with the editor over the picture (in a source tree: `scripts/run_unreal.sh WORLD.sdf`):

| | |
|---|---|
| Add | Drag a model from the library to where it should stand. The library lists every model on `GZ_SIM_RESOURCE_PATH` |
| Select | Click it in the picture or in the list, with Ctrl for several; `F` brings it into view |
| Move, turn | `W` and `E` choose the handles; hold Ctrl for steps of 0.25 m and 15 degrees; or type exact numbers |
| Size, colour | Below the numbers, for all that is selected. Models with plugins, such as drones, keep their size |
| Lights | Lamps are in the library and shine in the colour they are given. With nothing selected, two sliders move the sun, down to night |
| Weather | With nothing selected: a sky by name, from clear to blizzard, the temperature and the wind ([weather](weather.md)), or each part alone: fog, rain, clouds, wet ground, falling snow and snow that lies on all that looks up. Saved with the world as `<robosim:weather visibility="300" rain="8" clouds="1" wet="1" snow="2" snow_cover="1"/>` (metres, mm/h, 0 to 1; snow in mm of water). It stays dry under roofs; LiDARs see less far in it, by the same law as the picture, and get false returns from drops and flakes near them |
| Robots in URDF | `Ctrl+O` with a `.urdf` or `.xacro` file puts the robot into the world; those in `~/robosim/robots` are in the library. Meshes of `package://` are found around the file and in the ROS workspace that is set up in the terminal; `.xacro` needs the program xacro of ROS 2. Links without a mass, which Gazebo leaves out, get 10 g |
| Drive | The arrow keys steer the selected robot when one of its systems listens to a velocity (DiffDrive, Ackermann, tracks, Mecanum, VelocityControl, MulticopterVelocityControl); those that fly also have page up and down, and Shift for sideways |
| Routes | `R` or "Route" on a vehicle with wheels, then clicks on the ground: it drives there by itself, slows down in corners and stops before obstacles ([routes](routes.md)) |
| Joints | A slider for each joint of the selected model, also without any controller in it. When it has a JointPositionController, that gets the value on its topic. "Free" lets go |
| Pull | Hold Shift and drag anything that is not static while the time runs: it hangs on a spring |
| Topics | `T` or the tab on the left lists what sensors and programs publish. A click shows a camera's picture, a LiDAR's points in the scene, or the last message |
| Curves | "Plot" on a message lists its numbers, also roll, pitch and yaw of every quaternion. A click draws one over time, up to four a topic; the wheel changes the time span, "CSV" saves them to `~/robosim/curves` |
| Settings | "Settings" on a selected model lists its masses, friction, joints, sensors, lights and plugins, with a search and what SDF says about each. "Apply" makes the model anew with the changes, where it is; undo brings the old one back |
| Contacts | `C` shows where bodies touch and the forces there |
| Frames | `G` shows the links, joint axes, sensors and masses of the selected model. A mass is drawn as the box that has its inertia: one that does not look like the part has wrong numbers |
| Collect | Keeps a picture of every camera each half second, with masks, depth and boxes for YOLO and COCO: [training data](dataset.md) |
| Look along | `V` or "Follow": the camera goes along with the selected model. `1`, `2`, `3` look from the front, the side and above |
| Measure | `M`, then two clicks: the distance, and how much of it is east, north and up |
| Pictures | `P` keeps the picture without the panels in `~/robosim/pictures`; "Rec" at a robot's camera films it into `~/robosim/videos`, "Live" gives the address of its stream ([video](video.md)) |
| Cameras | "Lens" at a camera's picture: field of view, distortion, focus, exposure, dirt and cracks, while it runs ([cameras](camera.md)) |
| Sound | "Sound" turns it on and off; each object's own is in its settings ([sound](sound.md)) |
| Copy, delete | `Ctrl+D`, `Delete` |
| Undo, redo | `Ctrl+Z`, `Ctrl+Shift+Z` |
| Time | Space runs and stops it; the button beside "Step" makes it faster or slower. It also stops while a model is in the hand |
| Files | `Ctrl+O`, `Ctrl+S`. Worlds are plain SDF; by default they are saved in `~/robosim/worlds` |
| Camera | Hold the right button to look and fly with `WASD`, `Q`, `E`; middle button to pan; wheel to come closer |

It is off while the camera follows a model or records. `scripts/editor_test.sh` works it with
simulated mouse and keys and checks the result (`tests/topics.txt`, `tests/change.txt`, `tests/hands.txt`, `tests/insight.txt`, `tests/look.txt`, `tests/devices.txt`, `tests/dataset.txt` and `tests/settings.txt` are more scripts for it); it needs a graphics card but no screen.

## People, smoke and marks

What Gazebo's worlds use works here, too:

- `<actor>`: skinned people that walk their paths, also when a system such as `FollowActor` moves them.
  LiDARs and the robot's cameras see each step.
- `<particle_emitter>`: smoke, dust and fog, lit by the sun and soft where it meets things. It listens to
  the same command topic, and a LiDAR gets false returns from it, as many as `particle_scatter_ratio` says.
- `/marker`, `/marker_array` and `/marker/list`: shapes, lines, points and text that a program draws into the
  scene. Robots' cameras see them only when the marker asks for it (`visibility: ALL`).
