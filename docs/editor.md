# The window

`robosim` alone, or its icon among the programs of the desktop, opens the **start screen**: choose a world, a vehicle that PX4 flies, the sky,
the radio and, if you want, another [physics engine](physics.md), and press Start. `robosim WORLD` opens that world at once (in a source tree: `scripts/run_unreal.sh WORLD.sdf`).

![The start screen](images/home.jpg)
![Parts of a model, with a sensor that was added](images/parts.jpg)
![The map: the village from above](images/map.jpg)

| | |
|---|---|
| Add | Drag a model from the library to where it should stand, or double-click it. The library has groups with pictures and a search, and lists every model on `GZ_SIM_RESOURCE_PATH`; your own are under "My models" |
| Fly | A vehicle that PX4 knows has a card "Autopilot PX4": Start PX4, then Take off, Land, Fly to a clicked place, Hold, Return. Up to ten fly together. Only when the window was opened by the program `robosim` |
| Missions | `L`, or "Mission ..." on the card of a vehicle that flies, then clicks on the map or in the picture: one point each, as high above the ground as the box at the top says. A drag moves a point, the wheel over it changes its height, a click on the line puts one in between, a right click takes it away. "Fly" gives the mission to PX4; "Fly all" starts every vehicle that has one. The disk keeps them all in `~/robosim/missions/WORLD.toml`, a scenario that `robosim test` flies and judges without a window ([scenarios](scenarios.md)) |
| Rooms | The pencil at the top, then clicks on the corners: near a right angle a wall takes it, and lengths are full decimetres. The first corner again closes the room; Enter or a right click ends an open wall. Then "Door" and "Window": a click on a wall cuts one, a click on it again closes it. The height of the walls and the width of the openings stand in the same box |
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
| Parts and settings | "Settings" on a selected model shows it taken apart: links, shapes, joints, sensors, lamps, plugins. A click on a part shows all it can be told, with what SDF says about each; grey ones are not set. "Add part" brings shapes, links with a joint, 15 kinds of sensors, lamps, plugins and a radio into the chosen link; parts can be copied and taken out. "Apply" makes the model anew where it is; undo brings the old one back. The disk beside the name keeps it in `~/robosim/models`, and it is in the library from then on |
| While it runs | The green rows of the same window change at once, without a new model: lens and faults of cameras, errors of sensors, battery, motors, [radio](radio.md), sound |
| View | A menu of what is drawn over the picture: frames, collision shapes, trails (in a recording those of all that moves), contacts, names, grid, wind arrows, and radio links with distance, strength and loss |
| Map (`N`) | The world from above, north at the top, with the vehicles, their ways, and where the camera looks. With several vehicles and none selected it opens so that all are on it. Click selects, a double click goes there, the wheel zooms, dragging shifts; a right click sends the selected drone there. The way each vehicle flew is drawn from its start on |
| Agents | While an AI agent works here through `robosim mcp`, a box at the top shows what it does. "Stop" ends that at once, the vehicles it flew hold, and it can do nothing more until you press "Continue" ([AI agents](ai_agents.md)) |
| See through it | In the menu of the right mouse button: the model like thin glass. The robots' cameras see it so, too |
| Wireframe | In the same menu: only the edges of its triangles. "Solid again" brings it back |
| Menu | A right click without moving opens the menu of a model, or of a place: a shape here, paste here, fly here, measure from here |
| Line up | With several models selected: their lower ends, middles or upper ends on one line. `B` puts them on the ground |
| Push | Newtons and newton metres on the selected model, for so many seconds |
| Send | "Publish" writes a message on any topic: a type, its fields to fill in, once or ten times a second |
| Contacts | `C` shows where bodies touch and the forces there |
| Frames | `G` shows the links, joint axes, sensors and masses of the selected model. A mass is drawn as the box that has its inertia: one that does not look like the part has wrong numbers |
| Collect | Keeps a picture of every camera each half second, with masks, depth and boxes for YOLO and COCO: [training data](dataset.md) |
| Look along | `V` or "Follow": the camera goes along with the selected model. `1`, `2`, `3` look from the front, the side and above |
| Measure | `M`, then two clicks: the distance, and how much of it is east, north and up |
| Pictures | `P` keeps the picture without the panels in `~/robosim/pictures`; "Rec" at a robot's camera films it into `~/robosim/videos`, "Live" gives the address of its stream ([video](video.md)) |
| Cameras | "Lens" at a camera's picture: field of view, distortion, focus, exposure, dirt and cracks, while it runs ([cameras](camera.md)) |
| Sound | "Sound" turns it on and off; each object's own is in its settings ([sound](sound.md)) |
| Copy, delete | `Ctrl+C`, `Ctrl+V`, `Ctrl+D`, `Delete` |
| Undo, redo | `Ctrl+Z`, `Ctrl+Shift+Z` |
| Keys | `H` lists them |
| Time | Space runs and stops it; the button beside "Step" makes it faster or slower. It also stops while a model is in the hand |
| Files | `Ctrl+O`, `Ctrl+S`. Worlds are plain SDF; by default they are saved in `~/robosim/worlds` |
| Camera | Hold the right button to look and fly with `WASD`, `Q`, `E`; middle button to pan; wheel to come closer |

It is off while the camera follows a model or records. `scripts/editor_test.sh` works it with
simulated mouse and keys and checks the result (`tests/window.txt`, `tests/fly.txt`, `tests/fly_mission.txt`, `tests/draw.txt`, `tests/topics.txt`, `tests/change.txt`, `tests/hands.txt`, `tests/insight.txt`, `tests/look.txt`, `tests/devices.txt`, `tests/dataset.txt` and `tests/settings.txt` are more scripts for it; `scripts/packs_window_test.sh` fetches an add-on with the mouse); it needs a graphics card but no screen.

## People, smoke and marks

What Gazebo's worlds use works here, too:

- `<actor>`: skinned people that walk their paths, also when a system such as `FollowActor` moves them.
  LiDARs and the robot's cameras see each step.
- `<particle_emitter>`: smoke, dust and fog, lit by the sun and soft where it meets things. It listens to
  the same command topic, and a LiDAR gets false returns from it, as many as `particle_scatter_ratio` says.
  With `<robosim:raised_at>1.5</robosim:raised_at>` in it it is dust of wheels: nothing while the link stands, all of the `<rate>` from 1.5 m/s on, and the wind takes it along, where it spreads to a cloud many metres wide and fades.
  With `<robosim:jet>25</robosim:jet>` in it it is a sprinkler: drops leave along its x axis, fall, are bent by the wind, and the nozzle turns once in 25 s (0: it does not turn).
- `/marker`, `/marker_array` and `/marker/list`: shapes, lines, points and text that a program draws into the
  scene. Robots' cameras see them only when the marker asks for it (`visibility: ALL`).
