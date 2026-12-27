# robosim beside Gazebo

What Gazebo can do and where it is in robosim. Compared with **Harmonic 8.16**, whose libraries robosim still uses for physics, and with
**Jetty** (gz-sim 10, the latest stable Gazebo, September 2026), read in its source.

## How it was checked

`scripts/parity.py` opens each example world of Gazebo in robosim and in Gazebo as Ubuntu installs it, sends both the commands that stand in
the comments of the world, lets 3 s of time pass, and compares where every link is and what was said on every topic.

- 127 worlds have something in them. In 123 every link ends within 0.1 mm of where Gazebo puts it, most of them at the last digit.
- The four others hang on chance or order: `multicopter_velocity_control` (4 cm, noise in the controller's input) and `3k_shapes` (11 cm, three
  thousand bodies in one heap) differ as much when Gazebo is compared with itself (`--itself`); in `timeline_publisher` (15 mm) a message starts the
  motion a few steps earlier or later; in `segmentation_camera` (3 mm) two equal bodies lie in each other and the other one is on top.
- The topics are alike too, but for the noise of three sensors in `sensors`, and `logical_camera`, where one number more is robosim's own.
- Cameras are left out there, since Gazebo's renderer is not in robosim. They are checked against known scenes: [sensors.md](sensors.md).

Run it with `scripts/parity.py --jobs 5`; it takes about ten minutes and needs `gz-sim8` installed.

## Sensors

| Gazebo | robosim |
|---|---|
| camera, depth, RGB-D, wide angle, triggered | drawn by Unreal, with rain, fog and [the settings of real cameras](camera.md) |
| thermal camera | the same, and [four infrared bands](infrared.md) in which the sun, the sky, wind and rain count |
| segmentation (semantic, instance, panoptic), bounding boxes (2D, full 2D, 3D) | own, without a graphics card |
| LiDAR (`gpu_lidar`, `lidar`) | own, on the processor; with rain, snow, smoke, fog and labels |
| IMU, magnetometer, GNSS, barometer, pitot tube | own or changed, with [the errors of real ones](sensors.md#errors-of-real-sensors) |
| altimeter, force and torque, contact, logical camera, environmental sensor, touch, optical tactile | Gazebo's |
| DVL | own |
| logical audio (who hears whom) | Gazebo's; real [sound and microphones](sound.md) as well |
| not in Gazebo | radar, ultrasonic and imaging sonar, event camera, motion camera (dense optical flow), PX4's optical flow, microphone |

## Systems

All 71 of Harmonic's systems are in the package, except the two that need Gazebo's renderer (below). "Compared" names worlds of the comparison above.

| For | Systems | Compared in |
|---|---|---|
| Wheels and tracks | DiffDrive, AckermannSteering, MecanumDrive, TrackedVehicle, TrackController, WheelSlip | `diff_drive`, `ackermann_steering`, `mecanum_drive`, `tracked_vehicle_simple`, `conveyor`, `trisphere_cycle_wheel_slip` |
| Joints | JointController, JointPositionController, JointTrajectoryController, ApplyJointForce, JointStatePublisher, DetachableJoint | worlds of the same names |
| Air | MulticopterMotorModel, MulticopterVelocityControl, LiftDrag, AdvancedLiftDrag, LighterThanAirDynamics, WindEffects | `quadcopter`, `multicopter_velocity_control`, `lift_drag`, `advanced_lift_drag_system`, `lighter_than_air_blimp`, `wind` |
| Water | Buoyancy, BuoyancyEngine, Hydrodynamics, Thruster, AcousticComms, EnvironmentPreload | `buoyancy`, `buoyancy_engine`, `auv_controls`, `dvl_world`, `multi_lrauv_race`, `acoustic_comms` |
| Space | SpacecraftThrusterModel | `spacecraft`, `ground_spacecraft_testbed` |
| Radio and battery | RFComms, PerfectComms, CommsEndpoint, LinearBatteryPlugin | `rf_comms`, `perfect_comms`, `linear_battery_demo` |
| Moving things by order | VelocityControl, TrajectoryFollower, FollowActor, ApplyLinkWrench, Elevator, TriggeredPublisher, Breadcrumbs | worlds of the same names |
| Telling | PosePublisher, OdometryPublisher, PerformerDetector, TouchPlugin, KineticEnergyMonitor, TimelinePublisher, Log | worlds of the same names |
| Tools | UserCommands, SceneBroadcaster, Label, ColladaWorldExporter, PythonSystemLoader | worlds of the same names |

Some of them are robosim's own under the same name, because Gazebo's lacks something: propellers that feel thin and moving air, wings in the wind,
an IMU that feels the propellers. Also from Jetty, in the place of Harmonic's or new:

| System | What it brings |
|---|---|
| `drive-to-pose-controller` | a rover drives to a pose that is sent to it, and says when it is there |
| `lookup-wheel-slip`, `wheel-slip` | ground whose grip is painted in a picture |
| `hydrodynamics` | Harmonic has the sign of the Coriolis forces wrong: a slanting body turns into its way instead of out of it. `tests/jetty_test.cpp` shows both |
| `joint-controller` | `<disable_braking>`: a wheel that rolls on |

### What is different or not there

| Gazebo | In robosim |
|---|---|
| CameraVideoRecorder | left out; [recording and streaming](video.md) of every camera instead |
| LogVideoRecorder | comes along, not tried; a recording is opened like a world and filmed ([recordings](building.md#recordings)) |
| ModelPhotoShoot | does nothing, since Gazebo's renderer is not there; the tool `picture` or key `P` |
| ShaderParam | does nothing: shaders written for Gazebo's renderer do not run in Unreal |
| LensFlare | does nothing; `flare` among the [settings of a camera](camera.md) |
| EntitySemantics | comes along, not tried |
| FreeSpaceExplorer, KinematicForceTorque, WebsocketServer (Jetty) | not there. The first two build on parts of Jetty's libraries. Programs outside reach robosim through ROS 2, Gazebo Transport, Python and MCP |
| SDF 1.12 | read, without the start states of joints |
| Other engines for physics | DART, as Gazebo's default; Bullet, Bullet Featherstone and TPE come along: a ball that bounces, compared |
| Start with a paused or distributed simulation, levels | levels: compared in `levels`; a simulation spread over several computers is not possible |

## The window

| Gazebo's plugins | In robosim |
|---|---|
| 3D view, entity tree, transform control, view angle, select | click, list, `W` `E`, Ctrl for steps, `1` `2` `3`, `F`; a right click opens a menu |
| Copy and paste, align tool, grid | `Ctrl+C` `Ctrl+V` `Ctrl+D`; "Line up" when several are selected; `B` puts on the ground; View, Grid |
| Component inspector and its editor (add links, sensors, lights, joints, meshes) | "Settings" of a model: its parts as a tree, every value of each, parts to add, copy and take out, and the model kept in the library as your own; what runs changes at once |
| Resource spawner, shapes, lights | the library with pictures and groups; URDF and xacro as well |
| Joint position controller, teleop, mouse drag, apply force and torque | sliders, arrow keys, Shift and drag, "Push" with numbers |
| Topic viewer, topic echo, publisher, image display, plotting, transport plotting | "Topics": list, last message, pictures, curves, CSV; "Publish" with all fields of a type, once or ten times a second |
| Visualize LiDAR, contacts, frustum, collisions, joints, centre of mass, inertia; point cloud; markers | LiDAR and radar points, `/marker`, what a camera sees while its picture is open, and the menu "View" |
| World control, world statistics, playback, reset | time, step, reset, and how fast it goes: 0.1 to 5 times or as fast as possible |
| Video recorder, screenshot, tape measure, camera tracking | Rec on a view, `P`, `M`, `V` |
| NavSat map | "Map" (`N`): the world itself from above, north at the top, with vehicles, their ways and radio links; a right click sends a drone there. Latitude and longitude of the mouse, of the camera and of the selected model. No street maps from the internet |
| Environment loader and visualization, global illumination | wind arrows in the menu "View"; the environment's data come along, without a picture; light bounces by Unreal's Lumen |
| See-through and wireframe of a model | right click, "See through it"; **no wireframe**, "Collisions" draws the outlines of the shapes that touch |
| Banana for scale | no |

## What only robosim has

[Weather and temperature](weather.md), [wind with gusts](wind.md), [sound](sound.md), [streams](video.md), [cameras that can be set and
damaged](camera.md), [infrared](infrared.md), [sensor errors and batteries](sensors.md), [training data](dataset.md), PX4 inside, and
[tools for AI agents](ai_agents.md).

**Models with a fault in them.** Gazebo's physics library ends the program over a box without a size, a mesh without triangles, a mirrored
mesh, crossed limits of a joint (each tried with Ubuntu's Gazebo Harmonic). robosim looks at a model before it takes it and says which part is wrong; normals that a file lacks are worked out.
`scripts/fuzz/models.py` and `scripts/fuzz/settings.py` try thousands of broken models and settings. What is left: bodies that are valid one by
one but extreme together (very light ones under heavy ones, lying in each other) can still stop the physics library, and a world file is not looked at
before it opens.
