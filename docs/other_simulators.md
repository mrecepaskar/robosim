# robosim beside other simulators

What other simulators for robots and for images offer, what of it is in robosim now, and what is left out on purpose. Read in their
documentation and source in December 2026; [gazebo_parity.md](gazebo_parity.md) does the same for Gazebo. "Here" was tried in robosim.

## Who is good at what

| Simulator | Known for |
|---|---|
| CARLA | cars in cities: many cameras and labels, traffic, weather |
| AirSim, its followers Cosys-AirSim and Project AirSim | drones in Unreal: weather, recording, sensors with noise |
| Isaac Sim | robots in factories on NVIDIA cards: ray-traced LiDAR and radar, synthetic data |
| Webots | teaching: many small devices, sound, batteries, simple to install |
| MuJoCo | learning by trial with precise contacts |
| HoloOcean, Stonefish | under water: sonars, currents |
| ESIM | event cameras |
| Flightmare, Pegasus | drones for learning; PX4 in Isaac Sim |

## What they have

| Feature | Where | In robosim |
|---|---|---|
| Weather, sun, wet ground, snow | CARLA, AirSim | here, with states of the sky by name, and it reaches the sensors: [weather.md](weather.md) |
| Temperature that falls with height and changes in time | Project AirSim in part | here: air density, barometer, battery, heat pictures, snow in the place of rain |
| Wind | AirSim (constant) | here, with turbulence, gusts and measured winds: [wind.md](wind.md) |
| Camera: exposure, focus, lens distortion, flare, motion blur, noise | CARLA, Webots | here, and dirt, scratches, cracks, dead pixels: [camera.md](camera.md) |
| Infrared | AirSim (one grey value for each label) | here, computed from sun, sky, wind and material in four bands: [infrared.md](infrared.md) |
| Streams for ground stations: H.264 over RTP, WebRTC, RTSP | Project AirSim, Isaac Sim | here: RTSP, RTP, MPEG-TS, HTTP; H.264, H.265, Motion JPEG, raw. No WebRTC: [video.md](video.md) |
| Event camera | CARLA, ESIM, Cosys-AirSim | here: [sensors.md](sensors.md#event-camera) |
| Dense optical flow | CARLA, AirSim, Isaac Sim | here, with depth: [sensors.md](sensors.md#motion-camera) |
| Semantic and instance segmentation, boxes in 2D and 3D | CARLA, Isaac Sim | here |
| LiDAR whose points know what they lie on | CARLA | here: fields `label` and `instance` in a world with labels |
| Radar with speeds | CARLA, Isaac Sim | here: [sensors.md](sensors.md#radar) |
| Ultrasonic rangefinder | Webots, Isaac Sim | here: [sensors.md](sensors.md#sonar) |
| Imaging sonar | HoloOcean, Stonefish | here, a simple one: no echoes over two surfaces |
| Side-scan and bottom-profiling sonar | HoloOcean | not there |
| Battery that empties and sags | Webots, Project AirSim | here, with temperature: [sensors.md](sensors.md#battery) |
| Sensor bias, drift, satellites that buildings hide | AirSim, Project AirSim in part | here: [sensors.md](sensors.md#errors-of-real-sensors) |
| Motors and propellers that fail in flight | X-Plane, RealFlight | here: [aircraft.md](aircraft.md#motors-that-fail) |
| Map of free and occupied ground for Nav2 | Isaac Sim | here: [services.md](services.md#a-map-for-nav2) |
| Sound: motors, speakers, microphones | Webots | here, in films too: [sound.md](sound.md) |
| Recording of pictures and poses for training | AirSim, Isaac Sim | here: [dataset.md](dataset.md) |
| Many worlds at once for learning | MuJoCo, Isaac Lab | here on the processor, one process each: [python.md](python.md). Nothing runs on the graphics card |
| The standard ROS 2 services for simulators | Isaac Sim | here |
| Robots in URDF | Isaac Sim, Webots, MuJoCo | here, with xacro |
| Control by an AI agent | none of them by itself | here: [ai_agents.md](ai_agents.md) |

## Left out, and why

| Feature | Reason |
|---|---|
| Traffic: cars and people that find their own way in a city (vehicles that drive a given way are there: [routes.md](routes.md)) | large, and CARLA does it well; robosim is for drones and robots first |
| Tactile skins, cloth, liquids, soft bodies | a matter of the physics engine; first our own ([roadmap.md](roadmap.md)) |
| WebRTC | needs a server for meeting; browsers show the pictures over HTTP |
| Stars and the moon at their true place | nobody has asked to navigate by them |
| OpenDRIVE and OpenSCENARIO | for road traffic |
| Ray-traced LiDAR with several echoes from one beam | useful in woods; later |
| Side-scan sonar, acoustic modems with channel models | Gazebo's acoustic communication is there; the rest when somebody works under water with it |
