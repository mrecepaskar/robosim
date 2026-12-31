# robosim for AI agents

`robosim mcp` is a server of the [Model Context Protocol](https://modelcontextprotocol.io). Through it an agent such as Claude Code opens the
simulator, flies the vehicle, builds the world, changes the weather, and sees pictures of all that. The user can watch in the same
window and use the mouse meanwhile. It runs on this computer only, talks over standard input and output, and opens no network port.

## Set up

| Client | How |
|---|---|
| Claude Code | `claude mcp add --scope user robosim -- ~/.local/bin/robosim mcp`, then start a new session |
| Others | a server of the kind "stdio" with the command `/home/YOU/.local/bin/robosim` and the argument `mcp` (whole path, no `~`) |

```json
{"mcpServers": {"robosim": {"command": "/home/YOU/.local/bin/robosim", "args": ["mcp"]}}}
```

Check it with `claude mcp list`. It needs Python 3.10 or newer and nothing else. In a source tree without an installed robosim, use
`python3 api/robosim_mcp.py`, which takes the package in `dist/robosim`.

## What to ask for

- "Open the city with a drone that has cameras, take off to 20 m and show me what it sees."
- "Put five red boxes in a row in front of the drone and fly a slalom around them."
- "Fly the same mission in clear weather, in fog and at night, and compare the pictures of the camera."
- "Fly a circuit with the aeroplane at the airfield and land."
- "Fly the scout at night, show me its thermal camera and record a film of it in H.265."
- "Let the pitot tube freeze during the climb and tell me what the aeroplane does."
- "Put a second drone beside the first, let both take off, and tell me how good their radio link is behind the houses."
- "Set MPC_XY_VEL_MAX to 3, fly the square again, and tell me how the path differs."

## Tools

| For | Tools |
|---|---|
| The program | `status`, `list_library`, `addons` (more worlds and models, fetched when wanted: [addons.md](addons.md)), `start`, `stop`, `simulator_log`, `read_guide` |
| Flying | `takeoff`, `fly_to`, `fly_mission`, `land`, `flight_mode` (hold, return, a pilot's modes), `px4_console` (parameters, modes, failures, everything PX4's console knows) |
| Several vehicles | `add_vehicle` (one more with its own PX4), `choose_vehicle` (which one the flying tools mean), `set_radio` (their links: [radio.md](radio.md)) |
| Tests | `test_scenario` (the same mission in many winds and weathers, judged: [scenarios.md](scenarios.md)) |
| Cameras | `set_camera` (lens, exposure, faults, infrared), `stream_camera` (RTSP, RTP, UDP, films) |
| What can go wrong | `set_sensor` (errors of IMU, GNSS, barometer, pitot tube, compass), `set_battery`, `set_motor` (a motor stops, a propeller breaks) |
| Seeing | `picture` (from anywhere), `camera` (what a robot sees), `list_topics`, `read_topic` |
| The world | `list_models`, `add_model`, `build_walls` (rooms with doors and windows), `move_model`, `remove_model`, `set_weather`, `set_clouds`, `sky_of_place` (the sky of a real place and day), `set_temperature`, `set_wind`, `set_sun`, `set_sound`, `set_route` (a vehicle drives by itself), `time_control`, `save_world`, `write_map` (for Nav2) |
| Other robots | `publish`: any message on any topic, such as a velocity for a rover; `push`: a force or torque on a body |

## Good to know

- Metres and degrees; x east, y north, z up. A vehicle `x500` is called `x500_0` in the world.
- `takeoff`, `fly_to`, `fly_mission` and `land` wait for 45 s at most; the flight goes on after that, and `status` tells how far it is.
- The user sees in a box in the window what you do, and can stop you there: the call under way ends with a message that says so, vehicles that you flew
  hold, and every further call is refused until the user presses Continue. Do not try to get round it.
- Nothing avoids obstacles by itself.
- There are two batteries: PX4's own simulated one, which its warnings follow, and robosim's (`set_battery`, shown by `status`), which knows the work of the
  motors and the cold. PX4 v1.18 does not read the second.
- `fly_mission` tells which step it is at, not the path that was flown; that is in PX4's log, `~/.local/state/robosim/px4/log`.
- An aeroplane lands on the runway where it took off, in the same direction.
- `robosim do TOOL name=value ...` calls one tool from a shell, without an agent: `robosim do takeoff height=20`.
- One simulator at a time. `start` finds one that the user has opened; `stop` closes such a one only when told to.
- Pictures, weather, sun and saving need the window or `view: offscreen`; everything else also works `headless`, without a graphics card.
- An agent that can run programs may of course do more: [Python](python.md), [ROS 2](first_steps.md), [training data](dataset.md).

`scripts/mcp_test.py` works the server as an agent would.
