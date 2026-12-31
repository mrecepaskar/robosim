# First steps

Ten minutes with the package: look around, fly, read a sensor in ROS 2, build a world, drive it from Python. It needs
Ubuntu 24.04 and a graphics card with Vulkan; no Unreal, Gazebo or PX4 has to be installed. `robosim` below is the program
in the package's folder.

## 1. Look around

`robosim` alone opens the start screen: a world, a vehicle, Start. In the window, `H` lists the keys. Or straight from the terminal:

```bash
robosim --list          # worlds and vehicles; `robosim packs` has more worlds, see addons.md
robosim city
```

The window draws at most 60 pictures a second, so that the graphics card stays cool and quiet: `--fps 144` is for a faster
monitor, `--fps 0` for as many as it can, and "View" in the window switches the limit. Cameras of robots keep their own
rates, and films and datasets are not limited.

Hold the right mouse button to look and fly with `WASD`. With nothing selected, the panel on the right has the sun and the
weather. Drag a model from the library into the street, press Space and it falls.

## 2. Fly

With the mouse: `robosim`, click a world and a vehicle, Start. When the card on the right says `ready`, click Take off. Then a right
click on the ground and Fly here, later Land. For a longer way press `L`, click its points on the map, and press Fly.

![A drone over the village, flown from the window, with the map](images/fly_window.jpg)

Or from the terminal:

```bash
robosim industrial_yard --px4 x500_depth --no-gcs
```

The terminal is now PX4's console. When it says `Ready for takeoff!`, type `commander takeoff`, later `commander land`. Any
ground station on this PC connects by itself; with one, leave `--no-gcs` out. `T` in the window lists the topics; a click on
an image shows what the drone sees.

## 3. Read its camera in ROS 2

In another terminal, with ROS 2 Jazzy and `ros-jazzy-ros-gz-bridge`:

```bash
source /opt/ros/jazzy/setup.bash
export GZ_IP=127.0.0.1
ros2 run ros_gz_bridge parameter_bridge /depth_camera@sensor_msgs/msg/Image[gz.msgs.Image &
ros2 topic hz /depth_camera
```

Everything that works with Gazebo's topics works here in the same way.

## 4. A world of your own

Drag models from the library on the left; a right click opens a menu, and "Settings" takes a model apart to change it or to add sensors ([the window](editor.md)). `Ctrl+S` saves what you have built to `~/robosim/worlds`, and
`robosim ~/robosim/worlds/NAME.sdf` opens it again. Worlds and robots are plain SDF, so those you have for Gazebo open too,
and URDF robots with `Ctrl+O`.

## 5. From Python

Without a window, as fast as the processor goes:

```python
import sys; sys.path.insert(0, "/path/to/robosim/api")
import robosim

with robosim.World("/path/to/robosim/api/examples/cart_pole.sdf") as world:
    cart = world.model("cart")
    cart.joints["hinge"].place(0.2)
    world.step(250)
    print(world.time, cart.joints["hinge"].position)
```

`python3 api/examples/cart_pole.py` learns to balance that pole in half a minute.

## When something goes wrong

The messages of the simulator and of PX4 are in `~/.local/state/robosim`: `simulator.log`, and `crash.log`, which says where the
program was when it crashed. Please send both with a report.

## Where to go on

[Sensors](sensors.md) · [training data](dataset.md) · [Python](python.md) · [aeroplanes](aircraft.md) ·
[the editor](editor.md) · [recordings and building](building.md)
