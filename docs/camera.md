# Cameras that can be set and damaged

A camera of a robot can be set like a real one, in the SDF, in the window ("Lens" at its picture, or "Settings" of the model), by the service
`camera` ([services.md](services.md)), from Python and by AI agents (`set_camera`).

```xml
<camera>
  <horizontal_fov>1.31</horizontal_fov> <image><width>1280</width><height>720</height></image>
  <distortion><k1>-0.2</k1><k2>0.05</k2></distortion>
  <robosim:optics f_number="2" focus="8" exposure="manual" shutter="0.002" iso="200" vignetting="0.3" rolling="0.015" dirt="0.3"/>
</camera>
```

| Key | |
|---|---|
| `fov`, `zoom`, `focal` | degrees from left to right; times the focal length of the model; mm with the width `sensor` |
| `k1 k2 k3 p1 p2` | distortion as in OpenCV and ROS; `camera_info` follows |
| `sensor` | width of the sensor, mm; 6.17 unless given |
| `f_number`, `focus` | with an aperture, what lies nearer or farther than `focus` metres is blurred; 0 is all sharp, 0 far away |
| `exposure` | `auto`, or `manual`: then `shutter` (s), `iso` and `f_number` decide how bright the picture is |
| `shutter` | also how much what moves is blurred; without it nothing is |
| `ev` | brighter by so many stops |
| `iso` | more noise |
| `rolling` | seconds from the first row to the last; a turning camera then sees slanting walls |
| `vignetting`, `aberration`, `blur` | dim corners, 0 to 1; coloured fringes, pixels; a soft lens, pixels |
| `bloom`, `flare` | times the usual light around lamps; the reflections of the sun in the lens |
| `dirt`, `scratches`, `crack`, `mist`, `ice`, `dead` | faults, 0 to 1; `ice` is how much of the glass is iced, 1 covers it all; `dead` is the share of pixels |
| `glass` | how many mm of the glass before the lens the picture shows, 0 to 500: drops and ice look larger on a small one, 0 stays dry; changing it wipes the glass |

`reset` brings back what the model says. While a picture is open in the window, blue lines in the world show what its camera sees. In the SDF `glass` is `<robosim:glass>`; what rain and frost do there: [sensors.md](sensors.md#rain-on-the-lens). Infrared cameras have others:
[infrared.md](infrared.md).

```bash
gz service -s /world/industrial_yard/camera/set --reqtype gz.msgs.StringMsg --reptype gz.msgs.StringMsg --timeout 3000 \
  --req 'data: "camera=day zoom=4 crack=0.6"'
```

Checked in `tests/optics_test.cpp` and `tests/lens_test.cpp`. The pictures of the sensor (noise, rows, fringes, faults) are made by the core; aperture,
exposure, blur of motion, bloom and flare by Unreal, which knows the light. With `auto` it measures the picture without its darkest
and brightest parts, set after real drone films: a bright sky nearly burns out and a forest below it stays dark, but not black. White follows the light, which is bluer below a closed sky.
