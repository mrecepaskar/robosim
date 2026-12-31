# Video: streams and recordings

Every camera of a world, the infrared, event and sonar pictures too, can be watched, sent and recorded, in the format that the receiver wants.

## Watch

While robosim runs, its server answers on this computer:

| Address | What comes |
|---|---|
| `rtsp://127.0.0.1:8554/MODEL/SENSOR` | H.264; with `/h265`, `/mjpeg` or `/raw` at the end that format |
| `http://127.0.0.1:8554/` | a list of all cameras |
| `http://127.0.0.1:8554/MODEL/SENSOR.mjpeg`, `.jpg` | Motion JPEG for a browser; one picture |

```bash
ffplay -fflags nobuffer rtsp://127.0.0.1:8554/robosim_scout_0/day
gst-launch-1.0 rtspsrc location=rtsp://127.0.0.1:8554/robosim_scout_0/thermal latency=50 ! decodebin ! autovideosink
```

Tried with ffmpeg, GStreamer (also with the pipeline of QGroundControl) and VLC. The VLC of Ubuntu comes without RTSP; give it the
`.mjpeg` address, or send MPEG-TS with `to=udp://127.0.0.1:5700` and open `udp://@127.0.0.1:5700`.

`ROBOSIM_VIDEO_PORT` chooses another port, 0 none. Only this computer can reach it unless `ROBOSIM_VIDEO_ADDRESS=0.0.0.0` is set; there is no
password. In the window, "Live" at a camera's picture gives its address and copies it.

## Send and record

"Rec" at a camera's picture records to `~/robosim/videos`, with sound. For everything else there is the service `video` ([services.md](services.md)), the tool
`stream_camera` of AI agents, and SDF:

```xml
<camera> ... <robosim:stream to="rtp://127.0.0.1:5600" codec="h264" bitrate="4000"/> </camera>
```

| Key | |
|---|---|
| `camera` | `MODEL/SENSOR`, the name of the model or the sensor alone, or any part that fits only one |
| `to` | `rtp://HOST:PORT` (QGroundControl: "UDP h.264", port 5600), `udp://HOST:PORT` (MPEG-TS), or a file: `.mp4 .mkv .avi .ts .y4m .yuv .h264 .h265 .mjpeg`. `{time}` and `{camera}` are filled in |
| `codec` | `h264`, `h265`, `mjpeg`, `raw` (YUV without compression), `ffv1` (without any loss, files only) |
| `pixels` | of raw video: `yuv420p`, `nv12`, `yuyv422`, `uyvy422`, `rgb24`, `gray` |
| `size`, `rate`, `bitrate`, `keys` | `640x360`; pictures a second at most; kbit/s; seconds between pictures that stand alone |
| `sound` | of `.mp4 .mov .mkv .avi` files: `yes` hears what an ear at the camera would hear, `MODEL/SENSOR` takes that microphone ([sound.md](sound.md)). 94 dB fill the file, louder things are pressed together |
| `stop` | the target, the camera, or `all` |
| `listen`, `port` | begins (`listen=0.0.0.0`) or ends (`listen=no`) the server |

```bash
gz service -s /world/industrial_yard/video/set --reqtype gz.msgs.StringMsg --reptype gz.msgs.StringMsg --timeout 3000 \
  --req 'data: "camera=day to=rtp://127.0.0.1:5600 codec=h264"'
```

## Good to know

- A file plays in the time of the simulation, a stream in that of the clock on the wall. When the computer is too slow, a file makes the simulation
  wait and loses nothing; a stream leaves pictures out.
- The encoders run on the processor. One 1920x1080 picture at 30 Hz takes about one core in H.264 and two to three in H.265.
- The files end properly when the simulator is closed; an `.mp4` can be read even when it dies.
- H.264 and H.265 are covered by patents in some countries: [licensing.md](licensing.md). Motion JPEG and FFV1 are free.
- Streams have no sound. No WebRTC and no SRT.

`tests/video_test.cpp` reads every format back and compares the pictures.

## Films of a flight

For a film the camera moves by itself, along takes from a file. `scripts/film/film.py` writes that file and flies meanwhile:

```python
from film import Film                       # in scripts/film; needs ffmpeg and the package in dist/robosim, or ROBOSIM_PACKAGE
with Film("city", "robosim_scout", "out/city.mp4") as f:
    f.sim.takeoff(height=6)                 # f.sim has all tools of ai_agents.md
    f.take([(0, (1.3, 1.5, 0.3), (0, 0, 0), 50), (6, (-1.9, 1.0, 0.5), (0, 0, 0), 60)], on="robosim_scout_0")
    f.rest()
```

What it gives to the simulator, after `--`:

| Argument | |
|---|---|
| `-RobosimVideo=FILE.mp4` | the film, 60 pictures a second of simulation (needs ffmpeg), and beside it `FILE.wav` with what is heard at the camera |
| `-RobosimVideoLines=1080` | its height |
| `-RobosimPath=FILE` | the takes; read again while it runs, so they can be written during the flight |
| `-RobosimFilm` | a picture is the mean of four moments of its sixtieth of a second (motion blur); `-RobosimFilm=8` of eight, for fast pans |
| `-RobosimSlow=4` | slow motion: four times as many pictures of each second of the simulation, 1 to 16 |
| `-RobosimStops=-1` | every picture darker (or, above 0, brighter) by so many stops, such as for a white aircraft in the sun above a dark forest |
| `-RobosimTakes` | only the takes: the time between them is hurried through, and the program ends after the last one. For films of recordings; the log tells which second of the video is which of the simulation. `-RobosimTakes=1` hurries no faster than real time, for a film of a flight that PX4 flies meanwhile, and sees takes that are written during it |

A line of the path file is `TIME EX EY EZ TX TY TZ FOV [MODEL|@MODEL|- [F [SEASON]]]`: second of the simulation, eye, target (metres), degrees from left to right.
With `MODEL`, eye and target count from that model; with `@MODEL` the eye stands in the world and looks at it. `-` is no model. With an f-number `F` only the
target is sharp, as with a lens in front of a sensor 36 mm wide; 0 is all of it. `SEASON` is a month with its share, 10.5 the middle of October: a take can go through a year of the [trees](trees.md). Between the lines the
camera glides; an empty line is a cut. Before the first take and between two takes nothing is filmed.

The simulation waits for every picture of a video: each shows its own exact moment, none is left out and none comes twice, however slow the computer is. A
film with much in it, with `-RobosimFilm`, which `film.py` sets, takes three to four times as long as the flight. So count in the seconds of the simulation: `f.wait(3)` instead of `time.sleep(3)`. PX4 flies along with the
simulation's clock. `f.takes` tells where each take lies in the file.

## Films of the window

To show how something is done, the window is filmed with its panels, played by a script: `film FILE.mp4` among the commands of [RobosimScript.h](../unreal/Source/Robosim/RobosimScript.h),
which `scripts/editor_test.sh` plays without a screen. `glide 0.4` makes the mouse go as a hand does, `fly` moves the camera, `film rest` and `film on` leave out what is dull.
The mouse itself is not in the pictures: `FILE.mp4.mouse` has for each of them the time, where the mouse is (0 to 1), its buttons and the line of the script, to draw it larger or to zoom in there.

## Smooth motion

The physics goes in steps, 250 a second in most worlds, and a picture falls anywhere between them. To draw the last step makes everything jump, since now
four and now five steps lie between two pictures. So the core keeps the last steps, `rs_poses_at` finds the poses of any moment between two of them,
and `rs_next_moment` is a clock for windows that goes evenly, about 10 ms behind the physics. The window, the cameras on robots, videos and
the playing of recordings all use them. `tests/moments_test.cpp` measures it; `scripts/film/evenness.py FILM` measures a finished film by following points in the picture.
