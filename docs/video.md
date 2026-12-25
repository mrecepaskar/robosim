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
