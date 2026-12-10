# Optional front-facing camera

The preferred current path is the host-side `scripts/camera_http_server.py`.
It uses the Pi's installed `rpicam-vid` MJPEG encoder, so the physical camera
can stream without adding Picamera2/OpenCV to the ROS container. The fixed,
non-rotating front-facing camera remains independent of the LiDAR critical
path.

`config/camera_node.py` remains an optional ROS/Picamera2 path for a future
container image that includes those libraries.

Set `CAMERA_ENABLED=1` after confirming the camera is physically connected.
The control-plane launcher then starts the host service on port 8082. It
provides `/status`, `/calibration`, `/stream`, and
`/capture?name=...&session=...` endpoints.
The web app can also start sparse session recording with
`/record/start?session=...&interval=5`, stop it with `/record/stop`, and inspect
the state through `/record/status`. Frames are timestamped JPEGs under the
camera capture root and are independent of the ROS bag, so a camera failure
cannot stop LiDAR or Teensy acquisition.
`/configure?width=1280&height=720&rate=10` applies bounded resolution and frame
rate changes by restarting only `rpicam-vid`; the GUI exposes these controls in
Settings → Camera stream.

The optional ROS node publishes:

- `/camera/image/compressed` (`sensor_msgs/CompressedImage`) with a
  `front_camera_link` frame and ROS timestamps;
- `/camera/status` with availability, frame age, rate, and error details;
- a `CAPTURE <name>` command on `/camera/command` for optional JPEG snapshots
  under `PARALLAX_CAMERA_CAPTURE_DIR`.

The default is disabled. If the camera service is unavailable, LiDAR, SLAM,
and servo processes are not stopped. The web application can use either the
MJPEG service or the ROS compressed-image topic and reports camera status
without presenting an unavailable stream as valid.

The host service keeps a small bounded in-memory frame buffer and reports a
monotonic frame sequence, capture timestamp, buffered-frame count, and current
age through `/status`. This is diagnostic/synchronization support; RGB mapping
must still use the calibration and timestamp association primitives described
in `camera-calibration.md`.

Before visual odometry or LiDAR-camera fusion, measure the fixed camera mount,
calibrate intrinsics, and record the static transform between
`base_link` and `front_camera_link`. The dependency-light projection core and
checkerboard workflow are documented in
[`camera-calibration.md`](camera-calibration.md). Camera feature tracking is
intentionally left as a separate experiment so it cannot destabilize the demonstration. The
optional **Record camera during this session** control in the Mac GUI uses the
recording endpoints and defaults to one JPEG every five seconds; disable it
when storage or network bandwidth is limited.
