# MacBook map console

Serve locally from the project checkout:

```bash
./scripts/serve_gui.sh
```

For the recommended tunnel mode, use one command instead:

```bash
./scripts/serve_gui_tunneled.sh
```

It starts the SSH tunnel on port 19090 (ROS WebSocket), 18081 (saved-recording API), 18082 (camera MJPEG/status), and 18765 (Foxglove WebSocket), and the local GUI together, preventing port mismatches.

## Mac-only offline backup

The interface can also run without the Pi, SSH, Wi-Fi, or any remote service:

```bash
./scripts/serve_gui_offline.sh
```

Open <http://127.0.0.1:8088/?offline=1>. This is a local backup of the PARALLAX website. Live scan, SLAM, servo, camera, and remote-recording controls are intentionally disabled. The Workspace **Offline file viewer** can open local `.pgm` SLAM maps, ASCII `.ply` clouds, and saved LiDAR `.json` snapshots from the Mac.

Before leaving a network where the Pi is reachable, copy sessions you want to keep locally:

```bash
./scripts/fetch_session.sh <session-name> replays/<session-name>
```

Then use files under `replays/<session-name>/maps/` in the offline file viewer. MCAP bags remain available for full ROS/Foxglove replay when a ROS-capable environment is available; the Mac-only backup does not attempt to play MCAP files in the browser.

After moving or power-cycling the platform, follow
[`docs/networking.md`](../docs/networking.md) and
[`docs/installation.md`](../docs/installation.md) to rediscover the Pi,
restart its control plane, and recreate the Mac tunnel.

Open <http://127.0.0.1:8080>. The workspace uses a compact tabbed control rail so the map stays visible while controls are grouped into Workspace, Sweep, Recordings, and Settings. The offline replay picker can display a saved `.pgm` map without connecting to the Pi. Live `/map` and `/scan` subscriptions require the separately reviewed ROS WebSocket bridge.

The Live LiDAR preview is kept in its own control-rail footer card while
Workspace, Sweep, or Recordings is open; Settings hides it to give connection
and frame preferences the full panel height. Longer guidance is available from
the small **i** information buttons beside panel and card headings; they open
on hover, keyboard focus, or click.

If the Teensy has been unplugged or power-cycled, restart the Pi control plane
before sweeping so Docker rebinds the current USB device. A stale mapping is
reported in the PARALLAX status pill as a Teensy write failure.

After connecting, **Previous recordings** presents each session as an expandable folder with capability badges for its SLAM map/state, LiDAR/SLAM history, saved LiDAR snapshot, and 3D cloud. Use the Maps, 3D clouds, SLAM / LiDAR history, or Raw bags tabs to narrow the list. **Open SLAM** loads a saved PGM occupancy map into the viewport; sweeps expose **View 3D** for the saved provisional PLY and **View LiDAR** for a saved provisional LiDAR snapshot. The raw MCAP history remains downloadable for full ROS/Foxglove replay. During an active sweep, the **3D cloud** tab polls the live voxel-downsampled snapshot from the Pi.

Each saved artifact now includes a short purpose description and an `i` tip in
the file browser: PGM files are occupancy maps, YAML files carry map metadata,
pose-graph files support continuation/replay, PLY files are 3D sweep clouds,
JSON files are cloud snapshots/metadata, and MCAP/recording files contain raw
sensor data. Opening a saved map or 3D cloud shows an accessible loading
overlay and a button-level spinner until the file is ready.

New scans receive a local date/time session name automatically; edit the field
to provide a custom name. The Workspace session card shows the Pi map and bag
paths that will receive the next run. Settings → Run storage shows the full
container/Pi root and lets you choose a mounted root for the next map or
sweep; `/workspace` is the default and `/workspace/recordings` is the
persistent portable profile. Each selected root contains `maps/`, `bags/`,
and `logs/` folders. Sweep tilt presets are available in 5° increments
through ±90° for the assumed 180° servo, and the custom field accepts whole-degree values. Precision and
Fine sweep modes use smaller commanded pulse steps for denser sampling.

Each Sweep speed option now includes its approximate commanded angular rate.
Use Settings → Sweep speed display to choose degrees per second (`deg/sec`) or
radians per second (`rad/s`). These values are derived from the configured
pulse step and interval; they are not closed-loop measurements of the servo
shaft.

The main viewport has independent **SLAM map**, **Live LiDAR**, and **3D cloud**
views. A stationary sweep intentionally does not start 2D SLAM, because a
tilting LiDAR is not a planar scan; during a sweep the SLAM view explains this
and the cloud view is the active result. A live sweep populates the cloud view from its provisional voxel snapshot;
saved sweeps expose the final PLY through **View 3D**. The Settings tab includes
Front and Up frame selectors for the cloud axes (with a reset-to-default action),
and the axis labels rotate with the displayed frame.

Production PARALLAX branding is served from `gui/assets/`. The header uses the
approved crimson-core mark, while Settings includes an optional animated brand
surface with the gold radar/beam treatment. Settings → Decorative motion can
disable those effects and panel transitions; the browser's
`prefers-reduced-motion` preference takes priority. The live canvases and sensor
controls are not animated by this setting. `manifest.webmanifest` plus the
favicon/app-icon links provide browser and installable-app branding.

In Foxglove, choose **Open connection → Foxglove WebSocket** and use `ws://127.0.0.1:18765` while the tunneled launcher is running.

When `CAMERA_ENABLED=1` is set on the Pi, the Workspace telemetry card shows
the fixed front-facing camera. Settings exposes the camera URL and provides
**Connect camera** and **Capture image** controls. The default tunneled URL is
`http://127.0.0.1:18082`.

Settings → Camera stream can also enable optional feature tracking when OpenCV
is available. Its confidence, frame age, sequence number, and calibration
readiness are advisory diagnostics; LiDAR remains the metric pose source.
After a measured calibration is installed, **Show LiDAR projection overlay**
draws the latest FOV-checked, distance-colored scan returns over the fixed
camera feed for alignment validation.

The Workspace session card also has an opt-in **Record camera during this
session** switch. When enabled, starting a mapping session or stationary sweep
starts sparse timestamped JPEG capture on the Pi using the selected interval;
stopping the run stops that capture. This is separate from the ROS bag and is
safe to leave disabled for a LiDAR-only run.

Settings → Camera stream allows the supported resolution and frame-rate to be
changed at runtime. Applying a setting restarts only `rpicam-vid`, then the
browser reconnects the MJPEG preview; the LiDAR, SLAM, servo, and Teensy paths
remain independent.

For connection diagnosis, open <http://127.0.0.1:8080/ws-test.html> and test the same WebSocket URL. It should show `OPEN` followed by a `/project/status` message.

Fetch one complete Pi session into the local checkout:

```bash
./scripts/fetch_session.sh monday-room
```

The result is placed under `replays/monday-room/` with its map, pose graph, and MCAP bag.
