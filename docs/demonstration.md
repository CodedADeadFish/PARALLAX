# PARALLAX classroom demonstration

The preferred demonstration is a live stationary or slow 2D scan followed by
an optional supervised stationary tilt sweep. A previously captured session is
the fallback when the network, LiDAR, IMU, or servo cannot be validated safely
on the day.

## Before class

- Charge the Pi and Mac and secure the LiDAR carriage.
- Keep the external 6 V servo supply disconnected until the motion review.
- Confirm the Pi, LiDAR CP210x adapter, and Teensy are visible through stable
  `/dev/serial/by-id` paths.
- Confirm the Mac can SSH to the Pi with the dedicated project key.
- Keep one known-good replay session outside Git for fallback playback.
- Do not copy Wi-Fi passwords, private scans, ROS bags, or camera captures into
  the repository.

## Live run

1. Connect the Mac and Pi through a private hotspot, travel router, direct
   Ethernet link, or a campus network that has been verified to allow SSH.
2. Run `scripts/location_preflight.sh` from the Mac.
3. Start the Pi control plane with `SERVO_COMMANDS=0` and `CAMERA_ENABLED=1`.
4. Start `scripts/serve_gui_tunneled.sh` on the Mac and open
   `http://127.0.0.1:8080`.
5. Confirm the GUI shows the connection and live LiDAR endpoints.
6. Start a stationary or carefully supervised 2D scan from Workspace. Show the
   map and raw live LiDAR views while the scan is running.
7. Stop the scan and open its saved map, LiDAR history, and raw recording from
   Previous recordings.
8. Only if the servo supply, mechanical clearance, firmware, and operator stop
   procedure have been reviewed, restart with `SERVO_COMMANDS=1`, connect the
   supply, and run a short stationary sweep from the Sweep tab.
9. Show the provisional 3D cloud and explain that commanded pulse is used as
   the current angle estimate; it is not encoder- or motion-compensated.
10. Stop the sweep, wait for the gradual recenter/release behavior, and open
    the saved PLY and MCAP artifacts.

## What to explain

- The RPLIDAR produces a 2D scan plane.
- Tilting that plane supplies a third spatial dimension, but calibration and
  synchronization determine whether the result is geometrically accurate.
- The Pi records source data; the Mac GUI is a remote viewer/controller rather
  than the authoritative storage host.
- IMU and camera modules are present as development paths, but unverified
  telemetry is reported as unavailable rather than treated as valid pose.

## Fallback replay

If a live scan is unsafe or unavailable:

1. Start the Mac-only viewer with `./scripts/serve_gui_offline.sh`.
2. Open `http://127.0.0.1:8088/?offline=1`.
3. Load a previously fetched PGM map, LiDAR JSON snapshot, or ASCII PLY cloud.
4. If a ROS-capable environment is available, replay the MCAP bag in Foxglove
   or ROS 2 for a synchronized sensor demonstration.

The offline viewer deliberately disables live hardware and remote controls. It
is a presentation fallback, not a replacement for the Pi acquisition path.
