# Phase 2 validation record

This document distinguishes checks performed from hardware-dependent work that
remains open.

The recorded software checks passed 24 dependency-light Python tests, Python
compilation, shell syntax checks, and Compose configuration validation. Those
checks do not replace a fresh physical scan or firmware validation.

## Verified

- Raspberry Pi camera is detected by libcamera as an OV5647 through `/dev/video0`.
- A real `rpicam-still` capture succeeded at 1280×720.
- The host-side `rpicam-vid` service produced a healthy 1280×720 MJPEG stream
  at 10 Hz; the Mac tunnel exposed it on `http://127.0.0.1:18082`.
- The camera service reports frame freshness, resolution, rate, and optional
  feature-tracking fields. Feature tracking remains disabled because OpenCV is
  not installed on the Pi.
- Optional session-linked sparse camera recording is implemented in the host
  service and Mac GUI. It is off by default and writes timestamped JPEGs under
  the configured camera capture root without coupling camera failures to ROS.
- Default Teensy firmware and the BNO085-enabled profile compile successfully
  with the Pi's PlatformIO toolchain. No firmware was uploaded in this pass.
- Twenty-four dependency-light unit tests validate camera recording bounds,
  calibration JSON/timestamp association, quaternion
  interpolation, relative orientation, rigid transforms, inverse round trips,
  and camera/base versus carriage/servo separation.
- The calibration/projection core passes offline identity, extrinsic, field-of-
  view, pixel-depth, RGB sampling, and XYZ-preservation tests. The camera
  service reports calibration readiness without requiring a second camera
  process.
- The Pi-side control plane can mount both the CP210x LiDAR adapter and the
  Teensy USB serial device when both are connected, and its ROS, Foxglove,
  artifact, and camera endpoints start in the project-owned container.

## Not yet verified

- Latest Teensy firmware readback: after a manual upload, the bridge opened
  `/dev/teensy` but no current `READY`, IMU, or status sample was observed.
  Confirm the sketch's USB serial output before enabling motion.
- BMI160 carriage/base electrical connection, calibration, report rate, or
  final physical orientations. The dual-bus source supports independent
  absence, but the second BMI160 is not yet confirmed mounted and connected.
- Optional BNO085 electrical connection, calibration, report rate, or physical
  orientation. It remains an experimental source-level profile, not current
  hardware evidence.
- Camera feature tracking, optical flow, visual odometry, or metric scale.
- Mobile LiDAR localization, stop-and-scan global registration, and continuous
  mobile 3D mapping.
- Camera intrinsics/extrinsics and RGB point coloring.
- Physical checkerboard capture, fixed-mount extrinsic measurement, live
  LiDAR-on-camera overlay, and per-frame RGB association.
- End-to-end automatic camera capture during a real mapping session still needs
  one physical run; the control path and recorder are implemented. Manual
  capture remains available through the camera HTTP endpoint and GUI.

## Current safe demonstration modes

1. Stationary 2D LiDAR/SLAM mapping with camera streaming enabled.
2. Stationary servo sweep and provisional 3D cloud with camera streaming
   enabled; keep the platform still.
3. Camera-only live preview and manual JPEG capture.
4. Offline quaternion/transform simulation using `scripts/replay_imu.py`.

Keep `SERVO_COMMANDS=0` during camera and IMU bring-up. Enable servo commands
only after the external supply, clearance, and operator review are complete.
