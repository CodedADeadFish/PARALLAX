# PARALLAX digital-twin feasibility

This note is intentionally separate from the V4 branding update. It describes a
future small, live digital twin of the LiDAR platform; it does not add a twin to
the current webapp.

## Feasible with the current interfaces

The Pi already exposes enough state for a useful status-oriented twin:

- `/project/status` reports mapping or sweep state, session, sweep speed,
  configured sweep angle, and live cloud point count.
- `/teensy/servo_pulse` reports the commanded PWM pulse. The current software
  maps that command to a provisional tilt angle using the assumed 180° servo
  calibration (500–2500 µs, level at 1500 µs).
- `/teensy/imu` is available when the IMU emits valid frames.
- `/scan` provides the LiDAR frame and live range activity.
- `/tf` and `/tf_static` can provide the platform-to-laser transform once the
  mechanical frame is calibrated.

That is sufficient for a compact visualization showing a platform silhouette,
the commanded tilt, a scanner direction indicator, connection state, scan
activity, and whether a 2D scan or stationary sweep is active.

With the dual-BMI160 layout, `carriage_imu_link` represents the sensor inside
the tilting LiDAR carriage and `base_imu_link` represents the stationary-base
sensor. A future twin can show both independent orientations plus a relative
carriage rotation estimate, but only after each mounting transform and axis
mapping have been calibrated.

## Important limitations

`/teensy/servo_pulse` is commanded position, not measured shaft position. The
servo currently has no encoder feedback, so the twin must label the angle as
“commanded/provisional.” The current 3D sweep is likewise a provisional cloud
until the IMU and calibrated transforms are timestamped with each scan.

The BMI160 can provide useful accelerometer and gyro data, but it still needs
a stable driver, frame convention, calibration, and timestamp alignment. Until
then, the twin should not claim motion-compensated pose.

## Recommended implementation path

1. Define a small `platform_state` JSON message containing timestamp, state,
   commanded pulse/angle, both IMU orientations (when valid), relative
   carriage rotation confidence, LiDAR frame, and scan freshness.
2. Publish that state from the existing bridge/controller without changing the
   existing control commands.
3. Add a lightweight SVG/CSS twin to the Mac GUI. Keep it on a status/about
   surface or as a collapsible mini-panel so it never competes with the live
   LiDAR, SLAM, or point-cloud canvases.
4. Replace commanded tilt with measured/calibrated tilt only after encoder or
   validated IMU/servo calibration work is complete.
5. Add replay support so a saved session can drive the same twin from recorded
   `/teensy/servo_pulse`, `/teensy/imu`, `/scan`, and TF messages.

The design is technically feasible without a new dependency. The main risks
are calibration and timestamp quality, not rendering performance.
