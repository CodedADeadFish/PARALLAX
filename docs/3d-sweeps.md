# Swept 3D capture path

The current LiDAR is a 2D scanner. Tilting it with the servo can produce a
3D point set, but the capture must preserve the LiDAR scan timestamp, servo
angle, IMU measurements, and frame transforms together. A map made from
commanded servo pulse alone is only a provisional bench result; it is not
motion-compensated 3D SLAM.

## What is implemented now

The Pi control plane starts a read-mostly `teensy_bridge` node. It publishes:

- `/teensy/imu` (`sensor_msgs/Imu`) when valid IMU frames arrive;
- `/teensy/servo_pulse` (`std_msgs/Float32`) for commanded servo pulse;
- `/teensy/status` (`std_msgs/String`) for serial diagnostics.

Mapping recordings include `/scan`, these Teensy topics, `/tf`, and
`/tf_static`. Stationary sweep recordings include `/scan` and the Teensy
topics needed for pulse-to-angle reconstruction, so the offline processor has
synchronized source data. Servo commands remain blocked unless the bridge is explicitly started
with `SERVO_COMMANDS=1`; external servo power must remain disconnected until
the exact servo, travel limits, and mechanical clearance are reviewed.

The serial source labels `carriage` and `base` BMI160 records. The ROS bridge
publishes both on `/teensy/imu` with `frame_id` values `carriage_imu_link` and
`base_imu_link`, while retaining the legacy unlabeled format as carriage data.

## Stationary sweep capture

The control plane now accepts `START_SWEEP <name>`. It records `/scan`,
`/teensy/servo_pulse`, `/teensy/imu`, `/teensy/status`, and `/swept_cloud`
without starting 2D SLAM. While the sweep is active it maintains a
voxel-downsampled provisional cloud, publishes it on `/swept_cloud`, and
serves a live JSON snapshot for the web console. On stop it sends `SWEEP OFF`
and builds `<name>-swept.ply` from the recorded source data.
The command is rejected unless the container was deliberately started with
`SERVO_COMMANDS=1`; the web console also requires an explicit review checkbox.
The console offers Precision, Fine, Slow, Normal, and Fast presets. Precision
and Fine use smaller commanded pulse steps for denser samples, while Fast
completes the sweep sooner. The UI shows the approximate commanded angular
rate for each preset (3.54, 9.44, 28.33, 113.33, and 226.67 deg/sec
respectively, or the equivalent rad/s value). The Settings tab lets the user
choose which unit is displayed. These are open-loop estimates derived from
the pulse timing, not measured shaft speeds. The selected preset can also be
changed while a sweep is active. The **Tilt range** control accepts any whole number from 1°
through 90° for the assumed 180° servo and provides presets in 5° increments; the controller and firmware
reject values outside the configured ±90° software envelope. The default
remains ±30° so the wider range is a deliberate operator choice. Confirm the
servo's real mechanical limits and scanner clearance before selecting a wider
range. Decimal entries are rounded to the nearest whole degree before the
command reaches the Teensy.
The return to level is ramped in small pulse steps rather than snapping back.

After a supervised hardware review, start the control plane with:

```bash
SERVO_COMMANDS=1 ./scripts/run_control_plane.sh
```

The assumed reconstruction calibration maps 500/1500/2500 microseconds to
-90/0/+90 degrees around the selected tilt axis. Pass measured calibration
values to `config/swept_cloud.py` before relying on dimensions:

```bash
python3 /workspace/config/swept_cloud.py /workspace/bags/my-sweep \
  --output /workspace/maps/my-sweep-swept.ply \
  --min-angle-deg -20 --max-angle-deg 20
```

The resulting PLY is a provisional stationary cloud. It is suitable for
checking coverage and timing, but not for moving-platform mapping until IMU or
odometry compensation is available.

The web console's **3D cloud** view can orbit and zoom the live cloud during a
sweep. Saved sessions with a PLY result also expose **View 3D** for replay.

## Staged path to 3D

1. Validate the BMI160 telemetry with the standalone test, then calibrate
   accelerometer and gyro bias while stationary.
2. Verify servo pulse-to-angle calibration at the mechanical endpoints with
   power connected only for a supervised bench test.
3. Add a calibrated `laser` to `platform` transform and publish servo angle as
   a timestamped joint state.
4. Capture stationary sweeps and reconstruct a provisional point cloud from
   `/scan` plus servo angle.
5. Add IMU/odometry compensation while the platform or robot moves.
6. Validate the resulting point cloud against measured room dimensions before
   calling it 3D mapping.
