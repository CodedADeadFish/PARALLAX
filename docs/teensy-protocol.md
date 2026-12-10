# Teensy serial status

The current firmware candidate supports two BMI160 breakouts: `carriage` on
`Wire` (SDA 18/SCL 19) and `base` on `Wire1` (SDA 17/SCL 16). Either sensor
may be absent. It reports raw timestamped accelerometer and gyro samples in
this stable format:

```text
IMU,<sensor>,<micros>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>
```

Values are raw signed counts; the configured conversion is ±2 g and ±250 dps.
Both sensor records use the same Teensy `micros()` clock value for each sample
cycle. Older `IMU,<micros>,...` lines remain accepted by the Pi bridge as
carriage samples. The bridge maps that shared clock into the ROS clock domain
and uses it for each `sensor_msgs/Imu` header timestamp; a Teensy reset causes a
new offset to be established.
The commanded servo pulse remains a separate `SERVO` record and is not a
measurement of actual shaft angle.

## Optional BNO085 records

The isolated `teensy/bno085_test/` profile emits this CSV shape when a BNO085
is present on SPI:

```text
BNO085,<sensor>,<micros>,<sequence>,<qx>,<qy>,<qz>,<qw>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<gravity_x>,<gravity_y>,<gravity_z>,<accuracy>,<calibration>
```

The standalone test also prints `BNO085_RPY,<sensor>,<micros>,<roll_deg>,<pitch_deg>,<yaw_deg>,<accuracy>` as a human-readable diagnostic. Quaternion values remain the authoritative representation for transformations.

Quaternion values are `x,y,z,w`; acceleration, gyro, and gravity are SI units.
The game rotation vector is used initially to reduce magnetic interference.
The Pi bridge accepts these records alongside BMI160 records and publishes
them as `sensor_msgs/Imu` while retaining sequence, freshness, accuracy, and
calibration information on `/teensy/imu_health`. A missing BNO085 is reported
as `BNO085_UNAVAILABLE` and does not disable the normal LiDAR or servo path.

The Pi's `config/teensy_bridge.py` publishes valid `IMU` lines as `/teensy/imu` and servo pulse lines as `/teensy/servo_pulse`. It rejects sweep, speed, and pulse commands unless `SERVO_COMMANDS=1` is explicitly configured after a hardware safety review.

If the Teensy is unplugged or power-cycled while the Docker control plane is
running, recreate the control-plane container before testing motion. Linux can
renumber the USB CDC device (for example, from `ttyACM0` to `ttyACM1`), while
an already-running container retains the old character-device mapping. The
PARALLAX console now surfaces bridge write failures, but it cannot rebind a
Docker device from inside the browser.

Sweep speeds are selected with `SWEEP SPEED PRECISION`, `SWEEP SPEED FINE`,
`SWEEP SPEED SLOW`, `SWEEP SPEED NORMAL`, or `SWEEP SPEED FAST`. Precision
uses 1 microsecond steps at 160 ms intervals, fine uses 2 microsecond steps at
120 ms intervals, slow uses 5 microsecond steps at 100 ms intervals, normal
uses 10 microsecond steps at 50 ms intervals, and fast uses 10 microsecond
steps at 25 ms intervals. These are commanded-motion presets, not measured
shaft speeds; the first two trade much longer sweeps for finer pulse sampling.

`SWEEP ANGLE 1` through `SWEEP ANGLE 90` limits the symmetric sweep around
the center pulse. The assumed 180° calibration maps 500/1500/2500
microseconds to approximately -90/0/+90 degrees. The default command remains
±30 degrees; values near ±90 degrees must be validated against the installed
servo's actual mechanical travel and the scanner's clearance before use.
`CENTER` now ramps toward 1500 microseconds in 5-microsecond steps and then
holds briefly until the controller sends `DISABLE`; it no longer snaps to the
center position.

`CENTER` moves the servo to the configured level pulse (currently 1500 us)
and holds it briefly before the scan controller sends `DISABLE` to release the
servo. The web console exposes this as **Recenter servo** only while idle and
after the operator has armed the servo safety checkbox; it is also gated by
`SERVO_COMMANDS=1`.

If the IMU is disconnected or powered after boot, the firmware retries the
0x68/0x69 BMI160 addresses every three seconds and emits
`IMU_RECOVERED` when one becomes available. This is a diagnostic aid; it does
not make an intermittent electrical connection suitable for motion-compensated
mapping.

The current BMI160 configuration is 100 Hz, ±2 g acceleration, and ±250 dps
gyro. It reports `CHIP_ID=0xD1` and uses little-endian sensor registers. The
bridge converts raw counts using 16384 LSB/g and 131.2 LSB/dps by default;
override those scales with `IMU_ACCEL_LSB_PER_G` and
`IMU_GYRO_LSB_PER_DPS` if a future firmware profile changes the ranges.

Send `IMU RATE 200` to request 200 Hz for both sensors, or `IMU RATE 100` to
return to the default. `IMU_DIAG` and `IMU_PROBE` include the sensor label and
bus-specific address. Hardware data-ready interrupts and BMI160 internal
timestamps are intentionally not enabled yet; they are a later synchronization
experiment after the polling path is stable.

Use `scripts/capture_teensy_serial.sh` for a read-only capture. Before motion-compensated mapping, the Teensy firmware needs a documented frame format containing at least a monotonic timestamp, raw gyro, raw accelerometer, and the commanded tilt pulse/angle. Do not infer shaft angle from `Servo.read()` as physical feedback.
