# BNO085 integration checklist

This is a hardware-ready preparation path; the BNO085 is not required for
the current LiDAR/servo application to compile or run.

## Firmware profile

`teensy/bno085_test/` uses Adafruit's `Adafruit_BNO08x` library and the SPI
transport. The driver enables the game rotation vector, linear acceleration,
calibrated gyro, and gravity reports at a 100 Hz starting cadence. The game
rotation vector intentionally avoids magnetic-heading dependence near the
servo. Adafruit's official example and header document `begin_SPI`,
`enableReport`, and `getSensorEvent` for this sequence:

- [Adafruit BNO08x SPI example](https://github.com/adafruit/Adafruit_BNO08x/blob/master/examples/more_reports/more_reports.ino)
- [Adafruit BNO08x API header](https://github.com/adafruit/Adafruit_BNO08x/blob/master/src/Adafruit_BNO08x.h)

The default test pin placeholders are CS 10, INT 2, and RESET 6. Verify the
actual breakout labels before wiring. Teensy hardware SPI uses the board's
MOSI/MISO/SCK pins; keep the existing servo PWM on pin 9. Do not connect the
servo's external supply during first IMU bring-up.

## Bring-up sequence when the sensor arrives

1. Confirm the breakout accepts 3.3 V logic and connect GND, 3.3 V, SCK, MOSI,
   MISO, CS, INT, and (if used) RESET. Keep the carriage still.
2. In `teensy/bno085_test/src/main.cpp`, edit only the CS/INT/RESET constants
   after checking the board documentation.
3. From the Pi or a PlatformIO workstation, build the profile:

   ```bash
   cd teensy/bno085_test
   pio run
   ```

4. Flash only after reviewing the generated firmware and keeping the servo
   supply disconnected. Capture at 115200 baud and look for
   `BNO085_START,...,present=1`, followed by timestamped `BNO085` lines.
5. If the sensor is absent, the test remains alive and reports
   `BNO085_UNAVAILABLE`; this is expected and does not alter the main
   BMI160/servo firmware.
6. Start the Pi bridge. It publishes BNO085 orientation and motion data on
   `/teensy/imu`, plus freshness/calibration JSON on `/teensy/imu_health`.
7. Hold the carriage still for 5–10 seconds, record a stationary log, and
   verify quaternion norm, gravity magnitude, calibration, and timestamp rate.
8. Mark the carriage's physical axes in `config/imu_mounts.yaml`; do not rely
   on a guessed orientation. Zero/tare only after the final mount is rigid.
9. Compare commanded servo pulse/angle to the BNO085 relative orientation.
   Treat this as characterization, not absolute encoder feedback.

## Limitations

- A single carriage IMU cannot observe the base pose or absolute servo shaft
  angle. A future base IMU or encoder remains useful.
- The BNO085's game rotation vector has no magnetic heading correction; yaw
  can drift. LiDAR scan matching remains the metric position source.
- Sensor timestamps are converted to the common Teensy `micros()` domain at
  the serial boundary. Hardware report timestamps and data-ready interrupts
  are preserved as a later synchronization improvement.
- A BNO085 physical sensor cannot be validated in this environment yet.
