# Teensy 4.1 firmware candidate

This is a new, reviewable firmware candidate for the agreed wiring:

- BMI160 carriage I2C: `Wire`, SDA 18, SCL 19, 3.3 V, GND; address 0x68 or 0x69
- BMI160 base I2C: `Wire1`, SDA 17, SCL 16, 3.3 V, GND; address 0x68 or 0x69
- DSServo PWM: pin 9
- USB serial: 115200 baud

Safety behavior:

- Servo output is disabled at boot and the servo pin is not attached.
- `SWEEP ON` is required before PWM is generated.
- Pulse commands are clamped to the assumed 500–2500 microsecond DSServo 180° range.
- `SWEEP OFF` detaches the servo output.
- `SWEEP ANGLE 1` through `SWEEP ANGLE 90` selects the symmetric tilt envelope; the default is ±30°.
- Each BMI160 can be absent without preventing the other from operating.
- Both sensors share the Teensy's `micros()` timestamp and are emitted at
  100 Hz by default. `IMU RATE 200` enables 200 Hz for both.
- BMI160 telemetry is emitted with `micros()` timestamps. The
  configured ranges are ±2 g (16384 LSB/g) and ±250 dps (131.2 LSB/dps).
- Startup scans both buses, verifies `CHIP_ID=0xD1`, and reports each selected address.

Build with PlatformIO, inspect the generated binary, and review the pin/wiring assumptions before flashing. Do not connect external servo power for the first firmware test; verify serial output and I2C addresses first.

The assumed 180° servo has a ±90° software ceiling. Validate the actual mechanical stops, horn alignment, and external 6 V supply before enabling a wide sweep.

## BMI160-only hardware test

The standalone project in `teensy/bmi160_test/` disables servo output and
prints each chip ID plus independent raw accelerometer/gyro lines. Build and flash
that project first when validating a new sensor:

```bash
cd teensy/bmi160_test
pio run -t upload
pio device monitor -b 115200
```

Capture a stationary run and inspect each sensor with
`scripts/analyze_bmi160_log.py --sensor carriage` or `--sensor base`. Repeat with a supervised servo sweep to
separate sensor noise and gyro bias from vibration or electrical interference.

The normal `teensy41` environment also contains a no-op-safe optional BNO085
carriage driver. It reports `BNO085_UNAVAILABLE` when the Adafruit library or
physical sensor is absent, so the existing BMI160/servo firmware still runs.
Use `pio run -e teensy41_bno085` only after checking the SPI wiring and the
placeholder CS/INT/RESET pins in `teensy/src/main.cpp`; this environment adds
Adafruit BNO08x and emits quaternion, linear-acceleration, gyro, gravity,
accuracy, and calibration telemetry.
