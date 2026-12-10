# BMI160 validation

The carriage BMI160 is wired to the Teensy 4.1 at 3.3 V, GND, SDA 18, and SCL
19 (`Wire`). The optional base BMI160 uses 3.3 V, GND, SDA 17, and SCL 16
(`Wire1`). Each bus may use address `0x68` or `0x69`; the chip ID must be
`0xD1`.

## 1. Sensor-only test

Keep the external 6 V servo supply disconnected. Flash the standalone test
firmware, which never attaches the servo pin:

```bash
cd teensy/bmi160_test
pio run -t upload
pio device monitor -b 115200
```

Expected output includes:

```text
BMI160_TEST_START,carriage=SDA18/SCL19,base=SDA17/SCL16,rate_hz=100
IMU_PROBE,carriage,addr=0x68,chip_id=0xD1
IMU_PROBE,base,addr=0x68,chip_id=0xD1
IMU,carriage,<micros>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>
IMU,base,<micros>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>
```

If the address is `0x69`, check the breakout's SDO/SA0 strap. If the chip ID
is not `0xD1`, stop and identify the installed part before changing code.

Capture at least 30 seconds without touching the carriage:

```bash
TEENSY_DEVICE=/dev/teensy ./scripts/capture_teensy_serial.sh 30 bmi160-stationary.log
./scripts/analyze_bmi160_log.py --sensor all bmi160-stationary.log
```

Each report should show approximately 100 Hz, an accelerometer norm near 1 g,
and a repeatable gyro mean that can be used as that sensor's stationary bias
estimate. It is valid for the base sensor to report `BMI160_NOT_FOUND` until
it is mounted; that must not prevent carriage samples.
Record the carriage orientation and which axis points up; do not silently
subtract a bias until the mounting orientation has been documented.

## 2. Integrated firmware test

After the sensor-only test passes, flash the normal firmware in `teensy/`.
Verify the boot output contains `IMU_FORMAT,BMI160` and `IMU_DIAG` reports
`chip_id=0xD1`. Start the Pi bridge with servo commands disabled first and
confirm `/teensy/imu` is receiving data.

Only after the electrical and mechanical review, reconnect the external servo
supply. Use a narrow ±5° or ±10° sweep at Precision speed, with the carriage
clear of obstacles. Capture a second log and compare it with the stationary
report. Look for:

- no `BMI160_I2C_ERROR` or `IMU_ERR` lines;
- no malformed or dropped serial lines;
- stable sample rate while the servo moves;
- a gyro response correlated with the commanded sweep;
- no sustained accelerometer saturation or unexplained step changes.

The current firmware reports commanded servo pulse, not measured shaft angle.
The BMI160 can help estimate carriage motion, but it does not replace an
absolute rotary encoder. Orientation fusion and motion-compensated clouds stay
disabled until these captures and the sensor-axis convention are reviewed.
