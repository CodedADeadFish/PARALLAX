# Arduino Nano BMI160 diagnostic

This is a temporary sensor-isolation test only. It does not control the servo
or the LiDAR and is not part of the final dual-IMU architecture.

The classic Nano uses I²C on A4 (SDA) and A5 (SCL). Its normal logic supply is
5 V, so connect the BMI160 only through a breakout with a documented regulator
and I²C level shifting, or add a bidirectional 3.3 V level shifter. Power the
sensor side at 3.3 V. Do not connect a bare BMI160 directly to 5 V logic.

The sketch probes `0x68` and `0x69`, requires `CHIP_ID=0xD1`, and emits the
same labeled `IMU,nano,...` format used by the other diagnostics. It never
attaches a servo pin.

Build/upload from the Pi after checking the electrical interface:

```bash
cd /path/to/parallax/arduino/nano_bmi160_test
pio run -t upload --upload-port "${NANO_DEVICE:-/dev/ttyUSB0}"
pio device monitor -b 115200
```
