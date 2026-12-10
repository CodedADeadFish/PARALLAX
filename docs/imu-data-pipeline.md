# IMU data pipeline and replay

`config/imu_pipeline.py` is the hardware-independent layer used for future
BNO085/BMI160 fusion and offline tests. It provides:

- normalized quaternion multiplication, conjugation, relative orientation,
  shortest-path interpolation, and stale-sample detection;
- a timestamped `ImuSample` record with sequence, accuracy, calibration,
  gravity, acceleration, gyro, and a simulated flag;
- parsing of the BNO085 CSV protocol and deterministic simulator samples.

Generate a two-second, 100 Hz fixture without a sensor:

```bash
python3 scripts/replay_imu.py --simulate --rate 100 --duration 2 > /tmp/parallax-imu.jsonl
```

Replay a captured BNO085 CSV log into the same JSONL representation:

```bash
python3 scripts/replay_imu.py --input bno085.log > /tmp/parallax-replay.jsonl
```

The simulator is deliberately marked `simulated: true`; the GUI should never
display it as live hardware. Replay is a preparation tool for stationary
carriage motion, missing packets, delayed samples, and future LiDAR-camera
alignment tests. It does not claim to provide reliable inertial position by
double integrating acceleration.
