# Platform localization and persistent mapping

The Phase 3 interfaces are conservative. LiDAR/SLAM TF is the metric platform
pose source; camera status, IMU orientation, and servo pulse remain labeled
auxiliary measurements.

Localization is disabled by default. Enable it only after stationary Phase 2
validation and after reviewing the deployment configuration:

```bash
LOCALIZATION_ENABLED=1 SERVO_COMMANDS=0 ./scripts/run_control_plane.sh
```

The adapter publishes platform pose, trajectory, and JSON status topics. A
valid pose can anchor a stationary sweep in the bounded persistent voxel map.
Without a valid pose, the local provisional cloud remains available and is
explicitly labeled as such.

Mobile localization, RGB registration, and absolute encoder fusion remain
experimental. Record measured distances, heading error, stale-state behavior,
and cloud alignment before treating this path as validated.
