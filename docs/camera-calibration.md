# Camera calibration and projection

The camera path is optional and independent of LiDAR, SLAM, servo control, and
recording. The fixed camera should be mounted to the stationary base, not the
tilting carriage.

Capture 15–25 checkerboard images at the stream resolution, then run:

```bash
python3 scripts/calibrate_camera.py \
  --images calibration/*.jpg --columns 9 --rows 6 \
  --square-size-m 0.025 --output config/camera_calibration.json
```

The generated calibration file is intentionally ignored by Git. Measure the
fixed camera-to-base transform and apply it with
`scripts/set_camera_extrinsics.py`; do not publish real calibration data from a
private environment.

`config/lidar_camera_projection.py` performs frame-aware projection, field-of-
view checks, and conservative pixel occlusion checks. It does not provide
visual odometry, metric camera translation, or time-synchronized moving RGB
mapping. LiDAR/SLAM remains the metric pose authority.
