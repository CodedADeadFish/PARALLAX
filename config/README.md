# Runtime configuration

This directory contains checked-in, non-secret configuration for the Pi runtime.

Do not store passwords, SSH keys, Wi-Fi credentials, raw bag files, or camera data here.

The first bring-up should use stable udev aliases such as `/dev/lidar` and
`/dev/teensy`, or reviewed paths supplied through `LIDAR_HOST_DEVICE` and
`TEENSY_HOST_DEVICE` before ROS node parameters are finalized.

`imu_mounts.yaml` records the independent carriage/base frame names, bus pins,
and calibration placeholders. Its zero offsets are not measured defaults; fill
them from stationary captures after each mounting orientation is finalized.

The optional `imu_pipeline.py` module is hardware-independent and provides
quaternion relative orientation, interpolation, stale-sample checks, BNO085
CSV parsing, and deterministic replay fixtures. `camera_node.py` is likewise
optional and stays alive with an unavailable status when Picamera2/OpenCV or a
camera is not present.

`platform_pose.py` and `persistent_mapping.py` are dependency-light Phase 3
cores for source-aware pose validity and bounded global voxel accumulation.
`platform_pose_node.py` is an optional ROS adapter that reads slam_toolbox TF
and publishes platform pose/trajectory/status without making carriage IMU or
camera estimates authoritative.

`camera_calibration.py` stores measured intrinsics, fixed camera-to-base
extrinsics, and a timestamp tolerance without requiring OpenCV. The companion
`lidar_camera_projection.py` performs frame-aware projection, FOV/behind-camera
validation, conservative pixel occlusion checks, and optional RGB sampling.
Use `scripts/set_camera_extrinsics.py` after the checkerboard step; see
`docs/camera-calibration.md`. The checked-in JSON is only a placeholder.
