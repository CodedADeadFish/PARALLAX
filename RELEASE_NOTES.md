# v1.0.0-class-submission

This release describes the first reviewed PARALLAX presentation build.

## Included

- RPLIDAR A1 acquisition and ROS 2 / SLAM integration paths.
- Teensy 4.1 firmware, servo protocol, and BMI160 test profiles.
- Stationary swept-cloud reconstruction and recording workflows.
- Optional camera streaming, calibration, projection, and localization
  interfaces.
- PARALLAX browser GUI, offline viewer, production branding assets, and
  synthetic example data.
- Installation, networking, safety, calibration, testing, and limitation
  documentation.

## Boundaries

The swept cloud is a provisional stationary reconstruction based on scan timing
and commanded tilt. Mobile motion compensation, absolute rotary encoding,
fully calibrated dual-IMU fusion, visual odometry, and continuous RGB 3D SLAM
remain future work. Hardware validation depends on the physical platform.

No private maps, bags, camera recordings, calibration files, credentials, or
deployment-specific secrets are included.
