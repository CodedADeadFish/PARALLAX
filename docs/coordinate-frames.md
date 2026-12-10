# PARALLAX coordinate frames

The preparation interfaces use explicit frames so a future fusion module does
not confuse the rotating carriage with the stationary base:

```text
map
└── odom
    └── base_link
        ├── front_camera_link
        └── carriage_link  (servo axis / moving platform)
            ├── laser
            └── carriage_imu_link or carriage_bno085_link
```

`map` is the SLAM/world frame, `odom` is the local continuous frame, and
`base_link` belongs to the stationary platform. `carriage_link` rotates around
the measured servo axis. The LiDAR and carriage sensor frames are separate so
mounting offsets can be calibrated instead of hard-coded. The fixed camera is
attached to `base_link`, not to the carriage.

The current swept-cloud tool still uses commanded servo pulse as a provisional
tilt angle. Once BNO085 data is available, compare the relative carriage/base
quaternion and angular velocity with that command; do not replace LiDAR scan
matching with double-integrated accelerometer position.
