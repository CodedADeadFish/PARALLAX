# LiDAR-only fallback

The platform can operate without the IMU. The RPLIDAR `/scan` stream supports
2D mapping and replayable recording while inertial integration is paused. This
fallback does not provide 6-DoF motion compensation or 3D reconstruction.

Use the project-scoped recorder from a private deployment checkout and keep
the generated MCAP and logs outside Git.
