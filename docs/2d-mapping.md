# 2D mapping

The ROS 2 image includes `slam_toolbox` for a LiDAR-only mapping path. Build the
image, run a stationary or carefully supervised walk-through, and keep the
resulting map, pose graph, and MCAP recording in private storage.

The map topic is intended for the GUI and Foxglove. The raw MCAP is the
authoritative source for later replay. This path does not provide IMU-assisted
6-DoF motion compensation or a 3D result.

For future robotic integration, preserve `/scan`, `/map`, TF, and the recording
interfaces. A robot base should own velocity commands and safety stops; the
mapping controller should not drive mobile motors.
