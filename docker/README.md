# Pi Docker runtime

The image is based on the official ARM64 ROS 2 Jazzy base and adds the
RPLIDAR driver, `slam_toolbox`, rosbridge, Foxglove bridge, and MCAP recording.

Validate the configuration before starting devices:

```bash
docker compose -f docker/compose.yaml config
docker compose -f docker/compose.yaml build
```

Set `LIDAR_HOST_DEVICE` and `TEENSY_HOST_DEVICE` to reviewed host paths. The
container receives them as `/dev/lidar` and `/dev/teensy`. The camera and
localization adapters are disabled by default. Servo commands must remain
disabled until the external supply and mechanical clearance have been checked.

Services default to loopback addresses. To use a trusted LAN, explicitly set
the bind addresses and allowed browser origins; do not expose the Docker
daemon or unauthenticated rosbridge to the internet.

The artifact API is read-only and serves only configured map and bag roots. It
rejects unsafe path components and symlink escapes. Generated maps, bags,
camera captures, clouds, and logs remain deployment data and are ignored by
Git.
