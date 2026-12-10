# Installation and bring-up

This guide describes a clean deployment without embedding a specific user's
hostname, username, SSH key, Wi-Fi profile, or filesystem layout.

## Pi host

1. Install a supported ARM64 Linux distribution, Docker, and Compose.
2. Copy the repository to a private directory on the Pi.
3. Create stable udev aliases such as `/dev/lidar` and `/dev/teensy`, or set
   `LIDAR_HOST_DEVICE` and `TEENSY_HOST_DEVICE` to reviewed device paths.
4. Copy `.env.example` to `.env` and set deployment-specific values locally.
5. Run:

   ```bash
   ./scripts/pi_preflight.sh
   docker compose -f docker/compose.yaml config
   docker compose -f docker/compose.yaml build
   ```

The optional Docker installer is intentionally not run automatically. Review
`scripts/install_docker_pi.sh` before using it on a new machine.

## Teensy

Build the canonical firmware with PlatformIO from `teensy/`:

```bash
pio run
```

Review the exact board, libraries, serial device, and servo safety procedure
before uploading. The repository preparation process does not flash hardware.

## Mac viewer

The Mac needs Python 3, a browser, and an SSH key that is stored outside this
repository. Set `LIDAR_PI_SSH_HOST` and `LIDAR_PI_SSH_KEY`, then run
`scripts/serve_gui_tunneled.sh`. The browser connects only to local forwarded
ports; ROS 2 is not required on the Mac.

## First run

Start with `SERVO_COMMANDS=0` and the camera disabled. Confirm LiDAR and the
GUI before enabling optional camera, IMU, localization, or servo features.
