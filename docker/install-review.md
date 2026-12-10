# Pi container runtime review

Docker is intentionally not installed by the project bootstrap. Before installation, review these effects:

- Docker adds packages and a system service.
- The `docker` group grants root-equivalent access to local users; keep membership limited.
- Docker's bridge networking can add firewall/NAT rules. The project compose file uses host networking so ROS 2 discovery can use the LAN, but Docker's daemon setup still needs review.
- No camera project files are changed by this repository.

After approval, install Docker using the official Debian instructions for Debian 13 ARM64, then verify with:

```bash
docker --version
docker compose version
docker run --rm hello-world
```

Do not run the container until the serial device paths are rechecked and the servo remains unpowered for the initial LiDAR-only test.

The project does not open a ROS WebSocket port by default. Starting `scripts/run_rosbridge.sh` would expose port 9090 through host networking and requires a separate security review.
