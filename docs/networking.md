# Networking and remote access

The safe deployment model is: services bind to loopback on the Pi, and the Mac
uses an SSH tunnel. This keeps ROS, recordings, camera frames, and hardware
controls off the surrounding network.

Set the Pi target and key locally:

```bash
export LIDAR_PI_SSH_HOST="<pi-user>@<pi-host>"
export LIDAR_PI_SSH_KEY="/absolute/path/to/the/dedicated-key"
./scripts/location_preflight.sh
./scripts/serve_gui_tunneled.sh
```

The tunnel forwards rosbridge, the read-only artifact API, Foxglove, and the
optional camera to loopback ports on the Mac. Open the local GUI URL printed by
the launcher. Do not forward the Docker daemon or expose rosbridge directly to
the internet; rosbridge and the artifact API are not authentication systems.

If the devices share a managed Wi-Fi network, client isolation or a captive
portal may block SSH even when both devices have internet access. Prefer a
private hotspot, travel router, or direct Ethernet with private addresses.

LAN exposure is an explicit deployment choice. Set `BRIDGE_ADDRESS`,
`ARTIFACT_ADDRESS`, and `CAMERA_HTTP_ADDRESS` only after adding network access
controls appropriate for that environment, and set the corresponding allowed
origins. The public source is not an authorization to expose hardware controls.
