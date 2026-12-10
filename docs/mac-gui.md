# MacBook viewer and control layer

The recommended later GUI is a MacBook application with two modes:

1. **Live view/control:** connect to ROS 2 over the local LAN, show `/scan`, `/map`, TF, recording status, and expose start/stop/record controls.
2. **Replay/analysis:** open the per-session MCAP bag and PGM/YAML map without requiring the Pi hardware.

Keep the GUI separate from the camera application. A small ROS bridge or a Mac Ubuntu VM can provide the ROS 2 runtime; the Pi should remain the acquisition host. Controls should call explicit project scripts rather than arbitrary shell commands, and servo controls should stay disabled until external power and mechanical clearance are checked.

The current Pi artifacts are designed for this split: each session gets a unique map name, bag name, and optional serialized pose graph.

An initial browser frontend is available at `gui/index.html`. It subscribes to `/map` and `/scan` through a ROS WebSocket bridge. The control buttons are intentionally disabled until the bridge exposure and command authentication are reviewed.

The image includes `rosbridge_suite`. The recommended `scripts/run_control_plane.sh`
starts rosbridge, Foxglove, the artifact API, and the scan controller together;
`scripts/run_rosbridge.sh` remains a lower-level LAN-facing option. Review LAN
trust and authentication before exposing any bridge directly.

The stationary-scan control plane is started with `scripts/run_control_plane.sh`. Once it is running, the GUI publishes `START <session> <storage-root>` or `START_SWEEP <session> <speed> <angle> <storage-root>` and `STOP` on `/project/command`, and receives JSON status on `/project/status`. A session stop saves the map, pose graph, MCAP bag, cloud, and logs below the selected root. The GUI Settings → Run storage card displays those paths and validates the next-run root before sending it. Servo motion remains gated twice: the operator must start the container with `SERVO_COMMANDS=1`, and the GUI must pass its hardware-review gate.

The default root is `/workspace`, which maps to the Pi checkout's `maps/`,
`bags/`, and `logs/` directories. `/workspace/recordings` is an additional
persistent bind-mounted profile. See [`docs/storage.md`](storage.md) before
adding another host directory or changing the allowed-root environment.

See `docs/networking.md` for same-LAN, private-hotspot, direct-Ethernet, and SSH-tunnel operation.
