# Security policy

PARALLAX controls physical hardware and reads environmental sensor data. Treat
the Pi deployment as a private device, not as an internet-facing service.

## Safe defaults

- ROS bridge, Foxglove bridge, artifact API, and camera service default to
  loopback addresses.
- Use the SSH tunnel launcher for remote GUI access.
- Keep `SERVO_COMMANDS=0` until power, travel, clearance, and stop procedures
  have been reviewed.
- Keep `.env`, SSH keys, Wi-Fi profiles, calibration files, maps, bags, camera
  captures, logs, and point clouds outside Git.
- Do not expose the Docker daemon or unauthenticated rosbridge to the internet.

## Reporting

Do not open a public issue containing credentials, private scans, camera data,
or network addresses. If a vulnerability affects a deployment, first remove
the exposed service from the network and rotate any affected credentials, then
contact the project owner through a private channel.

The public source snapshot is not an authorization to operate hardware on an
untrusted network. LAN binding and allowed browser origins are explicit
deployment decisions.
