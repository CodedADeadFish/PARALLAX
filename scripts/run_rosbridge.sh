#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${project_root}"

echo "This starts a LAN-facing ROS WebSocket on port 9090. Review firewall/authentication first."
exec docker compose -f docker/compose.yaml run --rm ros2 \
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090
