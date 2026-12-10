#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${project_root}"
bridge_address="${BRIDGE_ADDRESS:-127.0.0.1}"
camera_pid=""
cleanup_camera() { if [[ -n "${camera_pid}" ]]; then kill "${camera_pid}" 2>/dev/null || true; fi; }
trap cleanup_camera EXIT INT TERM
if [[ "${CAMERA_ENABLED:-0}" == "1" ]]; then
  camera_port="${CAMERA_HTTP_PORT:-8082}"
  if ss -ltn 2>/dev/null | grep -q ":${camera_port} "; then
    echo "Reusing existing host camera stream on ${CAMERA_HTTP_ADDRESS:-127.0.0.1}:${camera_port}."
  else
    echo "Starting host camera stream on ${CAMERA_HTTP_ADDRESS:-127.0.0.1}:${camera_port}."
    nohup env CAMERA_ENABLED=1 CAMERA_WIDTH="${CAMERA_WIDTH:-1280}" CAMERA_HEIGHT="${CAMERA_HEIGHT:-720}" CAMERA_RATE_HZ="${CAMERA_RATE_HZ:-10}" CAMERA_HTTP_ADDRESS="${CAMERA_HTTP_ADDRESS:-127.0.0.1}" CAMERA_ALLOWED_ORIGINS="${CAMERA_ALLOWED_ORIGINS:-http://127.0.0.1:8080,http://localhost:8080}" CAMERA_HTTP_PORT="${camera_port}" PARALLAX_CAMERA_CAPTURE_DIR="${PARALLAX_CAMERA_CAPTURE_DIR:-${project_root}/recordings/camera}" PARALLAX_CAMERA_CALIBRATION="${PARALLAX_CAMERA_CALIBRATION:-${project_root}/config/camera_calibration.json}" python3 "${project_root}/scripts/camera_http_server.py" > "${project_root}/logs/camera-http.log" 2>&1 &
    camera_pid=$!
  fi
fi
echo "Starting rosbridge on ${bridge_address}:9090, Foxglove Bridge on ${bridge_address}:8765, and the stationary-scan controller."
compose_files=(-f docker/compose.yaml)
teensy_host_device="${TEENSY_HOST_DEVICE:-/dev/teensy}"
if [[ ! -e "${teensy_host_device}" ]]; then
  echo "Teensy serial device not found at ${teensy_host_device}; starting LiDAR/SLAM without Teensy telemetry."
  compose_files+=(-f docker/compose.no-teensy.yaml)
fi
docker compose "${compose_files[@]}" run --rm ros2 bash -lc '
  ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 address:='"${bridge_address}"' >/workspace/logs/rosbridge.log 2>&1 &
  bridge_pid=$!
  ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 address:='"${bridge_address}"' >/workspace/logs/foxglove-bridge.log 2>&1 &
  foxglove_pid=$!
  python3 /workspace/config/artifact_server.py >/workspace/logs/artifact-server.log 2>&1 &
  artifact_pid=$!
  python3 /workspace/config/teensy_bridge.py >/workspace/logs/teensy-bridge.log 2>&1 &
  teensy_pid=$!
  localization_pid=""
  if [[ "${LOCALIZATION_ENABLED:-0}" == "1" ]]; then
    python3 /workspace/config/platform_pose_node.py >/workspace/logs/platform-pose.log 2>&1 &
    localization_pid=$!
    echo "Platform pose adapter enabled; TF/LiDAR remains the metric source."
  else
    echo "Platform pose adapter disabled; set LOCALIZATION_ENABLED=1 after Phase 2 validation."
  fi
  trap "kill ${bridge_pid} ${foxglove_pid} ${artifact_pid} ${teensy_pid} ${localization_pid} 2>/dev/null || true" EXIT
  python3 /workspace/config/scan_controller.py
'
