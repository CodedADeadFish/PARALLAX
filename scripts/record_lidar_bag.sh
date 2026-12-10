#!/usr/bin/env bash
set -euo pipefail

duration="${1:-30}"
name="${2:-lidar-$(date -u +%Y%m%dT%H%M%SZ)}"
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

mkdir -p "${project_root}/bags" "${project_root}/logs"
cd "${project_root}"

docker compose -f docker/compose.yaml run --rm ros2 bash -lc '
  set -e
  ros2 run rplidar_ros rplidar_composition --ros-args \
    -p serial_port:=/dev/lidar \
    -p serial_baudrate:=115200 \
    -p frame_id:=laser \
    -p inverted:=false \
    -p angle_compensate:=true \
    >/workspace/logs/rplidar-driver.log 2>&1 &
  driver_pid=$!
  cleanup() { kill "${driver_pid}" 2>/dev/null || true; wait "${driver_pid}" 2>/dev/null || true; }
  trap cleanup EXIT
  sleep 4
  set +e
  timeout "'"${duration}"'s" ros2 bag record -s mcap -o "/workspace/bags/'"${name}"'" /scan
  record_status=$?
  set -e
  if [[ "${record_status}" -ne 0 && "${record_status}" -ne 124 ]]; then
    exit "${record_status}"
  fi
'
