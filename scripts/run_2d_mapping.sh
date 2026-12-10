#!/usr/bin/env bash
set -euo pipefail

duration="${1:-60}"
map_name="${2:-map-$(date -u +%Y%m%dT%H%M%SZ)}"
continue_from="${3:-}"
continue_from="${continue_from#maps/}"
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "${project_root}/logs" "${project_root}/maps"
cd "${project_root}"

docker compose -f docker/compose.yaml run --rm ros2 bash -lc '
  set -e
  ros2 run rplidar_ros rplidar_composition --ros-args \
    -p serial_port:=/dev/lidar -p serial_baudrate:=115200 \
    -p frame_id:=laser -p inverted:=false -p angle_compensate:=true \
    >/workspace/logs/rplidar-driver.log 2>&1 &
  lidar_pid=$!
  ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom laser \
    >/workspace/logs/static-tf.log 2>&1 &
  tf_pid=$!
  ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:=/workspace/config/slam_toolbox.yaml \
    >/workspace/logs/slam-toolbox.log 2>&1 &
  slam_pid=$!
  ros2 bag record -s mcap -o "/workspace/bags/'"${map_name}"'" /scan \
    >/workspace/logs/bag-'"${map_name}"'.log 2>&1 &
  bag_pid=$!
  cleanup() { kill "${bag_pid}" "${slam_pid}" "${tf_pid}" "${lidar_pid}" 2>/dev/null || true; wait "${bag_pid}" "${slam_pid}" "${tf_pid}" "${lidar_pid}" 2>/dev/null || true; }
  trap cleanup EXIT
  sleep 8
  if [[ -n "'"${continue_from}"'" ]]; then
    ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph \
      "{filename: /workspace/maps/'"${continue_from}"', match_type: 1, initial_pose: {x: 0.0, y: 0.0, theta: 0.0}}" || true
  fi
  python3 /workspace/config/save_map.py "/workspace/maps/'"${map_name}"'"
  sleep "'"${duration}"'"
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: /workspace/maps/'"${map_name}"'}" || true
'
