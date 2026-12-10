#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
lidar_device="${LIDAR_HOST_DEVICE:-/dev/lidar}"
teensy_device="${TEENSY_HOST_DEVICE:-/dev/teensy}"

echo "Project: ${project_root}"
echo "Host: $(hostname)"
echo "Kernel: $(uname -srmo)"
echo

check_device() {
  local label="$1" path="$2"
  if [[ -e "${path}" ]]; then
    echo "PASS ${label}: ${path} -> $(readlink -f "${path}" 2>/dev/null || printf '%s' "${path}")"
  else
    echo "FAIL ${label}: missing ${path}" >&2
    return 1
  fi
}

check_device "RPLIDAR" "${lidar_device}"
check_device "Teensy" "${teensy_device}"

if id -nG | tr ' ' '\n' | grep -qx dialout; then
  echo "PASS serial permissions: user is in dialout"
else
  echo "FAIL serial permissions: user is not in dialout" >&2
  exit 1
fi

if command -v docker >/dev/null 2>&1; then
  echo "PASS Docker: $(docker --version)"
else
  echo "INFO Docker: not installed (installation remains review-gated)"
fi

echo "Disk:"
df -h "${project_root}"
echo
echo "Project directories:"
for dir in bags config logs maps ros2_ws/src; do
  [[ -d "${project_root}/${dir}" ]] && echo "PASS ${dir}" || echo "FAIL ${dir}"
done
