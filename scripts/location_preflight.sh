#!/usr/bin/env bash
set -euo pipefail

# Read-only check for a new network/location. It does not change network
# settings, log in to captive portals, or start/stop project services.
host="${LIDAR_PI_SSH_HOST:-${PI_USER:-parallax}@${PI_HOST:-parallax.local}}"
key="${LIDAR_PI_SSH_KEY:-${SSH_KEY_PATH:-${HOME}/.ssh/id_ed25519_parallax}}"

if [[ ! -r "${key}" ]]; then
  echo "SSH key not readable: ${key}" >&2
  echo "Set LIDAR_PI_SSH_KEY to the dedicated Pi key." >&2
  exit 2
fi

echo "PARALLAX location preflight"
echo "  SSH target: ${host}"
echo "  SSH key:    ${key}"
echo
echo "Checking SSH reachability and project devices…"
ssh -o BatchMode=yes -o ConnectTimeout=6 -o IdentitiesOnly=yes -i "${key}" "${host}" \
  'printf "Pi: "; hostname; printf "OS: "; . /etc/os-release && printf "%s\\n" "${PRETTY_NAME}"; printf "LiDAR: "; test -e "${LIDAR_HOST_DEVICE:-/dev/lidar}" && echo present || echo missing; printf "Teensy: "; test -e "${TEENSY_HOST_DEVICE:-/dev/teensy}" && echo present || echo missing; printf "Project: "; test -d "${PROJECT_ROOT:-$PWD}" && echo present || echo missing; printf "Control plane: "; docker ps --format "{{.Names}} {{.Status}}" | sed -n "1p" || true'

echo
echo "Preflight passed. Start the Pi control plane, then run:"
echo "  LIDAR_PI_SSH_HOST=${host} ./scripts/serve_gui_tunneled.sh"
