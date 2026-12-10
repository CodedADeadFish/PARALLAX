#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
host="${LIDAR_PI_SSH_HOST:-${PI_USER:-parallax}@${PI_HOST:-parallax.local}}"
key="${LIDAR_PI_SSH_KEY:-${SSH_KEY_PATH:-${HOME}/.ssh/id_ed25519_parallax}}"
local_port="${GUI_BRIDGE_PORT:-19090}"
artifact_port="${GUI_ARTIFACT_PORT:-18081}"
foxglove_port="${GUI_FOXGLOVE_PORT:-18765}"
camera_port="${GUI_CAMERA_PORT:-18082}"

owns_tunnel=0
tunnel_pid=""
start_tunnel() {
  ssh -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 \
    -o IdentitiesOnly=yes -i "${key}" -N \
    -L "${local_port}:127.0.0.1:9090" -L "${artifact_port}:127.0.0.1:8081" -L "${foxglove_port}:127.0.0.1:8765" -L "${camera_port}:127.0.0.1:8082" "${host}" &
  tunnel_pid=$!
  owns_tunnel=1
}
cleanup() {
  if [[ "${owns_tunnel}" == "1" && -n "${tunnel_pid}" ]]; then
    kill "${tunnel_pid}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM
port_open() {
  python3 - "$1" <<'PY'
import socket
import sys
try:
    with socket.create_connection(("127.0.0.1", int(sys.argv[1])), timeout=0.35):
        raise SystemExit(0)
except OSError:
    raise SystemExit(1)
PY
}
tunnel_ports_open() {
  port_open "${local_port}" && port_open "${artifact_port}" &&
    port_open "${foxglove_port}" && port_open "${camera_port}"
}
find_existing_tunnel() {
  ps -ax -o pid=,command= | awk -v p="${local_port}" -v a="${artifact_port}" -v f="${foxglove_port}" -v c="${camera_port}" '$0 ~ /[s]sh/ && $0 ~ ("-L " p ":127.0.0.1:9090") && $0 ~ ("-L " a ":127.0.0.1:8081") && $0 ~ ("-L " f ":127.0.0.1:8765") && $0 ~ ("-L " c ":127.0.0.1:8082") {if (!found) {print $1; found=1}}'
}
start_tunnel
sleep 1
# If a previous launcher was interrupted after creating its SSH tunnel, reuse
# only a process whose four forwards are still listening. A dead/zombie ssh
# process is cleaned up before retrying once.
if ! kill -0 "${tunnel_pid}" 2>/dev/null || ! tunnel_ports_open; then
  if kill -0 "${tunnel_pid}" 2>/dev/null; then
    kill "${tunnel_pid}" 2>/dev/null || true
    wait "${tunnel_pid}" 2>/dev/null || true
  fi
  existing="$(find_existing_tunnel)"
  if [[ -n "${existing}" ]] && tunnel_ports_open; then
    tunnel_pid="${existing}"
    owns_tunnel=0
    echo "Reusing existing SSH tunnel (pid ${existing})."
  else
    if [[ -n "${existing}" ]]; then
      kill "${existing}" 2>/dev/null || true
      sleep 0.5
    fi
    start_tunnel
    sleep 1
    if ! kill -0 "${tunnel_pid}" 2>/dev/null || ! tunnel_ports_open; then
      echo "SSH tunnel failed; check SSH access to ${host}." >&2
      exit 1
    fi
  fi
fi
echo "GUI: http://127.0.0.1:8080"
echo "Bridge: ws://127.0.0.1:${local_port}"
echo "Recordings: http://127.0.0.1:${artifact_port}/sessions"
echo "Foxglove: ws://127.0.0.1:${foxglove_port}"
echo "Camera: http://127.0.0.1:${camera_port}"
cd "${root}"
if lsof -nP -iTCP:8080 -sTCP:LISTEN >/dev/null 2>&1; then
  echo "GUI server already running on http://127.0.0.1:8080; reusing it."
  while kill -0 "${tunnel_pid}" 2>/dev/null; do sleep 2; done
  exit 0
fi
python3 -m http.server 8080 --directory gui --bind 127.0.0.1
