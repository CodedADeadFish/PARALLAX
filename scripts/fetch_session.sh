#!/usr/bin/env bash
set -euo pipefail

session="${1:?usage: fetch_session.sh SESSION [DESTINATION]}"
destination="${2:-replays/${session}}"
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "${project_root}/${destination}/maps" "${project_root}/${destination}/bags"

host="${LIDAR_PI_SSH_HOST:-${PI_USER:-parallax}@${PI_HOST:-parallax.local}}"
key="${LIDAR_PI_SSH_KEY:-${SSH_KEY_PATH:-${HOME}/.ssh/id_ed25519_parallax}}"
remote="${PI_PROJECT_ROOT:-/opt/parallax}"

scp -r -o BatchMode=yes -o IdentitiesOnly=yes -i "${key}" \
  "${host}:${remote}/maps/${session}.pgm" \
  "${host}:${remote}/maps/${session}.yaml" \
  "${host}:${remote}/maps/${session}.posegraph" \
  "${host}:${remote}/maps/${session}.data" \
  "${project_root}/${destination}/maps/"
scp -r -o BatchMode=yes -o IdentitiesOnly=yes -i "${key}" \
  "${host}:${remote}/bags/${session}" \
  "${project_root}/${destination}/bags/"

echo "Fetched ${session} into ${project_root}/${destination}"
