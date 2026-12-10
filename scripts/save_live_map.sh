#!/usr/bin/env bash
set -euo pipefail

name="${1:-map-$(date -u +%Y%m%dT%H%M%SZ)}"
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "${project_root}/maps"
cd "${project_root}"

docker compose -f docker/compose.yaml run --rm ros2 \
  python3 /workspace/config/save_map.py "/workspace/maps/${name}"
