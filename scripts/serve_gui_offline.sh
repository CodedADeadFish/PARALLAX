#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
port="${1:-8088}"
cd "${root}"
echo "PARALLAX Mac-only offline backup: http://127.0.0.1:${port}/?offline=1"
echo "Live Pi controls, camera, and remote recordings are disabled in this mode."
exec python3 -m http.server "${port}" --directory gui --bind 127.0.0.1
