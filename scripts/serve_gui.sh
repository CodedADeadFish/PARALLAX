#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${root}"
exec python3 -m http.server "${1:-8080}" --directory gui --bind 127.0.0.1
