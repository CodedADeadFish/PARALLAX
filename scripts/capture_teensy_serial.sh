#!/usr/bin/env bash
set -euo pipefail

device="${TEENSY_DEVICE:-${1:-/dev/teensy}}"
duration="${CAPTURE_DURATION:-${2:-30}}"
output="${CAPTURE_OUTPUT:-${3:-teensy-$(date -u +%Y%m%dT%H%M%SZ).log}}"

if [[ ! -e "${device}" ]]; then
  echo "Missing Teensy device: ${device}" >&2
  exit 1
fi

stty -F "${device}" 115200 raw -echo -ixon -ixoff min 0 time 5
echo "Capturing ${device} for ${duration}s to ${output}; this script sends no bytes."
timeout "${duration}s" cat "${device}" | tee "${output}" || true
echo "Capture complete: ${output}"
