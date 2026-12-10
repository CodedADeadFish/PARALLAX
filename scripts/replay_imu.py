#!/usr/bin/env python3
"""Generate or replay the hardware-independent PARALLAX IMU record format.

This intentionally writes JSONL to stdout so it can be piped into a capture,
fixture, or later ROS adapter without requiring a sensor or a running Pi.
"""
import argparse
import json
import sys
import time
from pathlib import Path

from config.imu_pipeline import ImuSample, parse_bno085_line, sample_to_json, simulate_samples


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true", help="emit deterministic simulated carriage samples")
    mode.add_argument("--input", type=Path, help="replay a BNO085 CSV log")
    parser.add_argument("--rate", type=int, default=100, choices=(100, 200))
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--realtime", action="store_true", help="sleep between replay records")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.simulate:
        samples = simulate_samples(rate_hz=args.rate, duration_s=args.duration)
        previous = None
        for sample in samples:
            if args.realtime and previous is not None:
                time.sleep(max(0.0, (sample.timestamp_us - previous) / 1_000_000))
            print(sample_to_json(sample), flush=True)
            previous = sample.timestamp_us
        return
    for line in args.input.read_text(encoding="utf-8").splitlines():
        sample = parse_bno085_line(line)
        if sample is not None:
            print(sample_to_json(sample))


if __name__ == "__main__":
    main()
