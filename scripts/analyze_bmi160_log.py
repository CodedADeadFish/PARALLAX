#!/usr/bin/env python3
"""Summarize BMI160 IMU lines captured from the Teensy serial stream.

The analyzer is intentionally dependency-free. Run it on a stationary capture,
then on a servo-sweep capture, and compare the reported gyro bias, accel norm,
noise, and sample rate.
"""
import argparse
import json
import math
import statistics
from pathlib import Path


ACCEL_LSB_PER_G = 16384.0
GYRO_LSB_PER_DPS = 131.2


def samples(path, sensor=None):
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        fields = line.strip().split(",")
        if len(fields) < 8 or fields[0] != "IMU":
            continue
        try:
            if len(fields) >= 9:
                current_sensor, timestamp, values = fields[1], fields[2], fields[3:9]
            else:  # Legacy single-IMU format: IMU,<timestamp>,...
                current_sensor, timestamp, values = "carriage", fields[1], fields[2:8]
            if sensor and sensor != "all" and current_sensor != sensor:
                continue
            yield int(timestamp), tuple(float(value) for value in values)
        except ValueError:
            continue


def stats(values):
    if not values:
        return {"mean": None, "stddev": None, "min": None, "max": None}
    return {
        "mean": statistics.fmean(values),
        "stddev": statistics.pstdev(values) if len(values) > 1 else 0.0,
        "min": min(values),
        "max": max(values),
    }


def summarize(path, sensor="carriage"):
    rows = list(samples(path, sensor))
    accel = [[row[1][axis] / ACCEL_LSB_PER_G for row in rows] for axis in range(3)]
    gyro = [[row[1][axis] / GYRO_LSB_PER_DPS for row in rows] for axis in range(3, 6)]
    norms = [math.sqrt(sum(value * value for value in vector)) for vector in zip(*accel)] if rows else []
    elapsed = (rows[-1][0] - rows[0][0]) / 1_000_000.0 if len(rows) > 1 else 0.0
    return {
        "file": str(path),
        "sensor": sensor,
        "samples": len(rows),
        "sample_rate_hz": (len(rows) - 1) / elapsed if elapsed > 0 else None,
        "accelerometer_g": {axis: stats(values) for axis, values in zip(("x", "y", "z"), accel)},
        "gyro_dps": {axis: stats(values) for axis, values in zip(("x", "y", "z"), gyro)},
        "accel_norm_g": stats(norms),
        "gyro_bias_dps": {axis: statistics.fmean(values) if values else None for axis, values in zip(("x", "y", "z"), gyro)},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--sensor", choices=("carriage", "base", "all"), default="carriage")
    args = parser.parse_args()
    if args.sensor == "all":
        report = {sensor: summarize(args.capture, sensor) for sensor in ("carriage", "base")}
    else:
        report = summarize(args.capture, args.sensor)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
