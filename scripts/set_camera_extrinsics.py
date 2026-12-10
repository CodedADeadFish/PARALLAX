#!/usr/bin/env python3
"""Set the measured fixed camera-to-base transform in a calibration JSON.

The translation is metres. Roll, pitch, and yaw are degrees in the configured
base-frame convention. This tool intentionally requires explicit values so a
placeholder identity transform is not mistaken for a hardware measurement.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.camera_calibration import CameraCalibration
from config.frame_transforms import Transform


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="existing calibration JSON")
    parser.add_argument("--output", type=Path, help="output JSON (default: overwrite input atomically)")
    parser.add_argument("--translation-m", nargs=3, type=float, required=True, metavar=("X", "Y", "Z"))
    parser.add_argument("--rpy-deg", nargs=3, type=float, required=True, metavar=("ROLL", "PITCH", "YAW"))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    calibration = CameraCalibration.load(args.input)
    roll, pitch, yaw = (math.radians(value) for value in args.rpy_deg)
    updated = CameraCalibration(
        intrinsics=calibration.intrinsics,
        camera_frame=calibration.camera_frame,
        parent_frame=calibration.parent_frame,
        parent_to_camera=Transform(tuple(args.translation_m), quaternion_from_rpy(roll, pitch, yaw)),
        sync_tolerance_ms=calibration.sync_tolerance_ms,
        source=("checkerboard+measured-extrinsics" if calibration.source.startswith("checkerboard")
                else ("placeholder+measured-extrinsics" if calibration.source == "placeholder" else "measured-extrinsics")),
        checkerboard=calibration.checkerboard,
        lidar_frame=calibration.lidar_frame,
    )
    destination = args.output or args.input
    updated.save(destination)
    print(f"saved fixed {updated.parent_frame} → {updated.camera_frame} transform to {destination}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
