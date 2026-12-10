#!/usr/bin/env python3
"""Calibrate Pi-camera intrinsics from checkerboard images.

Example:
  python3 scripts/calibrate_camera.py --images calibration/*.jpg \
      --columns 9 --rows 6 --square-size-m 0.025 \
      --output config/camera_calibration.json

The generated file contains measured intrinsics but leaves the fixed
base-to-camera extrinsic as identity until the mount is measured separately.
"""
from __future__ import annotations

import argparse
import glob
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

try:
    import cv2
    import numpy as np
except ImportError as error:  # pragma: no cover - exercised on minimal Pi images
    cv2 = None
    np = None
    _IMPORT_ERROR = error

from config.camera_calibration import CameraCalibration, CameraIntrinsics
from config.frame_transforms import Transform


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", nargs="+", required=True, help="checkerboard image paths or globs")
    parser.add_argument("--columns", type=int, required=True, help="inner checkerboard corners across")
    parser.add_argument("--rows", type=int, required=True, help="inner checkerboard corners down")
    parser.add_argument("--square-size-m", type=float, required=True, help="checkerboard square edge in metres")
    parser.add_argument("--output", type=Path, required=True, help="calibration JSON output")
    parser.add_argument("--camera-frame", default="front_camera_link")
    parser.add_argument("--parent-frame", default="base_link")
    parser.add_argument("--sync-tolerance-ms", type=float, default=100.0)
    return parser.parse_args()


def expand_images(patterns: list[str]) -> list[Path]:
    values = []
    for pattern in patterns:
        matches = [Path(value) for value in glob.glob(pattern)]
        values.extend(matches or [Path(pattern)])
    return sorted({path.resolve() for path in values if path.is_file()})


def calibrate(args: argparse.Namespace) -> dict:
    if cv2 is None or np is None:
        raise RuntimeError(f"OpenCV and NumPy are required for checkerboard calibration: {_IMPORT_ERROR}")
    if args.columns < 2 or args.rows < 2 or args.square_size_m <= 0:
        raise ValueError("checkerboard dimensions must be >=2 and square size must be positive")
    image_paths = expand_images(args.images)
    if not image_paths:
        raise FileNotFoundError("no checkerboard images matched")
    object_points = np.zeros((args.rows * args.columns, 3), np.float32)
    object_points[:, :2] = np.mgrid[0:args.columns, 0:args.rows].T.reshape(-1, 2)
    object_points *= float(args.square_size_m)
    world_points, image_points, image_size = [], [], None
    for path in image_paths:
        image = cv2.imread(str(path))
        if image is None:
            continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        image_size = (gray.shape[1], gray.shape[0])
        found, corners = cv2.findChessboardCorners(gray, (args.columns, args.rows), None)
        if not found:
            continue
        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        world_points.append(object_points.copy())
        image_points.append(refined)
    if len(world_points) < 3 or image_size is None:
        raise RuntimeError(f"only {len(world_points)} usable checkerboard images; capture at least 3, preferably 15+")
    rms, matrix, distortion, _, _ = cv2.calibrateCamera(world_points, image_points, image_size, None, None)
    calibration = CameraCalibration(
        intrinsics=CameraIntrinsics(
            width=image_size[0], height=image_size[1], fx=float(matrix[0, 0]), fy=float(matrix[1, 1]),
            cx=float(matrix[0, 2]), cy=float(matrix[1, 2]), distortion=tuple(float(value) for value in distortion.ravel()),
        ), camera_frame=args.camera_frame, parent_frame=args.parent_frame,
        parent_to_camera=Transform(), sync_tolerance_ms=args.sync_tolerance_ms,
        source="checkerboard-intrinsics-only",
        checkerboard={"columns": args.columns, "rows": args.rows, "square_size_m": args.square_size_m,
                      "images_seen": len(image_paths), "images_used": len(world_points), "rms_reprojection_error_px": float(rms)},
    )
    calibration.save(args.output)
    return calibration.as_dict()


def main() -> int:
    try:
        value = calibrate(parse_args())
    except (OSError, ValueError, RuntimeError) as error:
        print(f"calibrate_camera: {error}", file=sys.stderr)
        return 2
    print(value)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
