#!/usr/bin/env python3
"""Dependency-light LiDAR-to-camera projection and RGB sampling.

The fixed camera is attached to ``base_link``.  A LiDAR point is first moved
from the LiDAR/carriage frame into the base frame (including the instantaneous
servo/carriage transform), then through the measured ``base_link`` to camera
optical-frame transform.  The camera transform is never rotated with the
servo.  This module intentionally does not make visual odometry authoritative.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable, Iterable, Sequence

try:
    from .camera_calibration import CameraCalibration
    from .frame_transforms import Transform
except ImportError:  # direct execution from config/
    from camera_calibration import CameraCalibration
    from frame_transforms import Transform


@dataclass(frozen=True)
class Projection:
    index: int
    u: float | None
    v: float | None
    depth_m: float | None
    valid: bool
    reason: str = ""


@dataclass(frozen=True)
class ColoredPoint:
    x: float
    y: float
    z: float
    rgb: tuple[int, int, int] | None = None
    projection: Projection | None = None


def _point(value: Iterable[Any]) -> tuple[float, float, float]:
    result = tuple(float(item) for item in value)
    if len(result) != 3 or not all(math.isfinite(item) for item in result):
        raise ValueError("points must contain three finite coordinates")
    return result


def _distort(x: float, y: float, coefficients: Sequence[float]) -> tuple[float, float]:
    coefficients = tuple(float(item) for item in coefficients)
    k1, k2, p1, p2, k3 = (coefficients + (0.0,) * 5)[:5]
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    return (x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y)


def project_point(point_parent: Iterable[Any], calibration: CameraCalibration,
                  index: int = 0) -> Projection:
    """Project one point from calibration.parent_frame into image pixels."""
    point = _point(point_parent)
    x, y, z = calibration.parent_to_camera.apply(point)
    if z <= 1e-9:
        return Projection(index, None, None, z, False, "behind-camera")
    xn, yn = _distort(x / z, y / z, calibration.intrinsics.distortion)
    u = calibration.intrinsics.fx * xn + calibration.intrinsics.cx
    v = calibration.intrinsics.fy * yn + calibration.intrinsics.cy
    if not math.isfinite(u) or not math.isfinite(v):
        return Projection(index, None, None, z, False, "non-finite-pixel")
    if u < 0.0 or v < 0.0 or u >= calibration.intrinsics.width or v >= calibration.intrinsics.height:
        return Projection(index, u, v, z, False, "outside-image")
    return Projection(index, u, v, z, True, "")


def project_points(points_parent: Iterable[Iterable[Any]], calibration: CameraCalibration,
                   occlusion: bool = True, occlusion_epsilon_m: float = 0.02) -> list[Projection]:
    """Project points and optionally reject farther points sharing a pixel.

    The z-buffer is a conservative pixel-level visibility check.  It is not a
    mesh occlusion solver, but avoids painting points hidden behind a nearer
    return when LiDAR density is high.
    """
    results = [project_point(point, calibration, index) for index, point in enumerate(points_parent)]
    if not occlusion:
        return results
    nearest: dict[tuple[int, int], float] = {}
    for result in results:
        if result.valid:
            key = (int(round(result.u)), int(round(result.v)))
            nearest[key] = min(nearest.get(key, math.inf), float(result.depth_m))
    return [
        result if not result.valid else (
            result if result.depth_m <= nearest[(int(round(result.u)), int(round(result.v)))] + occlusion_epsilon_m
            else Projection(result.index, result.u, result.v, result.depth_m, False, "occluded")
        ) for result in results
    ]


def project_lidar_points(points_lidar: Iterable[Iterable[Any]], lidar_to_base: Transform,
                         calibration: CameraCalibration, occlusion: bool = True) -> list[Projection]:
    """Transform LiDAR-frame points through carriage/base, then project."""
    return project_points((lidar_to_base.apply(_point(point)) for point in points_lidar), calibration, occlusion)


def sample_rgb(image: Any, projection: Projection, channel_order: str = "BGR") -> tuple[int, int, int] | None:
    """Sample an image-like array at a projection, returning RGB bytes.

    ``image`` may be a NumPy/OpenCV array or a nested Python sequence.  The
    adapter is kept here so the projection core remains usable without NumPy.
    """
    if not projection.valid or projection.u is None or projection.v is None:
        return None
    try:
        pixel = image[int(round(projection.v))][int(round(projection.u))]
        values = tuple(int(max(0, min(255, value))) for value in pixel[:3])
    except (IndexError, TypeError, ValueError):
        return None
    if len(values) < 3:
        return None
    return values[::-1] if channel_order.upper() == "BGR" else values


def colorize_points(points_lidar: Iterable[Iterable[Any]], image: Any, lidar_to_base: Transform,
                    calibration: CameraCalibration, channel_order: str = "BGR",
                    sampler: Callable[[Any, Projection, str], tuple[int, int, int] | None] = sample_rgb
                    ) -> list[ColoredPoint]:
    """Return XYZ points with RGB only where the camera sees them."""
    points = [_point(point) for point in points_lidar]
    base_points = [lidar_to_base.apply(point) for point in points]
    projections = project_points(base_points, calibration, occlusion=True)
    return [ColoredPoint(*point, sampler(image, projection, channel_order), projection)
            for point, projection in zip(points, projections)]
