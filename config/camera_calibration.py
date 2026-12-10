#!/usr/bin/env python3
"""Calibration and timestamp-association primitives for the fixed PARALLAX camera.

The calibration file intentionally separates measured camera intrinsics from the
fixed camera-to-base extrinsic.  No values in the example configuration should
be treated as measured.  The module has no OpenCV or NumPy dependency so it can
be used by the Pi status service and by offline replay tools alike.
"""
from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Any, Generic, Iterable, TypeVar

try:
    from .frame_transforms import Transform
except ImportError:  # direct execution from the config directory
    from frame_transforms import Transform


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def _vector(values: Iterable[Any], length: int, label: str) -> tuple[float, ...]:
    result = tuple(float(value) for value in values)
    if len(result) != length or not all(_finite(value) for value in result):
        raise ValueError(f"{label} must contain {length} finite numbers")
    return result


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole camera model in pixel units.

    Distortion follows OpenCV's common order ``[k1, k2, p1, p2, k3]``.  Extra
    coefficients are accepted and preserved for fisheye/extended calibration,
    while the dependency-free projector uses the first five.
    """

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...] = ()
    model: str = "plumb_bob"

    def __post_init__(self) -> None:
        if int(self.width) <= 0 or int(self.height) <= 0:
            raise ValueError("image width and height must be positive")
        for label, value in (("fx", self.fx), ("fy", self.fy), ("cx", self.cx), ("cy", self.cy)):
            if not _finite(value):
                raise ValueError(f"{label} must be finite")
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError("fx and fy must be positive")
        if any(not _finite(value) for value in self.distortion):
            raise ValueError("distortion coefficients must be finite")

    @classmethod
    def from_dict(cls, value: dict[str, Any]) -> "CameraIntrinsics":
        return cls(
            width=int(value["width"]), height=int(value["height"]),
            fx=float(value["fx"]), fy=float(value["fy"]),
            cx=float(value["cx"]), cy=float(value["cy"]),
            distortion=tuple(float(item) for item in value.get("distortion", ())),
            model=str(value.get("model", "plumb_bob")),
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "width": int(self.width), "height": int(self.height),
            "fx": float(self.fx), "fy": float(self.fy),
            "cx": float(self.cx), "cy": float(self.cy),
            "distortion": list(self.distortion), "model": self.model,
        }


def _transform_from_dict(value: dict[str, Any] | None) -> Transform:
    value = value or {}
    translation = _vector(value.get("translation_m", (0.0, 0.0, 0.0)), 3, "translation_m")
    rotation = _vector(value.get("rotation_xyzw", (0.0, 0.0, 0.0, 1.0)), 4, "rotation_xyzw")
    return Transform(translation, rotation)


def _transform_to_dict(value: Transform) -> dict[str, list[float]]:
    return {
        "translation_m": [float(item) for item in value.translation],
        "rotation_xyzw": [float(item) for item in value.rotation],
    }


@dataclass(frozen=True)
class CameraCalibration:
    """Measured calibration for a fixed camera.

    ``parent_to_camera`` maps a point expressed in ``parent_frame`` (normally
    ``base_link``) into the camera optical frame.  The transform is independent
    of servo angle because the camera is rigidly mounted to the base.
    """

    intrinsics: CameraIntrinsics
    camera_frame: str = "front_camera_link"
    parent_frame: str = "base_link"
    parent_to_camera: Transform = field(default_factory=Transform)
    sync_tolerance_ms: float = 100.0
    source: str = "uncalibrated"
    checkerboard: dict[str, Any] = field(default_factory=dict)
    lidar_frame: str = "laser"

    def __post_init__(self) -> None:
        if not self.camera_frame or not self.parent_frame:
            raise ValueError("camera_frame and parent_frame are required")
        if not _finite(self.sync_tolerance_ms) or self.sync_tolerance_ms <= 0:
            raise ValueError("sync_tolerance_ms must be positive")

    @property
    def calibrated(self) -> bool:
        return self.source not in {"", "uncalibrated", "placeholder", "checkerboard-intrinsics-only", "placeholder+measured-extrinsics"}

    @classmethod
    def from_dict(cls, value: dict[str, Any]) -> "CameraCalibration":
        intrinsics_value = value.get("intrinsics") or value.get("camera_matrix")
        if not isinstance(intrinsics_value, dict):
            raise ValueError("calibration requires an intrinsics object")
        transform_value = value.get("parent_to_camera") or value.get("extrinsics")
        return cls(
            intrinsics=CameraIntrinsics.from_dict(intrinsics_value),
            camera_frame=str(value.get("camera_frame", "front_camera_link")),
            parent_frame=str(value.get("parent_frame", "base_link")),
            parent_to_camera=_transform_from_dict(transform_value),
            sync_tolerance_ms=float(value.get("sync_tolerance_ms", 100.0)),
            source=str(value.get("source", "uncalibrated")),
            checkerboard=dict(value.get("checkerboard") or {}),
            lidar_frame=str(value.get("lidar_frame", "laser")),
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "version": 1,
            "source": self.source,
            "camera_frame": self.camera_frame,
            "parent_frame": self.parent_frame,
            "lidar_frame": self.lidar_frame,
            "sync_tolerance_ms": float(self.sync_tolerance_ms),
            "intrinsics": self.intrinsics.as_dict(),
            "parent_to_camera": _transform_to_dict(self.parent_to_camera),
            "checkerboard": dict(self.checkerboard),
        }

    @classmethod
    def load(cls, path: str | Path) -> "CameraCalibration":
        with Path(path).open("r", encoding="utf-8") as stream:
            return cls.from_dict(json.load(stream))

    def save(self, path: str | Path) -> None:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        temporary = destination.with_suffix(destination.suffix + ".tmp")
        temporary.write_text(json.dumps(self.as_dict(), indent=2) + "\n", encoding="utf-8")
        temporary.replace(destination)


def load_optional(path: str | Path | None) -> CameraCalibration | None:
    """Load calibration, returning ``None`` for a missing/unset path."""
    if not path:
        return None
    candidate = Path(path).expanduser()
    if not candidate.exists():
        return None
    try:
        return CameraCalibration.load(candidate)
    except (OSError, ValueError, json.JSONDecodeError):
        return None


T = TypeVar("T")


@dataclass(frozen=True)
class TimedSample(Generic[T]):
    timestamp_ns: int
    value: T


class TimestampBuffer(Generic[T]):
    """Bounded timestamp buffer with nearest-neighbour association.

    Camera frames and LiDAR points are associated by capture timestamps, never
    by arrival order.  This keeps network/USB jitter from producing silent RGB
    misalignment.  The buffer is deliberately generic for replay tests.
    """

    def __init__(self, max_samples: int = 120):
        self.max_samples = max(1, int(max_samples))
        self._samples: list[TimedSample[T]] = []

    def add(self, timestamp_ns: int, value: T) -> None:
        sample = TimedSample(int(timestamp_ns), value)
        index = bisect_left([item.timestamp_ns for item in self._samples], sample.timestamp_ns)
        self._samples.insert(index, sample)
        if len(self._samples) > self.max_samples:
            del self._samples[:len(self._samples) - self.max_samples]

    def nearest(self, timestamp_ns: int, tolerance_ns: int) -> TimedSample[T] | None:
        if not self._samples:
            return None
        timestamps = [item.timestamp_ns for item in self._samples]
        index = bisect_left(timestamps, int(timestamp_ns))
        candidates = []
        if index < len(self._samples):
            candidates.append(self._samples[index])
        if index:
            candidates.append(self._samples[index - 1])
        result = min(candidates, key=lambda item: abs(item.timestamp_ns - int(timestamp_ns)))
        return result if abs(result.timestamp_ns - int(timestamp_ns)) <= int(tolerance_ns) else None

    def __len__(self) -> int:
        return len(self._samples)

    def clear(self) -> None:
        self._samples.clear()
