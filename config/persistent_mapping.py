#!/usr/bin/env python3
"""Bounded persistent point-map helpers for stop-and-scan reconstruction."""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Iterable

try:
    from .frame_transforms import Transform, axis_angle, servo_carriage_transform
except ImportError:
    from frame_transforms import Transform, axis_angle, servo_carriage_transform


@dataclass(frozen=True)
class Pose2D:
    x_m: float = 0.0
    y_m: float = 0.0
    heading_rad: float = 0.0


def platform_transform(pose: Pose2D) -> Transform:
    """Map a base-local point into the global planar frame."""
    return Transform((pose.x_m, pose.y_m, 0.0), axis_angle((0.0, 0.0, 1.0), pose.heading_rad))


def transform_scan_points(points: Iterable[Iterable[float]], pose: Pose2D,
                          carriage_angle_rad: float = 0.0, tilt_axis: str = "y",
                          lidar_in_carriage: Transform | None = None) -> list[tuple[float, float, float]]:
    """Transform LiDAR-frame points into the persistent global frame.

    The camera frame is intentionally absent: it is fixed to the base and does
    not acquire the carriage rotation.  A measured carriage transform can be
    supplied later without changing the pose contract.
    """
    carriage = servo_carriage_transform(carriage_angle_rad, axis=tilt_axis)
    sensor = lidar_in_carriage or Transform()
    world_from_lidar = platform_transform(pose).compose(carriage).compose(sensor)
    return [world_from_lidar.apply(tuple(float(value) for value in point)) for point in points]


class PersistentVoxelMap:
    """Average points into bounded voxels while retaining recent updates."""

    def __init__(self, voxel_size_m: float = 0.05, max_voxels: int = 100_000):
        self.voxel_size_m = max(0.001, float(voxel_size_m))
        self.max_voxels = max(100, int(max_voxels))
        self._voxels: OrderedDict[tuple[int, int, int], list[float | int]] = OrderedDict()
        self.scans = 0
        self.last_timestamp_s: float | None = None
        self.last_session = ""

    def _key(self, point: Iterable[float]) -> tuple[int, int, int]:
        values = tuple(float(value) for value in point)
        return tuple(math.floor(value / self.voxel_size_m) for value in values)

    def add_points(self, points: Iterable[Iterable[float]], timestamp_s: float | None = None,
                   session: str = "") -> int:
        added = 0
        for point in points:
            values = tuple(float(value) for value in point)
            if len(values) != 3 or not all(math.isfinite(value) for value in values):
                continue
            key = self._key(values)
            current = self._voxels.get(key)
            if current is None:
                self._voxels[key] = [values[0], values[1], values[2], 1]
                added += 1
            else:
                count = int(current[3]) + 1
                for index in range(3):
                    current[index] = (float(current[index]) * (count - 1) + values[index]) / count
                current[3] = count
                self._voxels.move_to_end(key)
        while len(self._voxels) > self.max_voxels:
            self._voxels.popitem(last=False)
        self.scans += 1
        self.last_timestamp_s = timestamp_s
        self.last_session = session
        return added

    def add_scan(self, points: Iterable[Iterable[float]], pose: Pose2D,
                 carriage_angle_rad: float = 0.0, tilt_axis: str = "y",
                 lidar_in_carriage: Transform | None = None,
                 timestamp_s: float | None = None, session: str = "") -> int:
        transformed = transform_scan_points(points, pose, carriage_angle_rad, tilt_axis, lidar_in_carriage)
        return self.add_points(transformed, timestamp_s, session)

    def points(self) -> list[tuple[float, float, float]]:
        return [tuple(float(value) for value in values[:3]) for values in self._voxels.values()]

    def __len__(self) -> int:
        return len(self._voxels)

    def clear(self) -> None:
        self._voxels.clear()
        self.scans = 0
        self.last_timestamp_s = None
        self.last_session = ""

    def metadata(self, frame_id: str = "map") -> dict:
        return {"frame_id": frame_id, "point_count": len(self), "scan_count": self.scans,
                "voxel_size_m": self.voxel_size_m, "max_voxels": self.max_voxels,
                "last_timestamp_s": self.last_timestamp_s, "last_session": self.last_session,
                "persistent": True}

    def write_json(self, path: Path, frame_id: str = "map", extra: dict | None = None) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = self.metadata(frame_id)
        if extra:
            payload.update(extra)
        payload["points"] = [[round(value, 5) for value in point] for point in self.points()]
        temporary = path.with_suffix(path.suffix + ".tmp")
        temporary.write_text(json.dumps(payload, separators=(",", ":")) + "\n", encoding="utf-8")
        temporary.replace(path)

    def write_ply(self, path: Path, frame_id: str = "map", extra_comments: Iterable[str] = ()) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        points = self.points()
        with path.open("w", encoding="utf-8") as stream:
            stream.write("ply\nformat ascii 1.0\n")
            stream.write(f"comment frame_id {frame_id}\n")
            for comment in extra_comments:
                stream.write(f"comment {comment}\n")
            stream.write(f"element vertex {len(points)}\n")
            stream.write("property float x\nproperty float y\nproperty float z\nend_header\n")
            for x, y, z in points:
                stream.write(f"{x:.5f} {y:.5f} {z:.5f}\n")

    def load_json(self, path: Path) -> int:
        path = Path(path)
        payload = json.loads(path.read_text(encoding="utf-8"))
        points = payload.get("points", [])
        self.clear()
        self.add_points(points, payload.get("last_timestamp_s"), payload.get("last_session", ""))
        self.scans = int(payload.get("scan_count", self.scans))
        return len(self)
