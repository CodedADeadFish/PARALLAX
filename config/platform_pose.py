#!/usr/bin/env python3
"""Dependency-free platform pose and sensor-fusion preparation helpers.

The estimator deliberately keeps metric position authoritative from LiDAR/SLAM
while accepting camera, IMU, and servo state as separately labeled auxiliary
measurements.  It is a small, testable contract rather than an EKF: that keeps
uncalibrated carriage IMU data from silently becoming a platform pose.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, asdict
import math
from typing import Any, Iterable


def finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def wrap_angle(angle_rad: float) -> float:
    """Return an angle in [-pi, pi)."""
    return (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(quaternion: Iterable[float]) -> float:
    """Extract planar yaw from an x/y/z/w quaternion."""
    x, y, z, w = (float(value) for value in quaternion)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass(frozen=True)
class PoseMeasurement:
    timestamp_s: float
    x_m: float
    y_m: float
    heading_rad: float
    source: str = "lidar_slam"
    confidence: float = 1.0
    valid: bool = True
    simulated: bool = False
    stale: bool = False

    def usable(self, now_s: float, max_age_s: float) -> bool:
        values_ok = all(finite(value) for value in (self.timestamp_s, self.x_m, self.y_m, self.heading_rad))
        age_ok = 0.0 <= now_s - self.timestamp_s <= max_age_s
        return values_ok and self.valid and not self.stale and age_ok and finite(self.confidence) and self.confidence > 0.0


@dataclass
class PlatformPose:
    timestamp_s: float = 0.0
    x_m: float = 0.0
    y_m: float = 0.0
    heading_rad: float = 0.0
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    yaw_rate_rps: float = 0.0
    state: str = "stationary"
    source: str = "unavailable"
    confidence: float = 0.0
    valid: bool = False
    simulated: bool = False
    stale: bool = True

    @property
    def speed_mps(self) -> float:
        return math.hypot(self.vx_mps, self.vy_mps)

    def as_dict(self, now_s: float | None = None, max_age_s: float = 0.5) -> dict[str, Any]:
        value = asdict(self)
        value["heading_deg"] = math.degrees(self.heading_rad)
        value["speed_mps"] = self.speed_mps
        if now_s is not None:
            value["age_ms"] = max(0.0, (now_s - self.timestamp_s) * 1000.0)
            value["stale"] = value["stale"] or value["age_ms"] > max_age_s * 1000.0
            value["valid"] = value["valid"] and not value["stale"]
        return value


class PlatformPoseEstimator:
    """Small source-aware pose estimator with bounded trajectory history."""

    SOURCE_PRIORITY = {
        "lidar": 3,
        "lidar_slam": 3,
        "odom": 2,
        "camera": 1,
        "camera_vo": 1,
        "imu": 1,
    }

    def __init__(self, max_age_s: float = 0.5, trajectory_limit: int = 5000,
                 stationary_speed_mps: float = 0.03, stationary_yaw_rps: float = 0.05):
        self.max_age_s = max(0.05, float(max_age_s))
        self.stationary_speed_mps = max(0.0, float(stationary_speed_mps))
        self.stationary_yaw_rps = max(0.0, float(stationary_yaw_rps))
        self.pose: PlatformPose | None = None
        self.last_measurement: PoseMeasurement | None = None
        self.trajectory = deque(maxlen=max(10, int(trajectory_limit)))
        self.auxiliary: dict[str, dict[str, Any]] = {}
        self.last_rejection = ""

    def update(self, measurement: PoseMeasurement, now_s: float | None = None) -> bool:
        now = float(measurement.timestamp_s if now_s is None else now_s)
        if not measurement.usable(now, self.max_age_s):
            self.last_rejection = "invalid or stale measurement"
            return False
        current_priority = self.SOURCE_PRIORITY.get(self.pose.source, 0) if self.pose else 0
        incoming_priority = self.SOURCE_PRIORITY.get(measurement.source, 0)
        if self.pose and self.pose.valid and now - self.pose.timestamp_s <= self.max_age_s and incoming_priority < current_priority:
            self.last_rejection = f"lower-priority source than {self.pose.source}"
            return False
        vx = vy = yaw_rate = 0.0
        state = "stationary"
        if self.pose is not None:
            dt = measurement.timestamp_s - self.pose.timestamp_s
            if dt > 1e-6:
                vx = (measurement.x_m - self.pose.x_m) / dt
                vy = (measurement.y_m - self.pose.y_m) / dt
                yaw_rate = wrap_angle(measurement.heading_rad - self.pose.heading_rad) / dt
                if math.hypot(vx, vy) > self.stationary_speed_mps or abs(yaw_rate) > self.stationary_yaw_rps:
                    state = "moving"
        self.pose = PlatformPose(
            timestamp_s=measurement.timestamp_s,
            x_m=float(measurement.x_m),
            y_m=float(measurement.y_m),
            heading_rad=wrap_angle(measurement.heading_rad),
            vx_mps=vx,
            vy_mps=vy,
            yaw_rate_rps=yaw_rate,
            state=state,
            source=measurement.source,
            confidence=max(0.0, min(1.0, float(measurement.confidence))),
            valid=True,
            simulated=bool(measurement.simulated),
            stale=False,
        )
        self.last_measurement = measurement
        self.trajectory.append({"timestamp_s": measurement.timestamp_s, "x_m": self.pose.x_m,
                                "y_m": self.pose.y_m, "heading_rad": self.pose.heading_rad,
                                "source": measurement.source, "confidence": self.pose.confidence,
                                "simulated": self.pose.simulated})
        self.last_rejection = ""
        return True

    def set_camera_state(self, state: str, confidence: float = 0.0,
                         timestamp_s: float | None = None, available: bool = True,
                         simulated: bool = False) -> None:
        self.auxiliary["camera"] = {
            "state": str(state), "confidence": max(0.0, min(1.0, float(confidence))),
            "timestamp_s": timestamp_s, "available": bool(available), "simulated": bool(simulated),
        }

    def set_imu_state(self, sensor: str, frame_id: str, timestamp_s: float,
                      orientation: Iterable[float] | None = None,
                      angular_velocity: Iterable[float] | None = None,
                      linear_acceleration: Iterable[float] | None = None,
                      valid: bool = True, simulated: bool = False) -> None:
        """Store IMU state without fusing carriage orientation into base pose."""
        self.auxiliary[f"imu:{sensor}"] = {
            "sensor": sensor, "frame_id": frame_id, "timestamp_s": timestamp_s,
            "orientation": list(orientation) if orientation is not None else None,
            "angular_velocity": list(angular_velocity) if angular_velocity is not None else None,
            "linear_acceleration": list(linear_acceleration) if linear_acceleration is not None else None,
            "valid": bool(valid), "simulated": bool(simulated),
        }

    def set_servo_state(self, pulse_us: float, timestamp_s: float, angle_rad: float | None = None,
                        valid: bool = True, simulated: bool = False) -> None:
        self.auxiliary["servo"] = {"pulse_us": float(pulse_us), "timestamp_s": timestamp_s,
                                    "angle_rad": angle_rad, "valid": bool(valid),
                                    "simulated": bool(simulated)}

    def status(self, now_s: float | None = None) -> dict[str, Any]:
        now = time_s() if now_s is None else float(now_s)
        if self.pose is None:
            pose = PlatformPose().as_dict(now, self.max_age_s)
        else:
            pose = self.pose.as_dict(now, self.max_age_s)
        return {"pose": pose, "source": pose["source"], "valid": pose["valid"],
                "state": pose["state"], "confidence": pose["confidence"],
                "trajectory_length": len(self.trajectory), "trajectory": list(self.trajectory),
                "sensors": self.auxiliary, "last_rejection": self.last_rejection}

    def reset(self) -> None:
        self.pose = None
        self.last_measurement = None
        self.trajectory.clear()
        self.last_rejection = ""


def time_s() -> float:
    import time
    return time.monotonic()


def pose_from_status(value: dict[str, Any]) -> PoseMeasurement | None:
    """Convert a JSON status payload into a validated pose measurement."""
    pose = value.get("pose", value)
    try:
        return PoseMeasurement(timestamp_s=float(pose["timestamp_s"]), x_m=float(pose["x_m"]),
                               y_m=float(pose["y_m"]), heading_rad=float(pose["heading_rad"]),
                               source=str(pose.get("source", value.get("source", "unknown"))),
                               confidence=float(pose.get("confidence", value.get("confidence", 0.0))),
                               valid=bool(pose.get("valid", value.get("valid", False))),
                               simulated=bool(pose.get("simulated", False)),
                               stale=bool(pose.get("stale", False)))
    except (KeyError, TypeError, ValueError):
        return None
