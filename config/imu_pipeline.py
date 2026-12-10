#!/usr/bin/env python3
"""Hardware-independent IMU records, quaternion math, and replay helpers.

The live ROS bridge can feed these records from a BNO085, BMI160, or a
simulator.  Keeping the math here free of ROS makes it useful for offline
cloud reconstruction and presentation testing on the Mac as well as on the
Pi.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math
from typing import Iterable, Iterator, Optional


@dataclass(frozen=True)
class ImuSample:
    sensor: str
    timestamp_us: int
    sequence: int
    quaternion: tuple[float, float, float, float]  # x, y, z, w
    linear_acceleration: tuple[float, float, float]  # m/s²
    angular_velocity: tuple[float, float, float]  # rad/s
    gravity: tuple[float, float, float] = (0.0, 0.0, 0.0)  # m/s²
    accuracy: int = -1
    calibration: int = -1
    simulated: bool = False

    @property
    def valid(self) -> bool:
        values = (*self.quaternion, *self.linear_acceleration, *self.angular_velocity, *self.gravity)
        return all(math.isfinite(value) for value in values) and quaternion_norm(self.quaternion) > 1e-6


def quaternion_norm(q: tuple[float, float, float, float]) -> float:
    return math.sqrt(sum(value * value for value in q))


def normalize_quaternion(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    norm = quaternion_norm(q)
    if norm <= 1e-9 or not math.isfinite(norm):
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(value / norm for value in q)  # type: ignore[return-value]


def quaternion_conjugate(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    return (-q[0], -q[1], -q[2], q[3])


def quaternion_multiply(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def relative_quaternion(base: tuple[float, float, float, float], carriage: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """Return carriage orientation expressed relative to the base frame."""
    return normalize_quaternion(quaternion_multiply(normalize_quaternion(quaternion_conjugate(base)), normalize_quaternion(carriage)))


def slerp(a: tuple[float, float, float, float], b: tuple[float, float, float, float], fraction: float) -> tuple[float, float, float, float]:
    """Shortest-path quaternion interpolation for timestamp alignment."""
    fraction = max(0.0, min(1.0, fraction))
    qa, qb = normalize_quaternion(a), normalize_quaternion(b)
    dot = sum(x * y for x, y in zip(qa, qb))
    if dot < 0.0:
        qb, dot = tuple(-value for value in qb), -dot
    if dot > 0.9995:
        return normalize_quaternion(tuple(x + fraction * (y - x) for x, y in zip(qa, qb)))
    theta = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta = math.sin(theta)
    first = math.sin((1.0 - fraction) * theta) / sin_theta
    second = math.sin(fraction * theta) / sin_theta
    return normalize_quaternion(tuple(first * x + second * y for x, y in zip(qa, qb)))


def interpolate(samples: list[ImuSample], timestamp_us: int) -> Optional[ImuSample]:
    """Interpolate a sensor stream at a common timestamp, if bracketed."""
    if not samples:
        return None
    ordered = sorted(samples, key=lambda item: item.timestamp_us)
    if timestamp_us < ordered[0].timestamp_us or timestamp_us > ordered[-1].timestamp_us:
        return None
    for left, right in zip(ordered, ordered[1:]):
        if left.timestamp_us <= timestamp_us <= right.timestamp_us:
            span = right.timestamp_us - left.timestamp_us
            fraction = (timestamp_us - left.timestamp_us) / span if span else 0.0
            vector = lambda index: left.linear_acceleration[index] + fraction * (right.linear_acceleration[index] - left.linear_acceleration[index])
            gyro = lambda index: left.angular_velocity[index] + fraction * (right.angular_velocity[index] - left.angular_velocity[index])
            return ImuSample(
                sensor=left.sensor,
                timestamp_us=timestamp_us,
                sequence=left.sequence,
                quaternion=slerp(left.quaternion, right.quaternion, fraction),
                linear_acceleration=tuple(vector(index) for index in range(3)),
                angular_velocity=tuple(gyro(index) for index in range(3)),
                gravity=tuple(left.gravity[index] + fraction * (right.gravity[index] - left.gravity[index]) for index in range(3)),
                accuracy=min(left.accuracy, right.accuracy),
                calibration=min(left.calibration, right.calibration),
                simulated=left.simulated or right.simulated,
            )
    return replace(ordered[-1], timestamp_us=timestamp_us)


def relative_sample(base: ImuSample, carriage: ImuSample) -> ImuSample:
    """Calculate relative orientation while retaining carriage measurements."""
    return replace(carriage, quaternion=relative_quaternion(base.quaternion, carriage.quaternion), sensor="relative_carriage")


def is_stale(sample: Optional[ImuSample], now_us: int, max_age_us: int = 100_000) -> bool:
    return sample is None or now_us - sample.timestamp_us > max_age_us


def parse_bno085_line(line: str, simulated: bool = False) -> Optional[ImuSample]:
    """Parse BNO085 CSV records with optional gravity fields.

    The current format is ``BNO085,sensor,timestamp,sequence,qx,qy,qz,qw,
    ax,ay,az,gx,gy,gz,gravity_x,gravity_y,gravity_z,accuracy,calibration``.
    Older fixtures that
    omit gravity (16 fields total) remain accepted.
    """
    fields = line.strip().split(",")
    if len(fields) < 16 or fields[0] != "BNO085":
        return None
    try:
        sensor, timestamp, sequence = fields[1], int(fields[2]), int(fields[3])
        quaternion = tuple(float(value) for value in fields[4:8])
        acceleration = tuple(float(value) for value in fields[8:11])
        angular_velocity = tuple(float(value) for value in fields[11:14])
        if len(fields) >= 19:
            gravity = tuple(float(value) for value in fields[14:17])
            accuracy, calibration = int(fields[17]), int(fields[18])
        else:
            gravity = (0.0, 0.0, 0.0)
            accuracy, calibration = int(fields[14]), int(fields[15])
    except (TypeError, ValueError):
        return None
    sample = ImuSample(sensor=sensor, timestamp_us=timestamp, sequence=sequence,
                       quaternion=quaternion, linear_acceleration=acceleration,
                       angular_velocity=angular_velocity, gravity=gravity,
                       accuracy=accuracy, calibration=calibration, simulated=simulated)
    return sample if sample.valid else None


def sample_to_json(sample: ImuSample) -> str:
    return json.dumps({
        "sensor": sample.sensor, "timestamp_us": sample.timestamp_us, "sequence": sample.sequence,
        "quaternion": sample.quaternion, "linear_acceleration": sample.linear_acceleration,
        "angular_velocity": sample.angular_velocity, "gravity": sample.gravity, "accuracy": sample.accuracy,
        "calibration": sample.calibration, "simulated": sample.simulated,
    }, separators=(",", ":"))


def simulate_samples(sensor: str = "carriage", rate_hz: int = 100, duration_s: float = 2.0) -> Iterator[ImuSample]:
    """Generate deterministic stationary-plus-tilt records for replay tests."""
    count = max(1, int(rate_hz * duration_s))
    for sequence in range(count):
        timestamp_us = int(sequence * 1_000_000 / rate_hz)
        phase = sequence / max(1, count - 1)
        angle = math.radians(12.0) * math.sin(phase * math.pi * 2.0)
        q = (0.0, math.sin(angle / 2.0), 0.0, math.cos(angle / 2.0))
        yield ImuSample(sensor=sensor, timestamp_us=timestamp_us, sequence=sequence,
                        quaternion=q, linear_acceleration=(0.0, 0.0, 9.80665),
                        angular_velocity=(0.0, math.radians(12.0) * math.cos(phase * math.pi * 2.0), 0.0),
                        gravity=(0.0, 0.0, 9.80665), accuracy=3, calibration=3, simulated=True)


def write_jsonl(samples: Iterable[ImuSample], output) -> int:
    count = 0
    for sample in samples:
        output.write(sample_to_json(sample) + "\n")
        count += 1
    return count
