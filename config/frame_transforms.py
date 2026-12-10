#!/usr/bin/env python3
"""Small dependency-free SE(3) helpers for PARALLAX frame validation."""
from __future__ import annotations

from dataclasses import dataclass
import math

try:
    from .imu_pipeline import normalize_quaternion, quaternion_conjugate, quaternion_multiply
except ImportError:  # direct execution from the config directory
    from imu_pipeline import normalize_quaternion, quaternion_conjugate, quaternion_multiply


def rotate_vector(q, vector):
    q = normalize_quaternion(q)
    pure = (vector[0], vector[1], vector[2], 0.0)
    rotated = quaternion_multiply(quaternion_multiply(q, pure), quaternion_conjugate(q))
    return rotated[:3]


@dataclass(frozen=True)
class Transform:
    """Rigid transform from a parent frame into a child frame."""

    translation: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)

    def apply(self, point):
        rotated = rotate_vector(self.rotation, point)
        return tuple(rotated[index] + self.translation[index] for index in range(3))

    def inverse(self):
        inverse_rotation = normalize_quaternion(quaternion_conjugate(self.rotation))
        inverse_translation = rotate_vector(inverse_rotation, tuple(-value for value in self.translation))
        return Transform(inverse_translation, inverse_rotation)

    def compose(self, child):
        """Return this(parent->mid) composed with child(mid->child)."""
        rotation = normalize_quaternion(quaternion_multiply(self.rotation, child.rotation))
        return Transform(self.apply(child.translation), rotation)


def axis_angle(axis, angle_rad):
    length = math.sqrt(sum(value * value for value in axis))
    if length <= 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    half = angle_rad / 2.0
    scale = math.sin(half) / length
    return (axis[0] * scale, axis[1] * scale, axis[2] * scale, math.cos(half))


def servo_carriage_transform(angle_rad, axis="y", offset=(0.0, 0.0, 0.0)):
    """Build a carriage transform; camera/base transforms remain unchanged."""
    vectors = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}
    if axis not in vectors:
        raise ValueError("axis must be x, y, or z")
    return Transform(tuple(offset), axis_angle(vectors[axis], angle_rad))
