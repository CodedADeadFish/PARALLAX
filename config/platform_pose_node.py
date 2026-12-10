#!/usr/bin/env python3
"""Optional ROS adapter for the shared PARALLAX platform pose contract.

slam_toolbox remains the metric position source.  This node reads its TF
output, publishes a stable pose/trajectory API, and records camera/IMU/servo
health as labeled auxiliary state without fusing an uncalibrated carriage IMU
into the platform pose.
"""
from __future__ import annotations

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from .platform_pose import PlatformPoseEstimator, PoseMeasurement, yaw_from_quaternion
except ImportError:
    from platform_pose import PlatformPoseEstimator, PoseMeasurement, yaw_from_quaternion


def stamp_seconds(stamp, fallback: float) -> float:
    value = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    return value if value > 0.0 else fallback


def yaw_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class PlatformPoseNode(Node):
    def __init__(self):
        super().__init__("parallax_platform_pose")
        self.map_frame = os.environ.get("PARALLAX_MAP_FRAME", "map")
        self.odom_frame = os.environ.get("PARALLAX_ODOM_FRAME", "odom")
        self.base_frame = os.environ.get("PARALLAX_BASE_FRAME", "laser")
        self.max_tf_age_s = max(0.1, float(os.environ.get("PARALLAX_TF_MAX_AGE_S", "0.75")))
        self.estimator = PlatformPoseEstimator(max_age_s=self.max_tf_age_s)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=20.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseStamped, "/parallax/platform_pose", 10)
        self.path_pub = self.create_publisher(Path, "/parallax/trajectory", 2)
        self.status_pub = self.create_publisher(String, "/parallax/localization", 10)
        self.pose_command_sub = self.create_subscription(String, "/parallax/localization_command", self.on_command, 10)
        self.camera_sub = self.create_subscription(String, "/camera/status", self.on_camera_status, 10)
        self.imu_sub = self.create_subscription(Imu, "/teensy/imu", self.on_imu, 20)
        self.servo_sub = self.create_subscription(Float32, "/teensy/servo_pulse", self.on_servo, 20)
        self.timer = self.create_timer(0.1, self.update)
        self.last_transform_source = "unavailable"
        self.last_transform_age_s = None
        self.last_error = ""
        self.get_logger().info(f"Platform pose adapter ready: {self.map_frame}->{self.base_frame}; TF source remains authoritative")

    def on_command(self, message: String) -> None:
        if message.data.strip().upper() == "RESET":
            self.estimator.reset()
            self.last_error = "localization reset"

    def on_camera_status(self, message: String) -> None:
        try:
            value = json.loads(message.data or "{}")
            self.estimator.set_camera_state(value.get("motion_state", "unavailable"),
                                            float(value.get("motion_confidence", 0.0)),
                                            time.time(), bool(value.get("available", False)))
        except (TypeError, ValueError, json.JSONDecodeError):
            self.estimator.set_camera_state("invalid status", 0.0, time.time(), False)

    def on_imu(self, message: Imu) -> None:
        frame_id = message.header.frame_id or "imu_link"
        sensor = frame_id.replace("_imu_link", "")
        orientation = None if message.orientation_covariance[0] < 0 else (
            message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w)
        self.estimator.set_imu_state(
            sensor, frame_id, stamp_seconds(message.header.stamp, time.time()), orientation,
            (message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z),
            (message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z),
            valid=True,
        )

    def on_servo(self, message: Float32) -> None:
        self.estimator.set_servo_state(float(message.data), time.time())

    def lookup_platform_transform(self):
        candidates = [(self.map_frame, self.base_frame, "lidar_slam", 0.9),
                      (self.map_frame, "laser", "lidar_slam", 0.85),
                      (self.odom_frame, self.base_frame, "odom", 0.6),
                      (self.odom_frame, "laser", "odom", 0.55)]
        for parent, child, source, confidence in candidates:
            if child == self.base_frame and parent == self.map_frame and source == "lidar_slam":
                pass
            try:
                transform = self.tf_buffer.lookup_transform(parent, child, Time())
            except TransformException as error:
                self.last_error = str(error)
                continue
            stamp = stamp_seconds(transform.header.stamp, time.time())
            age = max(0.0, time.time() - stamp)
            self.last_transform_source = source
            self.last_transform_age_s = age
            if age > self.max_tf_age_s:
                return None
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            return PoseMeasurement(stamp, translation.x, translation.y,
                                   yaw_from_quaternion((rotation.x, rotation.y, rotation.z, rotation.w)),
                                   source=source, confidence=confidence)
        self.last_transform_source = "unavailable"
        self.last_transform_age_s = None
        return None

    def update(self) -> None:
        measurement = self.lookup_platform_transform()
        now = time.time()
        if measurement is not None:
            self.estimator.update(measurement, now_s=now)
        self.publish(now)

    def publish(self, now: float) -> None:
        status = self.estimator.status(now)
        status.update({"node": "parallax_platform_pose", "map_frame": self.map_frame,
                       "odom_frame": self.odom_frame, "base_frame": self.base_frame,
                       "transform_source": self.last_transform_source,
                       "transform_age_ms": None if self.last_transform_age_s is None else round(self.last_transform_age_s * 1000.0, 1),
                       "error": self.last_error})
        self.status_pub.publish(String(data=json.dumps(status, separators=(",", ":"))))
        pose = status["pose"]
        if not pose["valid"]:
            return
        frame = self.map_frame if pose["source"] == "lidar_slam" else self.odom_frame
        stamp = self.get_clock().now().to_msg()
        message = PoseStamped()
        message.header.stamp = stamp
        message.header.frame_id = frame
        message.pose.position.x = pose["x_m"]
        message.pose.position.y = pose["y_m"]
        qx, qy, qz, qw = yaw_quaternion(pose["heading_rad"])
        message.pose.orientation.x, message.pose.orientation.y = qx, qy
        message.pose.orientation.z, message.pose.orientation.w = qz, qw
        self.pose_pub.publish(message)
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = frame
        for item in status["trajectory"]:
            point = PoseStamped()
            point.header.stamp.sec = int(item["timestamp_s"])
            point.header.stamp.nanosec = int((item["timestamp_s"] % 1.0) * 1e9)
            point.header.frame_id = frame
            point.pose.position.x = item["x_m"]
            point.pose.position.y = item["y_m"]
            qx, qy, qz, qw = yaw_quaternion(item["heading_rad"])
            point.pose.orientation.x, point.pose.orientation.y = qx, qy
            point.pose.orientation.z, point.pose.orientation.w = qz, qw
            path.poses.append(point)
        self.path_pub.publish(path)


def main() -> None:
    rclpy.init()
    node = PlatformPoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
