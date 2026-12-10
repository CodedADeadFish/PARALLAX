#!/usr/bin/env python3
"""Bridge the Teensy's timestamped serial telemetry into ROS 2 topics.

The bridge is deliberately read-mostly. Servo motion commands are rejected
unless SERVO_COMMANDS=1 is explicitly set in the environment, so a software
restart cannot unexpectedly energize a mechanically connected servo.
"""
import math
import json
import os
import threading
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, String


DEVICE = os.environ.get("TEENSY_DEVICE", "/dev/teensy")
SERVO_COMMANDS = os.environ.get("SERVO_COMMANDS", "0") == "1"
MAX_SWEEP_ANGLE_DEG = 90
ACCEL_LSB_PER_G = float(os.environ.get("IMU_ACCEL_LSB_PER_G", "16384"))
GYRO_LSB_PER_DPS = float(os.environ.get("IMU_GYRO_LSB_PER_DPS", "131.2"))


class TeensyBridge(Node):
    def __init__(self):
        super().__init__("teensy_bridge")
        self.imu_pub = self.create_publisher(Imu, "/teensy/imu", 20)
        self.imu_health_pub = self.create_publisher(String, "/teensy/imu_health", 10)
        self.servo_pub = self.create_publisher(Float32, "/teensy/servo_pulse", 20)
        self.status_pub = self.create_publisher(String, "/teensy/status", 10)
        self.command_sub = self.create_subscription(String, "/teensy/command", self.command, 10)
        self.stream = None
        self.lock = threading.Lock()
        self.teensy_epoch_ns = None
        self.teensy_wraps = 0
        self.last_teensy_stamp_us = None
        self.imu_state = {}
        self.health_timer = self.create_timer(1.0, self.publish_imu_health)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.get_logger().info(f"Reading Teensy telemetry from {DEVICE}; servo commands {'enabled' if SERVO_COMMANDS else 'disabled'}")

    def command(self, message):
        value = message.data.strip().upper()
        allowed = {"STATUS", "DIAG", "I2C_SCAN", "SWEEP OFF", "DISABLE", "IMU RATE 100", "IMU RATE 200"}
        speed_command = value.startswith("SWEEP SPEED ")
        angle_command = value.startswith("SWEEP ANGLE ")
        normalized_angle = None
        valid_speed = value in {
            "SWEEP SPEED PRECISION", "SWEEP SPEED FINE", "SWEEP SPEED SLOW",
            "SWEEP SPEED NORMAL", "SWEEP SPEED FAST",
        }
        valid_angle = False
        if angle_command:
            try:
                requested_angle = float(value.split()[-1])
                valid_angle = math.isfinite(requested_angle) and 1 <= requested_angle <= MAX_SWEEP_ANGLE_DEG
                if valid_angle:
                    normalized_angle = max(1, min(MAX_SWEEP_ANGLE_DEG, math.floor(requested_angle + 0.5)))
            except (ValueError, IndexError):
                valid_angle = False
        if angle_command and valid_angle:
            value = f"SWEEP ANGLE {normalized_angle}"
        motion_command = value in {"CENTER", "SWEEP ON"} or value.startswith("PULSE ") or speed_command or angle_command
        if motion_command:
            if not SERVO_COMMANDS:
                self.status_pub.publish(String(data="servo command rejected: set SERVO_COMMANDS=1 after hardware review"))
                return
            if speed_command and not valid_speed:
                self.status_pub.publish(String(data=f"unsupported sweep speed: {value}"))
                return
            if angle_command and not valid_angle:
                self.status_pub.publish(String(data=f"unsupported sweep angle: use an integer from 1 to {MAX_SWEEP_ANGLE_DEG} degrees"))
                return
            allowed.add(value)
        if value not in allowed:
            self.status_pub.publish(String(data=f"unsupported or blocked Teensy command: {value}"))
            return
        with self.lock:
            if self.stream:
                try:
                    self.stream.write((value + "\n").encode())
                    self.stream.flush()
                except OSError as error:
                    self.status_pub.publish(String(data=f"teensy write failed: {error}; restart the control plane after reconnecting the USB device"))
                    self.get_logger().warning(f"Teensy write failed: {error}")
                    try:
                        self.stream.close()
                    except OSError:
                        pass

    def read_loop(self):
        while rclpy.ok():
            try:
                # Open bidirectionally: telemetry is read here, while the ROS
                # command callback writes STATUS/DIAG/I2C_SCAN requests back.
                with open(DEVICE, "r+b", buffering=0) as stream:
                    self.configure_serial(stream)
                    with self.lock:
                        self.stream = stream
                    buffer = b""
                    while rclpy.ok():
                        chunk = stream.read(256)
                        if not chunk:
                            time.sleep(0.05)
                            continue
                        buffer += chunk
                        while b"\n" in buffer:
                            raw, buffer = buffer.split(b"\n", 1)
                            self.parse(raw.decode(errors="replace").strip())
            except (FileNotFoundError, OSError) as error:
                self.get_logger().warning(f"Teensy unavailable: {error}")
                time.sleep(1.0)
            finally:
                with self.lock:
                    self.stream = None

    @staticmethod
    def configure_serial(stream):
        """Put the USB serial endpoint in raw 115200-baud mode.

        Teensy USB CDC does not depend on the baud value, but configuring the
        host endpoint prevents canonical/echo settings from swallowing command
        newlines or delaying telemetry when another process has touched the
        device.
        """
        fd = stream.fileno()
        if not os.isatty(fd):
            return
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

    def parse(self, line):
        parts = line.split(",")
        if not parts or not parts[0]:
            return
        if parts[0] == "IMU" and len(parts) >= 8:
            try:
                if len(parts) >= 9:
                    sensor_name, stamp_field, values = parts[1], parts[2], parts[3:9]
                else:  # Legacy single-IMU format: IMU,<timestamp>,...
                    sensor_name, stamp_field, values = "carriage", parts[1], parts[2:8]
                stamp_us = int(stamp_field)
                ax, ay, az, gx, gy, gz = (int(value) for value in values)
            except ValueError:
                return
            message = Imu()
            message.header.stamp = self.ros_stamp_from_teensy(stamp_us)
            message.header.frame_id = f"{sensor_name}_imu_link"
            message.linear_acceleration.x = ax / ACCEL_LSB_PER_G * 9.80665
            message.linear_acceleration.y = ay / ACCEL_LSB_PER_G * 9.80665
            message.linear_acceleration.z = az / ACCEL_LSB_PER_G * 9.80665
            scale = math.pi / 180.0 / GYRO_LSB_PER_DPS
            message.angular_velocity.x = gx * scale
            message.angular_velocity.y = gy * scale
            message.angular_velocity.z = gz * scale
            message.orientation_covariance[0] = -1.0
            message.linear_acceleration_covariance[0] = -1.0
            message.angular_velocity_covariance[0] = -1.0
            self.publish_imu(sensor_name, stamp_us, None, message)
            return
        if parts[0] == "BNO085" and len(parts) >= 16:
            try:
                sensor_name = parts[1]
                stamp_us = int(parts[2])
                sequence = int(parts[3])
                qx, qy, qz, qw = (float(value) for value in parts[4:8])
                ax, ay, az = (float(value) for value in parts[8:11])
                gx, gy, gz = (float(value) for value in parts[11:14])
                if len(parts) >= 19:
                    gravity = tuple(float(value) for value in parts[14:17])
                    accuracy, calibration = int(parts[17]), int(parts[18])
                else:
                    gravity = (0.0, 0.0, 0.0)
                    accuracy, calibration = int(parts[14]), int(parts[15])
            except (TypeError, ValueError):
                return
            message = Imu()
            message.header.stamp = self.ros_stamp_from_teensy(stamp_us)
            message.header.frame_id = f"{sensor_name}_imu_link"
            message.orientation.x, message.orientation.y = qx, qy
            message.orientation.z, message.orientation.w = qz, qw
            message.linear_acceleration.x, message.linear_acceleration.y = ax, ay
            message.linear_acceleration.z = az
            message.angular_velocity.x, message.angular_velocity.y = gx, gy
            message.angular_velocity.z = gz
            # BNO085 supplies a game-rotation quaternion; its accuracy and
            # calibration are retained in the health topic rather than
            # discarded by the sensor_msgs/Imu transport.
            message.orientation_covariance[0] = max(0.0001, 1.0 / max(1, accuracy + 1))
            message.linear_acceleration_covariance[0] = max(0.0001, 1.0 / max(1, calibration + 1))
            message.angular_velocity_covariance[0] = max(0.0001, 1.0 / max(1, calibration + 1))
            self.publish_imu(sensor_name, stamp_us, sequence, message, accuracy=accuracy, calibration=calibration, gravity=gravity)
            return
        if parts[0] == "SERVO" and len(parts) >= 4:
            try:
                self.servo_pub.publish(Float32(data=float(parts[2])))
            except ValueError:
                pass
            return
        if parts[0] in {"READY", "STATUS", "SERVO_SPEED", "SERVO_SPEED_ERROR", "SERVO_ANGLE", "SERVO_ANGLE_ERROR", "SERVO_CENTERING", "SERVO_CENTERED", "IMU_ERR", "IMU_DIAG", "IMU_FORMAT", "IMU_PROBE", "IMU_UNSUPPORTED", "IMU_RECOVERED", "IMU_RATE", "IMU_RATE_ERROR", "BNO085_START", "BNO085_UNAVAILABLE", "BNO085_RECOVERED", "BNO085_ERR", "I2C_SCAN_BEGIN", "I2C_SCAN_END"}:
            self.status_pub.publish(String(data=line))

    def publish_imu(self, sensor_name, stamp_us, sequence, message, accuracy=None, calibration=None, gravity=None):
        self.imu_pub.publish(message)
        now_ns = self.get_clock().now().nanoseconds
        state = self.imu_state.setdefault(sensor_name, {})
        state.update({"sensor": sensor_name, "sequence": sequence, "teensy_timestamp_us": stamp_us,
                      "last_ros_time_ns": now_ns, "accuracy": accuracy, "calibration": calibration,
                      "gravity": gravity, "frame_id": message.header.frame_id})

    def publish_imu_health(self):
        now_ns = self.get_clock().now().nanoseconds
        payload = {}
        for name, state in self.imu_state.items():
            age_ms = (now_ns - state.get("last_ros_time_ns", now_ns)) / 1_000_000.0
            payload[name] = {**state, "age_ms": round(max(0.0, age_ms), 1), "stale": age_ms > 250.0}
        self.imu_health_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))

    def ros_stamp_from_teensy(self, stamp_us):
        """Map the shared Teensy micros clock into the ROS clock domain.

        The first sample establishes the offset. A Teensy reset rebases the
        mapping; the normal 32-bit micros rollover is extended instead.
        """
        now_ns = self.get_clock().now().nanoseconds
        if self.last_teensy_stamp_us is not None and stamp_us < self.last_teensy_stamp_us:
            delta = self.last_teensy_stamp_us - stamp_us
            if delta > 1_000_000:
                if self.last_teensy_stamp_us > 3_000_000_000 and stamp_us < 1_000_000_000:
                    self.teensy_wraps += 1
                else:
                    self.teensy_wraps = 0
                    self.teensy_epoch_ns = None
        self.last_teensy_stamp_us = stamp_us
        extended_us = stamp_us + self.teensy_wraps * (1 << 32)
        if self.teensy_epoch_ns is None:
            self.teensy_epoch_ns = now_ns - extended_us * 1000
        stamp_ns = max(0, self.teensy_epoch_ns + extended_us * 1000)
        stamp = self.get_clock().now().to_msg()
        stamp.sec = stamp_ns // 1_000_000_000
        stamp.nanosec = stamp_ns % 1_000_000_000
        return stamp


def main():
    rclpy.init()
    node = TeensyBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
