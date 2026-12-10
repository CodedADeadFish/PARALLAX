#!/usr/bin/env python3
"""Optional Pi Camera 2 publisher for PARALLAX.

The node is deliberately independent from LiDAR and servo processes. It
publishes compressed frames when Picamera2/OpenCV are available and otherwise
stays alive with an explicit ``unavailable`` status. Set CAMERA_ENABLED=1 to
attempt hardware access; the default is disabled.
"""
import json
import os
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

try:
    from .camera_calibration import load_optional
except ImportError:
    from camera_calibration import load_optional

try:
    import cv2
except ImportError:  # Optional on the Pi image
    cv2 = None

try:
    from picamera2 import Picamera2
except ImportError:  # Optional until the camera is installed
    Picamera2 = None


class ParallaxCamera(Node):
    def __init__(self):
        super().__init__("parallax_camera")
        self.image_pub = self.create_publisher(CompressedImage, "/camera/image/compressed", 5)
        self.status_pub = self.create_publisher(String, "/camera/status", 5)
        self.command_sub = self.create_subscription(String, "/camera/command", self.command, 5)
        self.enabled = os.environ.get("CAMERA_ENABLED", "0") == "1"
        self.rate_hz = max(1.0, min(30.0, float(os.environ.get("CAMERA_RATE_HZ", "10"))))
        self.capture_root = Path(os.environ.get("PARALLAX_CAMERA_CAPTURE_DIR", "/workspace/recordings/camera"))
        self.calibration_path = Path(os.environ.get("PARALLAX_CAMERA_CALIBRATION", "/workspace/config/camera_calibration.json")).expanduser()
        self.calibration = load_optional(self.calibration_path)
        self.camera = None
        self.capture_count = 0
        self.last_frame_ns = 0
        self.last_error = ""
        self.timer = self.create_timer(1.0 / self.rate_hz, self.capture)
        self.status_timer = self.create_timer(1.0, self.publish_status)
        if self.enabled:
            self.open_camera()
        self.publish_status()

    def open_camera(self):
        if Picamera2 is None or cv2 is None:
            self.last_error = "Picamera2 and OpenCV are required; camera remains optional"
            return
        try:
            self.camera = Picamera2()
            config = self.camera.create_video_configuration(main={"size": (1280, 720), "format": "RGB888"})
            self.camera.configure(config)
            self.camera.start()
            time.sleep(0.5)
            self.last_error = ""
        except Exception as error:  # Hardware errors must not kill LiDAR
            self.camera = None
            self.last_error = str(error)

    def capture(self):
        if not self.enabled or self.camera is None or cv2 is None:
            return
        try:
            frame = self.camera.capture_array()
            ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
            if not ok:
                raise RuntimeError("JPEG encode failed")
            stamp = self.get_clock().now().to_msg()
            message = CompressedImage()
            message.header.stamp = stamp
            message.header.frame_id = "front_camera_link"
            message.format = "jpeg"
            message.data = encoded.tobytes()
            self.image_pub.publish(message)
            self.capture_count += 1
            self.last_frame_ns = self.get_clock().now().nanoseconds
        except Exception as error:  # Continue reporting status on transient frames
            self.last_error = str(error)

    def command(self, message):
        tokens = message.data.strip().split(maxsplit=1)
        if not tokens or tokens[0].upper() != "CAPTURE":
            return
        if self.camera is None or cv2 is None:
            self.last_error = "capture requested while camera is unavailable"
            return
        name = tokens[1] if len(tokens) > 1 else time.strftime("frame-%Y%m%d-%H%M%S")
        safe = "".join(character if character.isalnum() or character in "-_." else "-" for character in name)
        self.capture_root.mkdir(parents=True, exist_ok=True)
        try:
            frame = self.camera.capture_array()
            output = self.capture_root / f"{safe}.jpg"
            cv2.imwrite(str(output), frame)
            self.last_error = ""
        except Exception as error:
            self.last_error = str(error)

    def publish_status(self):
        self.calibration = load_optional(self.calibration_path)
        now_ns = self.get_clock().now().nanoseconds
        age_ms = None if not self.last_frame_ns else round((now_ns - self.last_frame_ns) / 1_000_000.0, 1)
        payload = {"enabled": self.enabled, "available": self.camera is not None,
                   "frame_id": "front_camera_link", "rate_hz": self.rate_hz,
                   "frames": self.capture_count, "sequence": self.capture_count, "age_ms": age_ms,
                   "timestamp_ns": self.last_frame_ns or None,
                   "stale": age_ms is None or age_ms > 1000.0,
                   "calibration": {
                       "configured": self.calibration is not None,
                       "calibrated": bool(self.calibration and self.calibration.calibrated),
                       "path": str(self.calibration_path),
                       "camera_frame": self.calibration.camera_frame if self.calibration else "front_camera_link",
                       "parent_frame": self.calibration.parent_frame if self.calibration else "base_link",
                       "sync_tolerance_ms": self.calibration.sync_tolerance_ms if self.calibration else 100.0,
                   },
                   "message": self.last_error or "ready"}
        self.status_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))


def main():
    rclpy.init()
    node = ParallaxCamera()
    try:
        rclpy.spin(node)
    finally:
        if node.camera is not None:
            node.camera.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
