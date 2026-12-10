#!/usr/bin/env python3
import json
import math
import os
import re
import signal
import struct
import subprocess
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32, String

try:
    from persistent_mapping import PersistentVoxelMap, Pose2D
except ImportError:
    from .persistent_mapping import PersistentVoxelMap, Pose2D


MAX_SWEEP_ANGLE_DEG = 90
DEFAULT_STORAGE_ROOT = Path(os.environ.get("PARALLAX_DATA_ROOT", "/workspace")).resolve()


def configured_storage_roots():
    values = os.environ.get("PARALLAX_ALLOWED_ROOTS", "").split(",")
    roots = [DEFAULT_STORAGE_ROOT, Path("/workspace").resolve(), Path("/workspace/recordings").resolve()]
    roots.extend(Path(value.strip()).expanduser().resolve() for value in values if value.strip())
    unique = []
    for root in roots:
        if root not in unique:
            unique.append(root)
    return unique


def resolve_storage_root(requested):
    candidate = Path(requested).expanduser() if requested else DEFAULT_STORAGE_ROOT
    if not candidate.is_absolute():
        candidate = DEFAULT_STORAGE_ROOT / candidate
    candidate = candidate.resolve()
    if not any(candidate == root or root in candidate.parents for root in configured_storage_roots()):
        allowed = ", ".join(str(root) for root in configured_storage_roots())
        raise ValueError(f"Save root must be inside an allowed Pi path: {allowed}")
    return candidate


def storage_id(root):
    if root == DEFAULT_STORAGE_ROOT:
        return "workspace"
    value = re.sub(r"[^A-Za-z0-9_.-]+", "-", root.name).strip(".-")
    return value or "storage"


class ScanController(Node):
    def __init__(self):
        super().__init__("scan_controller")
        self.command_sub = self.create_subscription(String, "/project/command", self.command, 10)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.localization_sub = self.create_subscription(String, "/parallax/localization", self.on_localization, 10)
        self.pulse_sub = self.create_subscription(Float32, "/teensy/servo_pulse", self.on_pulse, 10)
        self.teensy_command_pub = self.create_publisher(String, "/teensy/command", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "/swept_cloud", 1)
        self.status_pub = self.create_publisher(String, "/project/status", 10)
        self.timer = self.create_timer(1.0, self.publish_status)
        self.processes = []
        self.session = None
        self.mode = "mapping"
        self.sweep_speed = "normal"
        self.sweep_angle_deg = 30
        self.sweep_enable_pending = False
        self.recenter_deadline = 0.0
        self.message = ""
        self.blocked_reason = ""
        self.latest_pulse = 1500.0
        self.live_voxels = {}
        self.live_cloud_path = None
        self.live_cloud_last_write = 0.0
        self.global_map = PersistentVoxelMap(
            voxel_size_m=float(os.environ.get("PARALLAX_GLOBAL_VOXEL_SIZE", "0.05")),
            max_voxels=int(os.environ.get("PARALLAX_GLOBAL_MAX_VOXELS", "100000")),
        )
        self.global_map_path = None
        self.global_cloud_path = None
        self.global_cloud_last_write = 0.0
        self.latest_localization = None
        self.locked_pose = None
        self.storage_root = DEFAULT_STORAGE_ROOT
        self.maps_dir = self.storage_root / "maps"
        self.bags_dir = self.storage_root / "bags"
        self.logs_dir = self.storage_root / "logs"
        self.state = "idle"
        self.publish_status()

    def publish_status(self):
        self.publish_sweep_enable()
        self.finish_recenter_if_due()
        payload = {
            "state": self.state,
            "session": self.session or "",
            "mode": self.mode,
            "sweep_speed": self.sweep_speed,
            "sweep_angle_deg": self.sweep_angle_deg,
            "storage_root": str(self.storage_root),
            "storage_id": storage_id(self.storage_root),
            "maps_dir": str(self.maps_dir),
            "bags_dir": str(self.bags_dir),
            "logs_dir": str(self.logs_dir),
        }
        if self.mode == "sweep" and self.session:
            payload["cloud_points"] = len(self.global_map) if self.locked_pose is not None else len(self.live_voxels)
            payload["global_points"] = len(self.global_map)
            payload["platform_pose_valid"] = bool(self.latest_localization and self.latest_localization.get("valid") and not self.latest_localization.get("stale"))
            payload["localization_source"] = (self.latest_localization or {}).get("source", "unavailable")
            prefix = "" if self.storage_root == DEFAULT_STORAGE_ROOT else f"/storage/{storage_id(self.storage_root)}"
            payload["cloud_url"] = f"{prefix}/maps/{self.session}-live.json"
        if self.message:
            payload["message"] = self.message
            self.message = ""
        if self.state == "blocked" and self.blocked_reason:
            payload["blocked_reason"] = self.blocked_reason
        self.status_pub.publish(String(data=json.dumps(payload)))

    def command(self, message):
        tokens = message.data.strip().split()
        action = tokens[0].upper() if tokens else ""
        if action == "START":
            self.start(tokens[1] if len(tokens) > 1 else "mac-session", "mapping", tokens[2] if len(tokens) > 2 else None)
        elif action == "START_SWEEP":
            self.sweep_speed = self.normalize_speed(tokens[2] if len(tokens) > 2 else self.sweep_speed)
            self.sweep_angle_deg = self.normalize_angle(tokens[3] if len(tokens) > 3 else self.sweep_angle_deg)
            self.start(tokens[1] if len(tokens) > 1 else "mac-sweep", "sweep", tokens[4] if len(tokens) > 4 else None)
        elif action == "SWEEP_SPEED" and len(tokens) > 1:
            self.sweep_speed = self.normalize_speed(tokens[1])
            if self.mode == "sweep" and self.processes and self.sweep_speed:
                self.teensy_command_pub.publish(String(data=f"SWEEP SPEED {self.sweep_speed.upper()}"))
        elif action == "SWEEP_ANGLE" and len(tokens) > 1:
            self.sweep_angle_deg = self.normalize_angle(tokens[1])
            if self.mode == "sweep" and self.processes:
                self.teensy_command_pub.publish(String(data=f"SWEEP ANGLE {self.sweep_angle_deg}"))
        elif action == "STOP":
            self.stop()
        elif action == "RECENTER":
            self.recenter()
        elif action == "STATUS":
            self.publish_status()

    @staticmethod
    def normalize_speed(value):
        value = value.lower()
        return value if value in {"precision", "fine", "slow", "normal", "fast"} else "normal"

    @staticmethod
    def normalize_angle(value):
        try:
            return max(1, min(MAX_SWEEP_ANGLE_DEG, math.floor(float(value) + 0.5)))
        except (TypeError, ValueError):
            return 30

    def on_pulse(self, message):
        self.latest_pulse = float(message.data)

    def on_localization(self, message):
        try:
            value = json.loads(message.data or "{}")
            pose = value.get("pose", {})
            if pose.get("valid") and not pose.get("stale"):
                self.latest_localization = pose
            else:
                self.latest_localization = None
        except (TypeError, ValueError, json.JSONDecodeError):
            self.latest_localization = None

    @staticmethod
    def angle_for_pulse(pulse):
        center = 1500.0
        if pulse <= center:
            fraction = (pulse - center) / (center - 500.0)
            return math.radians(fraction * -MAX_SWEEP_ANGLE_DEG)
        fraction = (pulse - center) / (2500.0 - center)
        return math.radians(fraction * MAX_SWEEP_ANGLE_DEG)

    def on_scan(self, scan):
        if self.mode != "sweep" or self.state != "sweeping":
            return
        tilt = self.angle_for_pulse(self.latest_pulse)
        cos_tilt = math.cos(tilt)
        sin_tilt = math.sin(tilt)
        scan_points = []
        for index, range_m in enumerate(scan.ranges[::2]):
            if not math.isfinite(range_m) or range_m < scan.range_min or range_m > scan.range_max:
                continue
            scan_index = index * 2
            scan_angle = scan.angle_min + scan_index * scan.angle_increment
            x = range_m * math.cos(scan_angle)
            y = range_m * math.sin(scan_angle)
            # Tilt axis is Y, matching the offline swept_cloud reconstruction.
            point = (cos_tilt * x, y, sin_tilt * x)
            scan_points.append(point)
            key = tuple(round(value / 0.05) for value in point)
            self.live_voxels[key] = point
        if self.locked_pose is None and self.latest_localization:
            self.locked_pose = Pose2D(float(self.latest_localization.get("x_m", 0.0)),
                                      float(self.latest_localization.get("y_m", 0.0)),
                                      float(self.latest_localization.get("heading_rad", 0.0)))
        if self.locked_pose is not None and scan_points:
            timestamp_s = self.get_clock().now().nanoseconds / 1_000_000_000.0
            self.global_map.add_scan(scan_points, self.locked_pose, timestamp_s=timestamp_s, session=self.session)
        while len(self.live_voxels) > 20000:
            self.live_voxels.pop(next(iter(self.live_voxels)))
        now = time.monotonic()
        if now - self.live_cloud_last_write >= 0.5:
            self.write_live_cloud()
            self.publish_cloud()
            self.live_cloud_last_write = now
            self.write_global_map()
            self.global_cloud_last_write = now

    def write_live_cloud(self):
        if self.live_cloud_path is None:
            return
        self.live_cloud_path.parent.mkdir(parents=True, exist_ok=True)
        source_points = self.global_map.points() if self.locked_pose is not None else list(self.live_voxels.values())
        points = [[round(value, 4) for value in point] for point in source_points]
        payload = {"session": self.session or "", "point_count": len(points), "provisional": True,
                   "persistent": self.locked_pose is not None, "frame_id": "map" if self.locked_pose is not None else "laser", "points": points}
        temporary = self.live_cloud_path.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(payload, separators=(",", ":")) + "\n", encoding="utf-8")
        temporary.replace(self.live_cloud_path)

    def publish_cloud(self):
        points = self.global_map.points() if self.locked_pose is not None else list(self.live_voxels.values())
        message = PointCloud2()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map" if self.locked_pose is not None else "laser"
        message.height = 1
        message.width = len(points)
        message.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 12
        message.row_step = message.point_step * message.width
        message.is_dense = True
        message.data = b"".join(struct.pack("<fff", *point) for point in points)
        self.cloud_pub.publish(message)

    def write_global_map(self):
        if self.global_map_path is None or self.locked_pose is None or not len(self.global_map):
            return
        self.global_map.write_json(self.global_map_path, frame_id="map", extra={"session": self.session or ""})

    def start(self, requested, mode, requested_root=None):
        if self.processes:
            self.message = "A scan is already running; stop it before starting another scan or sweep."
            self.publish_status()
            self.get_logger().warning(self.message)
            return
        if mode == "sweep" and os.environ.get("SERVO_COMMANDS", "0") != "1":
            self.state = "blocked"
            self.blocked_reason = "Sweep blocked: enable SERVO_COMMANDS=1 only after the external servo supply and clearance are confirmed."
            self.publish_status()
            self.get_logger().warning("Stationary sweep blocked: SERVO_COMMANDS is not enabled after hardware review")
            return
        try:
            run_root = resolve_storage_root(requested_root)
            run_root.mkdir(parents=True, exist_ok=True)
            maps_dir = run_root / "maps"
            bags_dir = run_root / "bags"
            logs_dir = run_root / "logs"
            maps_dir.mkdir(parents=True, exist_ok=True)
            bags_dir.mkdir(parents=True, exist_ok=True)
            logs_dir.mkdir(parents=True, exist_ok=True)
        except (OSError, ValueError) as error:
            self.state = "blocked"
            self.blocked_reason = f"Storage unavailable: {error}"
            self.publish_status()
            self.get_logger().warning(self.blocked_reason)
            return
        name = re.sub(r"[^A-Za-z0-9_.-]+", "-", requested).strip(".-") or "mac-session"
        self.session = name
        self.mode = mode
        self.storage_root = run_root
        self.maps_dir = maps_dir
        self.bags_dir = bags_dir
        self.logs_dir = logs_dir
        self.blocked_reason = ""
        if mode == "sweep":
            self.live_voxels.clear()
            self.live_cloud_path = self.maps_dir / f"{name}-live.json"
            self.live_cloud_path.unlink(missing_ok=True)
            self.live_cloud_last_write = 0.0
            self.global_map.clear()
            self.global_map_path = self.maps_dir / "parallax-global.json"
            self.global_cloud_path = self.maps_dir / f"{name}-global.ply"
            if self.global_map_path.exists():
                try:
                    self.global_map.load_json(self.global_map_path)
                except (OSError, ValueError, json.JSONDecodeError) as error:
                    self.get_logger().warning(f"Persistent global map could not be loaded: {error}")
            self.global_cloud_last_write = 0.0
            self.locked_pose = None
        self.state = "starting"
        self.publish_status()
        lidar = ["ros2", "run", "rplidar_ros", "rplidar_composition", "--ros-args", "-p", "serial_port:=/dev/lidar", "-p", "serial_baudrate:=115200", "-p", "frame_id:=laser", "-p", "angle_compensate:=true"]
        bag_topics = ["/scan", "/teensy/imu", "/teensy/imu_health", "/teensy/servo_pulse", "/teensy/status", "/camera/image/compressed", "/camera/status"]
        if mode == "sweep":
            bag_topics.append("/swept_cloud")
        bag = ["ros2", "bag", "record", "-s", "mcap", "-o", str(self.bags_dir / name), *bag_topics]
        commands = [lidar, bag] if mode == "sweep" else [
            lidar,
            ["ros2", "run", "tf2_ros", "static_transform_publisher", "0", "0", "0", "0", "0", "0", "odom", "laser"],
            ["ros2", "launch", "slam_toolbox", "online_async_launch.py", "slam_params_file:=/workspace/config/slam_toolbox.yaml"],
            ["ros2", "bag", "record", "-s", "mcap", "-o", str(self.bags_dir / name), "/scan", "/teensy/imu", "/teensy/imu_health", "/teensy/servo_pulse", "/teensy/status", "/camera/image/compressed", "/camera/status", "/tf", "/tf_static"],
        ]
        logs = self.logs_dir
        for index, command in enumerate(commands):
            log = (logs / f"{name}-{index}.log").open("w")
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.processes.append((process, log))
        self.state = "scanning"
        if mode == "sweep":
            self.state = "sweeping"
            self.sweep_enable_pending = True
        self.publish_status()

    def publish_sweep_enable(self):
        if self.sweep_enable_pending and self.processes:
            self.teensy_command_pub.publish(String(data=f"SWEEP ANGLE {self.sweep_angle_deg}"))
            self.teensy_command_pub.publish(String(data=f"SWEEP SPEED {self.sweep_speed.upper()}"))
            self.teensy_command_pub.publish(String(data="SWEEP ON"))
            self.sweep_enable_pending = False

    def recenter(self):
        """Move the servo to its level/center position, then release it."""
        if self.processes or self.state not in {"idle", "blocked"}:
            self.get_logger().warning("Servo recenter rejected while a scan or another action is active")
            return
        if os.environ.get("SERVO_COMMANDS", "0") != "1":
            self.state = "blocked"
            self.blocked_reason = "Recenter blocked: enable SERVO_COMMANDS=1 only after the external servo supply and clearance are confirmed."
            self.publish_status()
            self.get_logger().warning("Servo recenter blocked: SERVO_COMMANDS is not enabled after hardware review")
            return
        self.recenter_deadline = time.monotonic() + 1.5
        self.state = "recentering"
        self.teensy_command_pub.publish(String(data="CENTER"))
        self.publish_status()

    def finish_recenter_if_due(self):
        if self.recenter_deadline and time.monotonic() >= self.recenter_deadline:
            self.teensy_command_pub.publish(String(data="DISABLE"))
            self.recenter_deadline = 0.0
            self.state = "idle"

    def build_swept_cloud(self):
        if self.mode != "sweep" or not self.session:
            return
        output = str(self.maps_dir / f"{self.session}-swept.ply")
        try:
            result = subprocess.run(
                ["python3", "/workspace/config/swept_cloud.py", str(self.bags_dir / self.session), "--output", output],
                timeout=120, check=False, capture_output=True, text=True,
            )
            if result.returncode != 0:
                self.get_logger().warning(f"Swept cloud build failed: {result.stderr[-500:]}")
            else:
                self.get_logger().info(f"Swept cloud written to {output}")
        except (subprocess.TimeoutExpired, OSError) as error:
            self.get_logger().warning(f"Swept cloud build skipped: {error}")

    def stop(self):
        if self.recenter_deadline:
            self.teensy_command_pub.publish(String(data="DISABLE"))
            self.recenter_deadline = 0.0
            self.state = "idle"
            self.publish_status()
            return
        if not self.processes:
            return
        self.state = "stopping"
        self.publish_status()
        if self.mode == "sweep":
            self.teensy_command_pub.publish(String(data="SWEEP OFF"))
            self.write_live_cloud()
            self.publish_cloud()
            self.write_global_map()
            if self.global_cloud_path is not None and self.locked_pose is not None and len(self.global_map):
                self.global_map.write_ply(self.global_cloud_path, frame_id="map", extra_comments=(f"session {self.session}", "stop-and-scan persistent map"))
                self.global_map.write_json(self.maps_dir / f"{self.session}-global.json", frame_id="map", extra={"session": self.session or ""})
        if self.session:
            # Saving is best-effort: a scan may have ended before SLAM emitted a
            # map, and a failed save must never take down the command node.
            save_steps = [] if self.mode == "sweep" else [
                (["python3", "/workspace/config/save_map.py", str(self.maps_dir / self.session)], 15),
                (["ros2", "service", "call", "/slam_toolbox/serialize_map", "slam_toolbox/srv/SerializePoseGraph", f"{{filename: {self.maps_dir / self.session}}}"], 5),
            ]
            for command, timeout in save_steps:
                try:
                    subprocess.run(command, timeout=timeout, check=False,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
                except (subprocess.TimeoutExpired, OSError) as error:
                    self.get_logger().warning(f"Best-effort save step skipped: {error}")
        for process, log in self.processes:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            log.close()
        self.processes = []
        self.build_swept_cloud()
        self.sweep_enable_pending = False
        self.state = "idle"
        self.publish_status()


def main():
    rclpy.init()
    node = ScanController()
    try:
        rclpy.spin(node)
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
