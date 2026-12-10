#!/usr/bin/env python3
"""Reconstruct a provisional stationary 3D cloud from one MCAP sweep.

The LiDAR remains a 2D scanner. Each LaserScan is lifted into 3D using the
nearest timestamped commanded servo pulse. This is intentionally an offline
bench tool: it does not compensate for platform motion and its pulse-to-angle
calibration must be measured before treating the output as metrically exact.
"""
import argparse
import bisect
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

try:
    from config.camera_calibration import CameraCalibration
    from config.frame_transforms import Transform
    from config.lidar_camera_projection import colorize_points
except ImportError:  # allow the existing ROS container invocation to resolve from /workspace
    try:
        from camera_calibration import CameraCalibration
        from frame_transforms import Transform
        from lidar_camera_projection import colorize_points
    except ImportError:
        CameraCalibration = None
        Transform = None
        colorize_points = None


def angle_for_pulse(pulse, args):
    if pulse <= args.center_pulse:
        span = args.center_pulse - args.min_pulse
        fraction = 0.0 if span == 0 else (pulse - args.center_pulse) / span
        return math.radians(args.center_angle_deg + fraction * (args.min_angle_deg - args.center_angle_deg))
    span = args.max_pulse - args.center_pulse
    fraction = 0.0 if span == 0 else (pulse - args.center_pulse) / span
    return math.radians(args.center_angle_deg + fraction * (args.max_angle_deg - args.center_angle_deg))


def nearest_pulse(pulses, timestamps, timestamp, max_gap_ns):
    if not timestamps:
        return None
    index = bisect.bisect_left(timestamps, timestamp)
    candidates = []
    if index < len(timestamps):
        candidates.append(index)
    if index:
        candidates.append(index - 1)
    nearest = min(candidates, key=lambda item: abs(timestamps[item] - timestamp))
    if abs(timestamps[nearest] - timestamp) > max_gap_ns:
        return None
    return pulses[nearest]


def lift_point(range_m, scan_angle, tilt_angle, axis):
    x = range_m * math.cos(scan_angle)
    y = range_m * math.sin(scan_angle)
    c = math.cos(tilt_angle)
    s = math.sin(tilt_angle)
    if axis == "x":
        return x, c * y, s * y
    return c * x, y, s * x


def read_messages(bag_path):
    scan_type = get_message("sensor_msgs/msg/LaserScan")
    pulse_type = get_message("std_msgs/msg/Float32")
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    scans, pulses = [], []
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic == "/scan":
            scans.append((timestamp, deserialize_message(data, scan_type)))
        elif topic == "/teensy/servo_pulse":
            pulses.append((timestamp, deserialize_message(data, pulse_type).data))
    pulses.sort(key=lambda item: item[0])
    return scans, pulses


def write_cloud(output, points, metadata, colored_points=None):
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write("comment provisional stationary swept cloud\n")
        stream.write(f"comment source_bag {metadata['source_bag']}\n")
        stream.write(f"element vertex {len(points)}\n")
        if colored_points is None:
            stream.write("property float x\nproperty float y\nproperty float z\nend_header\n")
            for x, y, z in points:
                stream.write(f"{x:.5f} {y:.5f} {z:.5f}\n")
            return
    # ``color_valid`` distinguishes a visible RGB sample from an intentionally
    # uncolored XYZ point; no point is silently discarded because the camera
    # has limited FOV.
    with output.open("w", encoding="utf-8") as stream:
        stream.write("ply\nformat ascii 1.0\n")
        stream.write("comment provisional stationary swept cloud\n")
        stream.write(f"comment source_bag {metadata['source_bag']}\n")
        stream.write(f"element vertex {len(colored_points)}\n")
        stream.write("property float x\nproperty float y\nproperty float z\n")
        stream.write("property uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar color_valid\nend_header\n")
        for point in colored_points:
            rgb = point.rgb or (0, 0, 0)
            valid = 1 if point.rgb is not None else 0
            stream.write(f"{point.x:.5f} {point.y:.5f} {point.z:.5f} {rgb[0]} {rgb[1]} {rgb[2]} {valid}\n")


def build_cloud(args):
    scans, pulse_samples = read_messages(args.bag)
    pulse_times = [item[0] for item in pulse_samples]
    pulse_values = [item[1] for item in pulse_samples]
    points = []
    used_scans = 0
    skipped_scans = 0
    for timestamp, scan in scans:
        pulse = nearest_pulse(pulse_values, pulse_times, timestamp, args.max_pulse_gap_ms * 1_000_000)
        if pulse is None:
            skipped_scans += 1
            continue
        tilt = angle_for_pulse(pulse, args)
        used_scans += 1
        for index, range_m in enumerate(scan.ranges):
            if not math.isfinite(range_m) or range_m < scan.range_min or range_m > scan.range_max:
                continue
            scan_angle = scan.angle_min + index * scan.angle_increment
            points.append(lift_point(range_m, scan_angle, tilt, args.tilt_axis))

    metadata = {
        "source_bag": str(args.bag),
        "point_count": len(points),
        "scan_count": len(scans),
        "scans_with_servo_pulse": used_scans,
        "scans_without_nearby_pulse": skipped_scans,
        "provisional": True,
        "tilt_axis": args.tilt_axis,
        "calibration": {
            "min_pulse_us": args.min_pulse,
            "center_pulse_us": args.center_pulse,
            "max_pulse_us": args.max_pulse,
            "min_angle_deg": args.min_angle_deg,
            "center_angle_deg": args.center_angle_deg,
            "max_angle_deg": args.max_angle_deg,
        },
        "max_pulse_gap_ms": args.max_pulse_gap_ms,
    }
    colored_points = None
    if args.camera_image or args.camera_calibration:
        if not args.camera_image or not args.camera_calibration:
            raise ValueError("--camera-image and --camera-calibration must be supplied together")
        if CameraCalibration is None or colorize_points is None:
            raise RuntimeError("camera RGB export requires the PARALLAX calibration modules")
        try:
            import cv2
        except ImportError as error:
            raise RuntimeError(f"--camera-image requires OpenCV on the offline replay host: {error}") from error
        image = cv2.imread(str(args.camera_image), cv2.IMREAD_COLOR)
        if image is None:
            raise OSError(f"could not read camera image: {args.camera_image}")
        calibration = CameraCalibration.load(args.camera_calibration)
        colored_points = colorize_points(points, image, Transform(), calibration, channel_order="BGR")
        metadata["camera_projection"] = {
            "image": str(args.camera_image), "calibration": str(args.camera_calibration),
            "colored_points": sum(point.rgb is not None for point in colored_points),
            "total_points": len(colored_points), "stationary_image": True,
        }
        metadata["rgb_partial"] = True
    write_cloud(args.output, points, metadata, colored_points=colored_points)
    args.metadata.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"output": str(args.output), **metadata}, sort_keys=True))


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="rosbag2 directory containing an MCAP sweep")
    parser.add_argument("--output", type=Path, help="output PLY path (default: <bag>-swept.ply)")
    parser.add_argument("--metadata", type=Path, help="metadata JSON path (default: next to output)")
    parser.add_argument("--tilt-axis", choices=("x", "y"), default="y")
    parser.add_argument("--min-pulse", type=float, default=500.0)
    parser.add_argument("--center-pulse", type=float, default=1500.0)
    parser.add_argument("--max-pulse", type=float, default=2500.0)
    parser.add_argument("--min-angle-deg", type=float, default=-90.0)
    parser.add_argument("--center-angle-deg", type=float, default=0.0)
    parser.add_argument("--max-angle-deg", type=float, default=90.0)
    parser.add_argument("--max-pulse-gap-ms", type=float, default=150.0)
    parser.add_argument("--camera-image", type=Path, help="optional stationary camera JPEG for RGB projection")
    parser.add_argument("--camera-calibration", type=Path, help="calibration JSON produced by calibrate_camera.py")
    args = parser.parse_args()
    if args.output is None:
        args.output = args.bag.parent / f"{args.bag.name}-swept.ply"
    if args.metadata is None:
        args.metadata = args.output.with_suffix(".json")
    return args


if __name__ == "__main__":
    build_cloud(parse_args())
