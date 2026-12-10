#!/usr/bin/env python3
"""Low-dependency Raspberry Pi camera MJPEG service.

This host-side fallback uses the Pi's installed ``rpicam-vid`` executable, so
the camera can stream even when Picamera2/OpenCV are not installed in the ROS
container. It is intentionally independent of LiDAR, Teensy, and ROS.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

try:
    from config.camera_calibration import load_optional
except ImportError:  # service may be launched from a copied script directory
    project_root = Path(__file__).resolve().parents[1]
    if str(project_root) not in sys.path:
        sys.path.insert(0, str(project_root))
    try:
        from config.camera_calibration import load_optional
    except ImportError:
        load_optional = None


def allowed_origins():
    return {item.strip() for item in os.environ.get(
        "CAMERA_ALLOWED_ORIGINS", "http://127.0.0.1:8080,http://localhost:8080"
    ).split(",") if item.strip()}


def safe_name(value, default):
    cleaned = re.sub(r"[^A-Za-z0-9_.-]+", "-", value or "").strip(".-")
    return cleaned or default


class CameraSource:
    def __init__(self):
        self.enabled = os.environ.get("CAMERA_ENABLED", "0") == "1"
        self.width = max(320, int(os.environ.get("CAMERA_WIDTH", "1280")))
        self.height = max(240, int(os.environ.get("CAMERA_HEIGHT", "720")))
        self.rate = max(1, min(30, int(os.environ.get("CAMERA_RATE_HZ", "10"))))
        self.capture_root = Path(os.environ.get("PARALLAX_CAMERA_CAPTURE_DIR", "/workspace/recordings/camera"))
        self.calibration_path = Path(os.environ.get("PARALLAX_CAMERA_CALIBRATION", "/workspace/config/camera_calibration.json")).expanduser()
        self.calibration = load_optional(self.calibration_path) if load_optional is not None else None
        self.process = None
        self.reader = None
        self.lock = threading.Lock()
        self.condition = threading.Condition(self.lock)
        self.latest = None
        self.frame_buffer = deque(maxlen=max(2, int(os.environ.get("CAMERA_FRAME_BUFFER", "30"))))
        self.frame_count = 0
        self.started_at = None
        self.last_frame_at = None
        self.last_frame_timestamp_ns = None
        self.error = "disabled"
        self.feature_tracking = os.environ.get("CAMERA_FEATURE_TRACKING", "0") == "1"
        self.feature_count = 0
        self.motion_confidence = 0.0
        self.motion_state = "unavailable"
        self.previous_gray = None
        self.previous_keypoints = None
        self.recording = False
        self.record_session = ""
        self.record_interval = 5.0
        self.recorded_frames = 0
        self.record_last_at = 0.0
        self.record_error = ""
        if self.feature_tracking and (cv2 is None or np is None):
            self.feature_tracking = False
            self.motion_state = "opencv unavailable"
        if self.enabled:
            self.start()

    def start(self):
        binary = shutil.which("rpicam-vid")
        if binary is None:
            self.error = "rpicam-vid is not installed"
            return
        command = [binary, "--nopreview", "--codec", "mjpeg", "--timeout", "0",
                   "--width", str(self.width), "--height", str(self.height),
                   "--framerate", str(self.rate), "-o", "-"]
        try:
            self.process = subprocess.Popen(command, stdout=subprocess.PIPE,
                                            stderr=subprocess.DEVNULL, bufsize=0)
            self.started_at = time.time()
            self.error = ""
            self.reader = threading.Thread(target=self._read_frames, daemon=True)
            self.reader.start()
        except OSError as exc:
            self.process = None
            self.error = str(exc)

    def _read_frames(self):
        buffer = b""
        while self.process is not None and self.process.stdout is not None:
            chunk = self.process.stdout.read(64 * 1024)
            if not chunk:
                break
            buffer += chunk
            while True:
                start = buffer.find(b"\xff\xd8")
                if start < 0:
                    buffer = buffer[-1:]
                    break
                end = buffer.find(b"\xff\xd9", start + 2)
                if end < 0:
                    buffer = buffer[start:]
                    break
                frame = buffer[start:end + 2]
                buffer = buffer[end + 2:]
                self._update_features(frame)
                self._record_frame_if_due(frame)
                with self.condition:
                    self.latest = frame
                    self.frame_count += 1
                    self.last_frame_at = time.time()
                    self.last_frame_timestamp_ns = time.time_ns()
                    self.frame_buffer.append((self.last_frame_timestamp_ns, self.frame_count, frame))
                    self.condition.notify_all()
        with self.condition:
            if not self.error:
                self.error = "camera stream stopped"
            self.condition.notify_all()
        # Recover from a transient rpicam/libcamera failure without affecting
        # the LiDAR or ROS processes. ``stop`` clears ``self.process`` first,
        # so an intentional shutdown does not restart the camera.
        if self.enabled and self.process is not None:
            self.process = None
            time.sleep(2.0)
            self.start()

    def _update_features(self, frame):
        if not self.feature_tracking or cv2 is None or np is None:
            return
        try:
            image = cv2.imdecode(np.frombuffer(frame, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if image is None:
                return
            detector = cv2.ORB_create(nfeatures=400)
            keypoints, descriptors = detector.detectAndCompute(image, None)
            self.feature_count = len(keypoints or [])
            confidence = 0.0
            if self.previous_gray is not None and self.previous_keypoints is not None and keypoints is not None and descriptors is not None:
                previous_keypoints, previous_descriptors = self.previous_keypoints
                if previous_descriptors is not None and len(previous_descriptors) and len(descriptors):
                    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
                    pairs = matcher.knnMatch(previous_descriptors, descriptors, k=2)
                    good = [pair[0] for pair in pairs if len(pair) == 2 and pair[0].distance < 0.75 * pair[1].distance]
                    confidence = min(1.0, len(good) / 40.0)
            self.motion_confidence = confidence
            self.motion_state = "tracked" if confidence >= 0.15 else ("stationary/low-texture" if self.feature_count else "no-features")
            self.previous_gray = image
            self.previous_keypoints = (keypoints, descriptors)
        except Exception:
            self.motion_state = "feature error"

    def configure(self, width=None, height=None, rate=None, feature_tracking=None):
        """Apply bounded stream settings and restart only the camera process."""
        def bounded(value, current, low, high):
            try:
                return max(low, min(high, int(value)))
            except (TypeError, ValueError):
                return current
        new_width = bounded(width, self.width, 320, 1920)
        new_height = bounded(height, self.height, 240, 1080)
        new_rate = bounded(rate, self.rate, 1, 30)
        changed = (new_width, new_height, new_rate) != (self.width, self.height, self.rate)
        self.width, self.height, self.rate = new_width, new_height, new_rate
        if feature_tracking is not None:
            self.feature_tracking = str(feature_tracking).lower() in {"1", "true", "yes", "on"}
            if not self.feature_tracking:
                self.feature_count = 0
                self.motion_confidence = 0.0
                self.motion_state = "tracking disabled"
            elif cv2 is None or np is None:
                self.feature_tracking = False
                self.motion_state = "opencv unavailable"
        if changed and self.enabled:
            self.stop()
            self.error = "restarting camera stream"
            self.start()
        return self.status()

    def start_recording(self, session=None, interval=None):
        """Enable sparse JPEG capture without changing the live stream."""
        try:
            parsed_interval = float(interval) if interval is not None else self.record_interval
        except (TypeError, ValueError):
            parsed_interval = self.record_interval
        self.record_interval = min(60.0, max(1.0, parsed_interval))
        self.record_session = safe_name(session, "manual")
        try:
            (self.capture_root / self.record_session).mkdir(parents=True, exist_ok=True)
            self.record_error = ""
            self.recorded_frames = 0
            self.record_last_at = 0.0
            self.recording = True
        except OSError as exc:
            self.recording = False
            self.record_error = str(exc)
        return self.record_status()

    def stop_recording(self):
        self.recording = False
        return self.record_status()

    def _record_frame_if_due(self, frame):
        if not self.recording:
            return
        now = time.time()
        if now - self.record_last_at < self.record_interval:
            return
        try:
            folder = self.capture_root / self.record_session
            folder.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(now))
            filename = folder / f"camera-{stamp}-{self.recorded_frames + 1:05d}.jpg"
            filename.write_bytes(frame)
            self.recorded_frames += 1
            self.record_last_at = now
            self.record_error = ""
        except OSError as exc:
            self.record_error = str(exc)

    def record_status(self):
        return {"recording": self.recording, "session": self.record_session,
                "interval_s": self.record_interval, "frames": self.recorded_frames,
                "rootConfigured": True, "error": self.record_error}

    def get_frame(self, timeout=1.0):
        with self.condition:
            if self.latest is None:
                self.condition.wait(timeout)
            return self.latest

    def capture(self, name=None, session=None):
        with self.lock:
            frame = self.latest
        if not frame:
            return None
        folder = self.capture_root / safe_name(session, "manual")
        folder.mkdir(parents=True, exist_ok=True)
        filename = safe_name(name, time.strftime("frame-%Y%m%d-%H%M%S"))
        if not filename.lower().endswith(".jpg"):
            filename += ".jpg"
        output = folder / filename
        output.write_bytes(frame)
        return output

    def status(self):
        if load_optional is not None:
            # Calibration may be generated or updated while the camera service
            # is running; status polling should not require a camera restart.
            self.calibration = load_optional(self.calibration_path)
        with self.lock:
            last = self.last_frame_at
            count = self.frame_count
            buffered = len(self.frame_buffer)
        age_ms = None if last is None else round(max(0.0, time.time() - last) * 1000, 1)
        calibration = {
            "configured": self.calibration is not None,
            "calibrated": bool(self.calibration and self.calibration.calibrated),
            "pathConfigured": self.calibration_path.exists(),
            "camera_frame": self.calibration.camera_frame if self.calibration else "front_camera_link",
            "parent_frame": self.calibration.parent_frame if self.calibration else "base_link",
            "sync_tolerance_ms": self.calibration.sync_tolerance_ms if self.calibration else 100.0,
        }
        return {"enabled": self.enabled, "available": self.latest is not None,
                "backend": "rpicam-vid-mjpeg", "width": self.width,
                "height": self.height, "rate_hz": self.rate, "frames": count, "sequence": count,
                "buffered_frames": buffered,
                "age_ms": age_ms, "timestamp_ns": self.last_frame_timestamp_ns,
                "stale": age_ms is None or age_ms > 1500,
                "features": self.feature_count, "feature_tracking": self.feature_tracking,
                "motion_confidence": round(self.motion_confidence, 3),
                "motion_state": self.motion_state,
                "calibration": calibration,
                "recording": self.record_status(),
                "message": self.error or "ready"}

    def stop(self):
        process = self.process
        self.process = None
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
        reader = self.reader
        self.reader = None
        if reader is not None and reader is not threading.current_thread():
            reader.join(timeout=1)


class Handler(BaseHTTPRequestHandler):
    server_version = "PARALLAX-Camera/1.0"

    @property
    def source(self):
        return self.server.camera_source

    def send_json(self, payload, status=200):
        body = json.dumps(payload, separators=(",", ":")).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_cors()
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_cors(self):
        origin = self.headers.get("Origin")
        if origin and origin in allowed_origins():
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")

    def do_GET(self):
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)
        if parsed.path in ("/", "/status"):
            return self.send_json(self.source.status())
        if parsed.path == "/calibration":
            self.source.status()
            if self.source.calibration is None:
                return self.send_json({"configured": False, "pathConfigured": self.source.calibration_path.exists()}, 404)
            value = self.source.calibration.as_dict()
            value["configured"] = True
            value["calibrated"] = self.source.calibration.calibrated
            return self.send_json(value)
        if parsed.path == "/capture":
            output = self.source.capture(query.get("name", [None])[0], query.get("session", [None])[0])
            if output is None:
                return self.send_json({"error": "no camera frame available"}, 503)
            return self.send_json({"saved": True, "name": output.name})
        if parsed.path == "/record/start":
            return self.send_json(self.source.start_recording(query.get("session", [None])[0], query.get("interval", [None])[0]))
        if parsed.path == "/record/stop":
            return self.send_json(self.source.stop_recording())
        if parsed.path == "/record/status":
            return self.send_json(self.source.record_status())
        if parsed.path == "/configure":
            return self.send_json(self.source.configure(
                query.get("width", [None])[0], query.get("height", [None])[0], query.get("rate", [None])[0],
                query.get("feature_tracking", [None])[0]))
        if parsed.path != "/stream":
            return self.send_json({"error": "not found"}, 404)
        if not self.source.enabled:
            return self.send_json({"error": "camera disabled"}, 503)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_cors()
        self.end_headers()
        previous = None
        try:
            while True:
                frame = self.source.get_frame(1.0)
                if not frame or frame == previous:
                    continue
                previous = frame
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            return

    def log_message(self, *_):
        return


def main():
    address = os.environ.get("CAMERA_HTTP_ADDRESS", "127.0.0.1")
    port = int(os.environ.get("CAMERA_HTTP_PORT", "8082"))
    source = CameraSource()
    server = ThreadingHTTPServer((address, port), Handler)
    server.camera_source = source
    try:
        server.serve_forever()
    finally:
        source.stop()
        server.server_close()


if __name__ == "__main__":
    main()
