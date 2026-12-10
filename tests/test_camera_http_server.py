import os
import tempfile
import unittest
from pathlib import Path

from scripts.camera_http_server import CameraSource


class CameraRecordingTests(unittest.TestCase):
    def test_sparse_recording_writes_timestamped_jpeg(self):
        with tempfile.TemporaryDirectory() as root:
            old_enabled = os.environ.get("CAMERA_ENABLED")
            old_root = os.environ.get("PARALLAX_CAMERA_CAPTURE_DIR")
            os.environ["CAMERA_ENABLED"] = "0"
            os.environ["PARALLAX_CAMERA_CAPTURE_DIR"] = root
            try:
                source = CameraSource()
                status = source.start_recording("room / one", "2")
                self.assertTrue(status["recording"])
                source._record_frame_if_due(b"jpeg-bytes")
                files = list(Path(root).rglob("*.jpg"))
                self.assertEqual(len(files), 1)
                self.assertEqual(files[0].read_bytes(), b"jpeg-bytes")
                self.assertEqual(source.record_status()["frames"], 1)
                source.stop_recording()
            finally:
                if old_enabled is None:
                    os.environ.pop("CAMERA_ENABLED", None)
                else:
                    os.environ["CAMERA_ENABLED"] = old_enabled
                if old_root is None:
                    os.environ.pop("PARALLAX_CAMERA_CAPTURE_DIR", None)
                else:
                    os.environ["PARALLAX_CAMERA_CAPTURE_DIR"] = old_root

    def test_recording_interval_is_clamped(self):
        with tempfile.TemporaryDirectory() as root:
            old_enabled = os.environ.get("CAMERA_ENABLED")
            old_root = os.environ.get("PARALLAX_CAMERA_CAPTURE_DIR")
            os.environ["CAMERA_ENABLED"] = "0"
            os.environ["PARALLAX_CAMERA_CAPTURE_DIR"] = root
            try:
                source = CameraSource()
                self.assertEqual(source.start_recording("test", "0.1")["interval_s"], 1.0)
                self.assertEqual(source.start_recording("test", "120")["interval_s"], 60.0)
            finally:
                if old_enabled is None:
                    os.environ.pop("CAMERA_ENABLED", None)
                else:
                    os.environ["CAMERA_ENABLED"] = old_enabled
                if old_root is None:
                    os.environ.pop("PARALLAX_CAMERA_CAPTURE_DIR", None)
                else:
                    os.environ["PARALLAX_CAMERA_CAPTURE_DIR"] = old_root

    def test_feature_tracking_can_be_toggled_without_camera_restart(self):
        old_enabled = os.environ.get("CAMERA_ENABLED")
        os.environ["CAMERA_ENABLED"] = "0"
        try:
            source = CameraSource()
            source.configure(feature_tracking="1")
            if source.feature_tracking:
                self.assertTrue(source.status()["feature_tracking"])
            else:
                self.assertIn(source.status()["motion_state"], {"opencv unavailable", "tracking disabled"})
            source.configure(feature_tracking="0")
            self.assertFalse(source.status()["feature_tracking"])
        finally:
            if old_enabled is None:
                os.environ.pop("CAMERA_ENABLED", None)
            else:
                os.environ["CAMERA_ENABLED"] = old_enabled


if __name__ == "__main__":
    unittest.main()
