import tempfile
import unittest
from pathlib import Path

from config.camera_calibration import (
    CameraCalibration,
    CameraIntrinsics,
    TimestampBuffer,
)
from config.frame_transforms import Transform


class CameraCalibrationTests(unittest.TestCase):
    def make_calibration(self):
        return CameraCalibration(
            intrinsics=CameraIntrinsics(640, 480, 400.0, 400.0, 320.0, 240.0),
            parent_to_camera=Transform((0.1, 0.2, 0.3), (0.0, 0.0, 0.0, 1.0)),
            source="test",
        )

    def test_json_round_trip_preserves_extrinsic_and_metadata(self):
        calibration = self.make_calibration()
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "camera.json"
            calibration.save(path)
            loaded = CameraCalibration.load(path)
        self.assertEqual(loaded.camera_frame, "front_camera_link")
        self.assertEqual(loaded.parent_to_camera.translation, (0.1, 0.2, 0.3))
        self.assertTrue(loaded.calibrated)
        self.assertEqual(loaded.intrinsics.width, 640)

    def test_placeholder_is_not_reported_as_calibrated(self):
        value = CameraCalibration.from_dict({
            "source": "placeholder",
            "intrinsics": {"width": 10, "height": 10, "fx": 1, "fy": 1, "cx": 5, "cy": 5},
        })
        self.assertFalse(value.calibrated)

    def test_intrinsics_only_is_not_reported_as_fully_calibrated(self):
        value = CameraCalibration.from_dict({
            "source": "checkerboard-intrinsics-only",
            "intrinsics": {"width": 10, "height": 10, "fx": 2, "fy": 2, "cx": 5, "cy": 5},
        })
        self.assertFalse(value.calibrated)

    def test_timestamp_buffer_uses_nearest_sample_and_tolerance(self):
        buffer = TimestampBuffer[str](max_samples=3)
        buffer.add(100, "early")
        buffer.add(200, "middle")
        buffer.add(300, "late")
        self.assertEqual(buffer.nearest(218, 25).value, "middle")
        self.assertIsNone(buffer.nearest(250, 20))
        buffer.add(400, "new")
        self.assertEqual(len(buffer), 3)
        self.assertIsNone(buffer.nearest(100, 1))


if __name__ == "__main__":
    unittest.main()
