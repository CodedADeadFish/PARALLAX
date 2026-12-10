import math
import tempfile
import unittest
from pathlib import Path

from config.persistent_mapping import PersistentVoxelMap, Pose2D, transform_scan_points
from config.platform_pose import PlatformPoseEstimator, PoseMeasurement, yaw_from_quaternion


class PlatformPoseTests(unittest.TestCase):
    def test_lidar_pose_produces_motion_and_stationary_state(self):
        estimator = PlatformPoseEstimator(max_age_s=1.0, stationary_speed_mps=0.03)
        self.assertTrue(estimator.update(PoseMeasurement(1.0, 0.0, 0.0, 0.0), now_s=1.0))
        self.assertTrue(estimator.update(PoseMeasurement(2.0, 0.5, 0.0, math.pi / 2), now_s=2.0))
        pose = estimator.status(2.0)["pose"]
        self.assertEqual(pose["state"], "moving")
        self.assertAlmostEqual(pose["speed_mps"], 0.5)
        self.assertAlmostEqual(pose["heading_deg"], 90.0)

    def test_stale_measurement_is_not_accepted(self):
        estimator = PlatformPoseEstimator(max_age_s=0.5)
        self.assertFalse(estimator.update(PoseMeasurement(1.0, 1.0, 0.0, 0.0), now_s=2.0))
        self.assertFalse(estimator.status(2.0)["valid"])

    def test_carriage_rotation_does_not_change_base_pose(self):
        points = transform_scan_points([(1.0, 0.0, 0.0)], Pose2D(), math.radians(90), "y")
        self.assertAlmostEqual(points[0][0], 0.0, places=6)
        self.assertAlmostEqual(points[0][2], -1.0, places=6)

    def test_quaternion_yaw(self):
        q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
        self.assertAlmostEqual(yaw_from_quaternion(q), math.pi / 2, places=6)


class PersistentMapTests(unittest.TestCase):
    def test_map_accumulates_translated_scans_and_round_trips(self):
        mapping = PersistentVoxelMap(voxel_size_m=0.05, max_voxels=100)
        mapping.add_scan([(1.0, 0.0, 0.0)], Pose2D(), session="first")
        mapping.add_scan([(1.0, 0.0, 0.0)], Pose2D(1.0, 0.0, 0.0), session="second")
        self.assertEqual(len(mapping), 2)
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "map.json"
            mapping.write_json(path)
            restored = PersistentVoxelMap(voxel_size_m=0.05, max_voxels=100)
            restored.load_json(path)
            self.assertEqual(len(restored), 2)
            self.assertEqual(restored.points(), mapping.points())

    def test_map_is_bounded(self):
        mapping = PersistentVoxelMap(voxel_size_m=0.01, max_voxels=100)
        mapping.add_points(((index, 0.0, 0.0) for index in range(250)))
        self.assertEqual(len(mapping), 100)


if __name__ == "__main__":
    unittest.main()
