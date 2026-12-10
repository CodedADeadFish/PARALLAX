import unittest

from config.camera_calibration import CameraCalibration, CameraIntrinsics
from config.frame_transforms import Transform, axis_angle
from config.lidar_camera_projection import colorize_points, project_lidar_points, project_points


class LidarCameraProjectionTests(unittest.TestCase):
    def setUp(self):
        self.calibration = CameraCalibration(
            intrinsics=CameraIntrinsics(100, 80, 100.0, 100.0, 50.0, 40.0),
            source="test",
        )

    def test_identity_projection_maps_optical_axis_to_principal_point(self):
        result = project_points([(0.0, 0.0, 2.0)], self.calibration)[0]
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.u, 50.0)
        self.assertAlmostEqual(result.v, 40.0)
        self.assertAlmostEqual(result.depth_m, 2.0)

    def test_projection_rejects_behind_and_outside_points(self):
        results = project_points([(0, 0, -1), (2, 0, 1)], self.calibration, occlusion=False)
        self.assertEqual(results[0].reason, "behind-camera")
        self.assertEqual(results[1].reason, "outside-image")

    def test_extrinsic_translation_and_rotation_are_applied(self):
        calibration = CameraCalibration(
            intrinsics=self.calibration.intrinsics,
            parent_to_camera=Transform((0, 0, 1), axis_angle((0, 1, 0), 0.0)),
            source="test",
        )
        result = project_points([(0, 0, 1)], calibration)[0]
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.depth_m, 2.0)

    def test_pixel_z_buffer_rejects_farther_return(self):
        results = project_points([(0, 0, 1), (0, 0, 2)], self.calibration)
        self.assertTrue(results[0].valid)
        self.assertEqual(results[1].reason, "occluded")

    def test_lidar_transform_and_rgb_sampling_preserve_xyz(self):
        image = [[(10, 20, 30) for _ in range(100)] for _ in range(80)]  # BGR
        points = [(0, 0, 1)]
        colored = colorize_points(points, image, Transform(), self.calibration)
        self.assertEqual(colored[0].rgb, (30, 20, 10))
        self.assertEqual((colored[0].x, colored[0].y, colored[0].z), points[0])
        transformed = project_lidar_points(points, Transform((0, 0, 1), (0, 0, 0, 1)), self.calibration)
        self.assertAlmostEqual(transformed[0].depth_m, 2.0)


if __name__ == "__main__":
    unittest.main()
