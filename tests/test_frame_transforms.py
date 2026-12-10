import math
import unittest

from config.frame_transforms import Transform, axis_angle, servo_carriage_transform


class FrameTransformTests(unittest.TestCase):
    def test_known_quarter_turn(self):
        transform = Transform((1.0, 2.0, 3.0), axis_angle((0, 0, 1), math.pi / 2))
        result = transform.apply((1.0, 0.0, 0.0))
        self.assertAlmostEqual(result[0], 1.0, places=6)
        self.assertAlmostEqual(result[1], 3.0, places=6)
        self.assertAlmostEqual(result[2], 3.0, places=6)

    def test_inverse_round_trip(self):
        transform = servo_carriage_transform(math.radians(30), axis="y", offset=(.2, -.1, .4))
        point = (.7, .3, -1.2)
        restored = transform.inverse().apply(transform.apply(point))
        for expected, actual in zip(point, restored):
            self.assertAlmostEqual(expected, actual, places=6)

    def test_camera_transform_is_not_servo_dependent(self):
        camera = Transform((.1, .0, .2), axis_angle((0, 1, 0), math.radians(5)))
        first = camera.apply((1, 0, 0))
        carriage_a = servo_carriage_transform(math.radians(-45))
        carriage_b = servo_carriage_transform(math.radians(45))
        self.assertNotEqual(carriage_a.rotation, carriage_b.rotation)
        self.assertEqual(first, camera.apply((1, 0, 0)))


if __name__ == "__main__":
    unittest.main()
