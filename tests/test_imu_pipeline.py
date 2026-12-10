import math
import unittest

from config.imu_pipeline import (
    interpolate,
    parse_bno085_line,
    quaternion_norm,
    relative_quaternion,
    simulate_samples,
)


class ImuPipelineTests(unittest.TestCase):
    def test_simulator_is_normalized_and_marked(self):
        samples = list(simulate_samples(rate_hz=100, duration_s=0.1))
        self.assertEqual(len(samples), 10)
        self.assertTrue(all(sample.simulated for sample in samples))
        self.assertTrue(all(math.isclose(quaternion_norm(sample.quaternion), 1.0, abs_tol=1e-6) for sample in samples))

    def test_bno085_parser_accepts_gravity(self):
        sample = parse_bno085_line("BNO085,carriage,1234,7,0,0,0,1,0,0,0,0,0,0,0,0,9.80665,3,3")
        self.assertIsNotNone(sample)
        self.assertEqual(sample.sequence, 7)
        self.assertEqual(sample.gravity[2], 9.80665)
        self.assertEqual(sample.calibration, 3)

    def test_relative_orientation_and_interpolation(self):
        base = (0.0, 0.0, 0.0, 1.0)
        quarter_turn = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
        relative = relative_quaternion(base, quarter_turn)
        self.assertAlmostEqual(relative[2], quarter_turn[2], places=6)
        samples = list(simulate_samples(rate_hz=100, duration_s=0.1))
        self.assertIsNotNone(interpolate(samples, 5_000))
        self.assertIsNone(interpolate(samples, -1))


if __name__ == "__main__":
    unittest.main()
