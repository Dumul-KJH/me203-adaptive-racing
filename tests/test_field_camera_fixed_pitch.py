"""Field-only pitch experiment; no camera or GPIO required."""
import math
import unittest
from dataclasses import asdict

from racing.field.experiment import camera_perception, main


class FixedPitchTests(unittest.TestCase):
    def test_fixed_pitch_only_changes_estimation(self):
        data = {"camera": {"height_m": 0.025, "tilt_deg": 11.8,
                           "vfov_deg": 41.4, "lens_x_m": 0.21,
                           "lens_y_m": 0.005}}
        standard = asdict(camera_perception(data))
        fixed = asdict(camera_perception(data, fixed_pitch=True))
        self.assertTrue(standard.pop("estimate_pitch"))
        self.assertFalse(fixed.pop("estimate_pitch"))
        self.assertEqual(standard, fixed)
        self.assertAlmostEqual(fixed["tilt_rad"], math.radians(11.8))

    def test_fixed_pitch_requires_camera_control(self):
        with self.assertRaises(SystemExit) as raised:
            main(["--camera-fixed-pitch"])
        self.assertEqual(raised.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
