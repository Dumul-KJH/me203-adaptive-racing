import math
import unittest

from racing.field.arc_candidates import Geometry, evaluate, observed_hits, pose_on_arc


class ArcCandidateTests(unittest.TestCase):
    def setUp(self):
        self.g = Geometry(0.18, 0.27, 0.04, 0.075)

    def test_turn_sign_and_mirror(self):
        left = pose_on_arc(0.3, 1.8)
        right = pose_on_arc(0.3, -1.8)
        self.assertGreater(left[1], 0)
        self.assertAlmostEqual(left[0], right[0])
        self.assertAlmostEqual(left[1], -right[1])
        a = evaluate(self.g, 1.8, [(0.4, 0.12)])
        b = evaluate(self.g, -1.8, [(0.4, -0.12)])
        self.assertAlmostEqual(a["observed_clearance_m"], b["observed_clearance_m"])

    def test_front_bumper_not_just_axle(self):
        self.assertLess(evaluate(self.g, 0, [(0.5, 0)])["observed_clearance_m"], 0)
        self.assertGreater(evaluate(self.g, 0, [(0.9, 0)])["observed_clearance_m"], 0)

    def test_no_observation_is_unknown(self):
        a = evaluate(self.g, 0, [])
        self.assertIsNone(a["observed_clearance_m"])
        self.assertFalse(a["coverage_verified"])

    def test_only_fresh_valid_echo(self):
        row = {"now_s": "5", "left_status": "timeout", "front_status": "ok",
               "front_m": "0.4", "front_captured_at_s": "4.95",
               "right_status": "ok", "right_m": "0.2", "right_captured_at_s": "4.0"}
        mounts = {"front": {"x_m": 0.26, "y_m": 0.0, "yaw_deg": 0}}
        hits = observed_hits(row, mounts, 0.15, 1.0)
        self.assertEqual(len(hits), 1)
        self.assertAlmostEqual(hits[0][0], 0.66)

    def test_invalid_horizon_rejected(self):
        with self.assertRaises(ValueError):
            evaluate(self.g, 0, [], horizon=0)


if __name__ == "__main__":
    unittest.main()
