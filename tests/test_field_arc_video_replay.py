"""Hardware-free checks for offline video candidate diagnostics."""
import math
import unittest

from racing.field.arc_candidates import Geometry
from racing.field.arc_video_replay import DirectionVotes, compare, project_columns


class VideoArcTests(unittest.TestCase):
    def test_projection_sign_and_unknown(self):
        c = dict(image_width_px=320, image_height_px=240, vfov_rad=math.radians(41.4),
                 tilt_rad=math.radians(11.8), height_m=0.025, lens_x_m=0.21,
                 lens_y_m=0.005, max_range_m=0.9)
        points = project_columns([(100, 80), (219, 80), (150, None), (150, 0)], c)
        self.assertEqual(len(points), 2)
        self.assertGreater(points[0][1], c["lens_y_m"])
        self.assertLess(points[1][1], c["lens_y_m"])
        self.assertAlmostEqual(points[0][0], points[1][0])

    def test_votes_do_not_count_repeated_frames_or_gaps(self):
        v = DirectionVotes()
        self.assertIsNone(v.update(1.0, 1))
        self.assertIsNone(v.update(1.0, 1))
        self.assertIsNone(v.update(1.1, 1))
        self.assertEqual(v.update(1.2, 1), 1)
        self.assertIsNone(v.update(1.5, 1))
        self.assertIsNone(v.update(1.6, -1))
        self.assertIsNone(v.update(1.7, None))
        self.assertIsNone(v.update(1.8, -1))

    def test_missing_observations_do_not_nominate_path(self):
        g = Geometry(0.18, 0.27, 0.04, 0.075)
        reference = ((0.15, 0), (0.25, 0), (0.35, 0))
        _, best, reason = compare(g, [0.0], (), (), reference, 0.35)
        self.assertIsNone(best)
        self.assertEqual(reason, "insufficient_evidence")

    def test_observed_front_wall_rejects_straight_candidate(self):
        g = Geometry(0.18, 0.27, 0.04, 0.075)
        reference = ((0.15, 0), (0.25, 0), (0.35, 0))
        wall = tuple((0.5, j * 0.025) for j in range(-5, 6))
        _, best, reason = compare(g, [0.0], ((0.5, 0),), wall, reference, 0.35)
        self.assertIsNone(best)
        self.assertEqual(reason, "no_candidate_with_observed_margin")

    def test_nominal_choice_does_not_certify_coverage(self):
        g = Geometry(0.18, 0.27, 0.04, 0.075)
        reference = ((0.15, 0), (0.25, 0), (0.35, 0))
        wall = tuple((0.9, j * 0.025) for j in range(-5, 6))
        _, best, reason = compare(g, [-1.8, 0, 1.8], ((0.9, 0),), wall, reference, 0.35)
        self.assertEqual(reason, "nominal_only")
        self.assertEqual(best["curvature_inv_m"], 0)
        self.assertFalse(best["coverage_verified"])


if __name__ == "__main__":
    unittest.main()
