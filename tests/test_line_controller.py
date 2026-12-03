"""Hardware-free tests for the line-tracing controller (needs OpenCV and numpy to import)."""
import unittest

try:
    from racing.course.line_tracing_low_mount import LineController, LostLineSearch, main
except ImportError:          # CI without OpenCV / numpy
    LineController = None


@unittest.skipIf(LineController is None, "OpenCV / numpy are not installed")
class LineControllerTest(unittest.TestCase):
    def test_heading_term_is_delayed(self):
        ctrl = LineController(k_y=0.0, k_psi=1.0, k_d=0.0, heading_delay_s=0.1, max_steer_rate=0.0)
        steers = [ctrl.update(0.0, 0.0, 1 / 30) for _ in range(5)]
        steers += [ctrl.update(0.0, 0.3, 1 / 30) for _ in range(6)]     # corner appears
        self.assertEqual(steers[:5], [0.0] * 5)
        self.assertEqual(steers[5:8], [0.0] * 3)                        # still within 0.1 s
        self.assertAlmostEqual(steers[-1], 0.3)

    def test_lateral_term_is_not_delayed(self):
        ctrl = LineController(k_y=0.8, k_psi=2.0, k_d=0.0, heading_delay_s=0.1, max_steer_rate=0.0)
        self.assertAlmostEqual(ctrl.update(0.5, 0.0, 1 / 30), 0.4)

    def test_no_delay_and_reset(self):
        ctrl = LineController(k_y=0.0, k_psi=1.0, k_d=0.0, heading_delay_s=0.0, max_steer_rate=0.0)
        ctrl.update(0.0, 0.0, 1 / 30)
        self.assertAlmostEqual(ctrl.update(0.0, 0.2, 1 / 30), 0.2)
        delayed = LineController(k_y=0.0, k_psi=1.0, k_d=0.0, heading_delay_s=0.1, max_steer_rate=0.0)
        delayed.update(0.0, 0.2, 1 / 30)
        delayed.reset()
        self.assertAlmostEqual(delayed.update(0.0, -0.1, 1 / 30), -0.1)

    def test_steering_ramps_in(self):
        ctrl = LineController(k_y=0.0, k_psi=1.0, k_d=0.0, heading_delay_s=0.0, max_steer_rate=3.0)
        steers = [ctrl.update(0.0, 0.6, 1 / 30) for _ in range(8)]
        self.assertAlmostEqual(steers[0], 0.1)                       # 3.0 / s * 1/30 s
        self.assertAlmostEqual(steers[2], 0.3)
        self.assertAlmostEqual(steers[-1], 0.6)                      # reaches the target
        ctrl.reset()                                                 # line lost -> steering straight
        self.assertAlmostEqual(ctrl.update(0.0, -0.6, 1 / 30), -0.1)

    def test_aims_outside_the_line_while_turning(self):
        ctrl = LineController(k_y=1.0, k_psi=0.0, k_d=0.0, heading_delay_s=0.0,
                              max_steer_rate=0.0, curve_outside_cm=2.0)
        self.assertAlmostEqual(ctrl.update(0.5, 0.0, 1 / 30), 0.5)   # straight: no offset yet
        # Steering right (0.5): the wanted line position is 1 cm to the right,
        # so the same measured error now asks for less steering.
        self.assertAlmostEqual(ctrl.update(0.5, 0.0, 1 / 30), 0.5 - 1.0 / 5.0)
        self.assertAlmostEqual(ctrl.target_cm, 1.0)
        off = LineController(k_y=1.0, k_psi=0.0, k_d=0.0, heading_delay_s=0.0,
                             max_steer_rate=0.0, curve_outside_cm=0.0)
        off.update(0.5, 0.0, 1 / 30)
        self.assertAlmostEqual(off.update(0.5, 0.0, 1 / 30), 0.5)
        ctrl.reset()
        self.assertEqual(ctrl.target_cm, 0.0)

    def test_outside_target_is_mirrored_for_left_turns(self):
        ctrl = LineController(k_y=1.0, k_psi=0.0, k_d=0.0, heading_delay_s=0.0,
                              max_steer_rate=0.0, curve_outside_cm=2.0)
        ctrl.update(-0.5, 0.0, 1 / 30)
        self.assertAlmostEqual(ctrl.update(-0.5, 0.0, 1 / 30), -0.5 + 1.0 / 5.0)
        self.assertAlmostEqual(ctrl.target_cm, -1.0)

    def test_raw_steer_is_logged_before_the_rate_limit(self):
        ctrl = LineController(k_y=0.0, k_psi=1.0, k_d=0.0, heading_delay_s=0.0,
                              max_steer_rate=3.0, curve_outside_cm=0.0)
        self.assertAlmostEqual(ctrl.update(0.0, 0.6, 1 / 30), 0.1)
        self.assertAlmostEqual(ctrl.raw_steer, 0.6)

    def test_camera_yaw_correction(self):
        import argparse
        from racing.course.line_tracing_low_mount import GroundView
        base = dict(height_cm=2.4, tilt_deg=8.0, vfov_deg=48.0, camera_x_cm=0.0,
                    near_cm=6.0, far_cm=15.0)
        straight = GroundView(argparse.Namespace(**base))
        yawed = GroundView(argparse.Namespace(camera_yaw_deg=2.0, **base))
        self.assertAlmostEqual(straight.lateral_at(straight.cx, 10.0), 0.0)
        # A camera turned 2 deg right sees a straight-ahead line left of centre;
        # the correction moves it back to the right.
        import math
        self.assertAlmostEqual(yawed.lateral_at(yawed.cx, 10.0), 10.0 * math.tan(math.radians(2.0)))

    def test_lost_line_search_turns_towards_the_line(self):
        import math
        search = LostLineSearch(turn_s=0.6)
        search.seen({"e_psi": math.radians(-20), "lateral_cm": 0.3})   # line bending left
        self.assertEqual(search.steer(10.0), -1.0)
        self.assertEqual(search.steer(10.5), -1.0)
        self.assertIsNone(search.steer(10.61))                        # gives up after turn_s
        self.assertIsNone(search.steer(10.7))
        search.seen({"e_psi": math.radians(12), "lateral_cm": 0.0})   # found again, bending right
        self.assertEqual(search.steer(11.0), 1.0)

    def test_lost_line_search_uses_lateral_when_heading_is_small(self):
        search = LostLineSearch(turn_s=0.6)
        search.seen({"e_psi": 0.0, "lateral_cm": 2.0})
        self.assertEqual(search.steer(0.0), 1.0)

    def test_lost_line_search_stops_at_the_end_of_a_straight_line(self):
        search = LostLineSearch(turn_s=0.6)
        search.seen({"e_psi": 0.01, "lateral_cm": 0.2})
        self.assertIsNone(search.steer(0.0))
        off = LostLineSearch(turn_s=0.0)
        off.seen({"e_psi": 0.5, "lateral_cm": 0.0})
        self.assertIsNone(off.steer(0.0))

    def test_rejects_bad_tuning_flags(self):
        import contextlib
        import io
        with contextlib.redirect_stderr(io.StringIO()):
            for argv in (["--dry", "--k-psi", "-1"], ["--dry", "--heading-delay-s", "2"],
                         ["--dry", "--max-steer-rate", "-1"], ["--dry", "--curve-outside-cm", "5"],
                         ["--dry", "--camera-yaw-deg", "20"], ["--dry", "--lost-turn-s", "5"]):
                with self.assertRaises(SystemExit):
                    main(argv)


if __name__ == "__main__":
    unittest.main()
