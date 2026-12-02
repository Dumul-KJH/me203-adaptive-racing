"""Hardware-free tests for the line-tracing controller (needs OpenCV and numpy to import)."""
import unittest

try:
    from racing.course.line_tracing_low_mount import LineController, main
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

    def test_rejects_bad_tuning_flags(self):
        import contextlib
        import io
        with contextlib.redirect_stderr(io.StringIO()):
            for argv in (["--dry", "--k-psi", "-1"], ["--dry", "--heading-delay-s", "2"],
                         ["--dry", "--max-steer-rate", "-1"]):
                with self.assertRaises(SystemExit):
                    main(argv)


if __name__ == "__main__":
    unittest.main()
