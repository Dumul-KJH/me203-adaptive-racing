"""Hardware-free tests for the steering circle measurement tool."""
import contextlib
import io
import math
import unittest

from racing.fusion.steering_circle import (drive_circle, expected_turn, main, racing_angle_limits,
                                           servo_angle_for_steer, steer_for_servo_angle, wheel_angle_from_radius)

MAPPING_1203 = (94, 45, +1)      # SERVO_CENTER, STEER_RANGE, STEER_DIR since 12/03


def run_main(argv, mapping=MAPPING_1203, steer_at_max=0.8):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        main(argv, mapping=mapping, steer_at_max=steer_at_max)
    return out.getvalue()


class FakeCar:
    def __init__(self, fail_on_duty=False):
        self.calls = []
        self.fail_on_duty = fail_on_duty

    def steer(self, value):
        self.calls.append(("steer", value))

    def drive(self, value):
        self.calls.append(("drive", value))
        if value and self.fail_on_duty:
            raise KeyboardInterrupt


class SteeringCircleTest(unittest.TestCase):
    def test_servo_angle_to_car_steer(self):
        # Car.steer: angle = 90 + direction * 45 * steer
        self.assertAlmostEqual(steer_for_servo_angle(54, 90, 45, +1), -0.8)
        self.assertAlmostEqual(steer_for_servo_angle(126, 90, 45, +1), 0.8)
        self.assertAlmostEqual(steer_for_servo_angle(54, 90, 45, -1), 0.8)
        steer = steer_for_servo_angle(54, 90, 45, -1)
        self.assertAlmostEqual(90 + (-1) * 45 * steer, 54)

    def test_expected_turn(self):
        self.assertEqual(expected_turn(54, 90, +1), "left")
        self.assertEqual(expected_turn(126, 90, +1), "right")
        self.assertEqual(expected_turn(54, 90, -1), "right")

    def test_wheel_angle_from_radius(self):
        self.assertAlmostEqual(wheel_angle_from_radius(0.40, 0.18), math.atan(0.45))
        self.assertAlmostEqual(math.degrees(wheel_angle_from_radius(0.18, 0.18)), 45.0)

    def test_steers_before_driving_and_always_stops(self):
        car = FakeCar()
        drive_circle(car, -0.8, 30, 1.0, sleep=lambda s: None, echo=lambda *a: None)
        self.assertEqual(car.calls, [("drive", 0), ("steer", -0.8), ("drive", 30), ("drive", 0)])

    def test_stops_on_interrupt(self):
        car = FakeCar(fail_on_duty=True)
        with self.assertRaises(KeyboardInterrupt):
            drive_circle(car, -0.8, 30, 1.0, sleep=lambda s: None, echo=lambda *a: None)
        self.assertEqual(car.calls[-1], ("drive", 0))

    def test_rejects_unsafe_arguments(self):
        with contextlib.redirect_stderr(io.StringIO()):
            for argv in (["--angle", "40"], ["--duty", "60"], ["--seconds", "60"], ["--radius-cm", "0"],
                         ["--dry", "--angle", "54"],          # 90-based full lock: steer -0.89 at centre 94
                         ["--dry", "--angle", "131"], ["--dry", "--steer", "0.9"], ["--dry", "--steer", "-1"],
                         ["--dry", "--steer", "nan"]):
                with self.subTest(argv=argv), self.assertRaises(SystemExit):
                    main(argv, mapping=MAPPING_1203, steer_at_max=0.8)

    def test_racing_range_follows_servo_center_and_steer_at_max(self):
        self.assertEqual(racing_angle_limits(94, 45, +1, 0.8), (58, 130))
        self.assertEqual(racing_angle_limits(94, 45, -1, 0.8), (58, 130))
        self.assertEqual(racing_angle_limits(90, 45, +1, 0.8), (54, 126))        # before 12/03
        self.assertEqual([servo_angle_for_steer(s, 94, 45, +1) for s in (-0.8, 0.8, -0.4, 0.4)],
                         [58, 130, 76, 112])
        self.assertEqual(servo_angle_for_steer(0.8, 94, 45, -1), 58)

    def test_dry_plan_uses_current_mapping(self):
        out = run_main(["--dry"])
        self.assertIn("Servo 58 deg -> Car.steer -0.80, expected to turn left", out)   # default: left full lock
        self.assertIn("steer -0.8 = servo 58, steer +0.8 = servo 130, steer -0.4 = servo 76, "
                      "steer +0.4 = servo 112", out)
        self.assertIn("Servo 130 deg -> Car.steer +0.80, expected to turn right", run_main(["--dry", "--steer", "0.8"]))
        self.assertIn("Servo 112 deg -> Car.steer +0.40", run_main(["--dry", "--steer", "0.4"]))
        self.assertIn("Servo 76 deg -> Car.steer -0.40", run_main(["--dry", "--angle", "76"]))
        self.assertIn("Servo 130 deg -> Car.steer -0.80, expected to turn left",
                      run_main(["--dry", "--steer", "-0.8"], mapping=(94, 45, -1)))

    def test_code_mapping_is_read_from_line_code(self):
        try:
            from racing.fusion.steering_circle import servo_mapping
            mapping = servo_mapping()
        except ImportError:
            self.skipTest("line_tracing_low_mount needs OpenCV / numpy")
        from racing.field.measurements import line_constants
        code = line_constants()
        self.assertEqual(mapping, (code["SERVO_CENTER"], code["STEER_RANGE"], code["STEER_DIR"]))
        self.assertIn("Servo mapping: SERVO_CENTER %g" % code["SERVO_CENTER"], run_main(["--dry"], mapping=None))

    def test_radius_mode_prints_angle(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            main(["--radius-cm", "40"])
        self.assertIn("0.423 rad", out.getvalue())


if __name__ == "__main__":
    unittest.main()
