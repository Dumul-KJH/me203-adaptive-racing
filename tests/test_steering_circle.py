"""Hardware-free tests for the steering circle measurement tool."""
import contextlib
import io
import math
import unittest

from racing.fusion.steering_circle import (drive_circle, expected_turn, main, steer_for_servo_angle,
                                           wheel_angle_from_radius)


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
            for argv in (["--angle", "40"], ["--duty", "60"], ["--seconds", "60"], ["--radius-cm", "0"]):
                with self.assertRaises(SystemExit):
                    main(argv)

    def test_radius_mode_prints_angle(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            main(["--radius-cm", "40"])
        self.assertIn("0.423 rad", out.getvalue())


if __name__ == "__main__":
    unittest.main()
