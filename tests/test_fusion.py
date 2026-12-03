"""Hardware-free tests for the fusion racing controller and its simulator.

Simulator tests only show that the controller logic works on an idealised
example track. They are not evidence of real vehicle performance.
"""
import math
import unittest
from dataclasses import replace

from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState
from racing.fusion.controller import FusionController
from racing.fusion.params import FusionParams
from racing.fusion.sim import SimParams, Simulator, Track, example_segments


def measured_params() -> FusionParams:
    """Parameters with test values filled in for the [MEASURE] fields."""
    p = FusionParams()
    p.vehicle = replace(p.vehicle, max_steering_rad=0.45)   # test value, not measured
    p.ultrasonic = replace(p.ultrasonic, side_sensor_offset_m=0.07)
    return p


def ok(distance, t=1.0):
    return RangeSample(t, RangeStatus.OK, distance)


def timeout(t=1.0):
    return RangeSample(t, RangeStatus.TIMEOUT)


def missing():
    return RangeSample(0.0, RangeStatus.MISSING)


NO_CAMERA = TrackState(1.0)


def straight_camera(t=1.0, y=0.0):
    points = tuple((0.1 + 0.05 * k, y) for k in range(12))
    return TrackState(t, True, centerline=points, lateral_error_m=y, heading_error_rad=0.0,
                      curvature_inv_m=0.0, corner_distance_m=None, confidence=0.8)


def corner_camera(t=1.0, curvature=2.0):
    radius = 1 / abs(curvature)
    sign = 1 if curvature > 0 else -1
    points = []
    for k in range(1, 12):
        angle = 0.05 * k / radius
        points.append((0.05 + radius * math.sin(angle), sign * radius * (1 - math.cos(angle))))
    return TrackState(t, True, centerline=tuple(points), lateral_error_m=0.0, heading_error_rad=0.0,
                      curvature_inv_m=curvature, corner_distance_m=0.0, confidence=0.8)


class ParamsTest(unittest.TestCase):
    def test_defaults_need_measurements(self):
        p = FusionParams()
        self.assertEqual(p.track.width_m, 0.45)
        self.assertEqual(p.vehicle.wheelbase_m, 0.18)
        self.assertEqual(p.ultrasonic.side_sensor_offset_m, 0.075)
        # max_steering_rad: 12/03 estimate for the full servo range (see params.py).
        self.assertAlmostEqual(p.vehicle.max_steering_rad, 0.40)
        self.assertEqual(p.missing(), [])

    def test_measured_params_are_accepted(self):
        self.assertEqual(measured_params().problems(), [])

    def test_track_width_range(self):
        p = FusionParams()
        self.assertEqual((p.track.width_min_m, p.track.width_max_m), (0.40, 0.50))
        self.assertTrue(p.track.plausible(0.43))
        self.assertFalse(p.track.plausible(0.70))
        p = measured_params()
        p.track = replace(p.track, width_min_m=0.48)
        self.assertTrue(p.problems())

    def test_inconsistent_values_are_rejected(self):
        p = measured_params()
        p.ultrasonic = replace(p.ultrasonic, side_sensor_offset_m=0.3)
        with self.assertRaises(ValueError):
            FusionController(p)
        p = measured_params()
        p.speed = replace(p.speed, front_stop_m=0.7)
        with self.assertRaises(ValueError):
            FusionController(p)


class ControllerTest(unittest.TestCase):
    def setUp(self):
        self.c = FusionController(measured_params())

    def step(self, left, front, right, track=NO_CAMERA, t=1.0):
        return self.c.step(SensorData(left, front, right), track, t)

    def test_ultrasonic_centring_sign(self):
        # Closer to the right wall -> steer left (positive).
        self.assertGreater(self.step(ok(0.20), ok(1.0), ok(0.11)).steering_rad, 0)
        self.c.reset()
        self.assertLess(self.step(ok(0.11), ok(1.0), ok(0.20)).steering_rad, 0)

    def test_wide_but_normal_corridor_is_not_a_corner(self):
        # 0.48 m wide section (inside the 0.40-0.50 range), car centred.
        self.step(ok(0.17), ok(1.0), ok(0.17))
        self.assertEqual(self.c.debug.opening_side, 0)
        self.assertAlmostEqual(self.c.debug.offset_m, 0.0)
        # A side reading far beyond the widest corridor is an opening.
        self.c.reset()
        self.step(ok(0.60), ok(1.0), ok(0.17))
        self.assertEqual(self.c.debug.opening_side, 1)

    def test_camera_pure_pursuit_sign(self):
        self.assertGreater(self.step(missing(), ok(1.0), missing(), straight_camera(y=0.05)).steering_rad, 0)
        self.c.reset()
        self.assertLess(self.step(missing(), ok(1.0), missing(), straight_camera(y=-0.05)).steering_rad, 0)

    def test_no_guidance_stops(self):
        cmd = self.step(missing(), missing(), missing())
        self.assertEqual(cmd.motor_pwm, 0.0)

    def test_close_front_wall_stops(self):
        cmd = self.step(ok(0.15), ok(0.10), ok(0.15), straight_camera())
        self.assertEqual(cmd.motor_pwm, 0.0)
        self.assertEqual(self.c.debug.mode, "FRONT_STOP")

    def test_front_timeout_with_open_camera_keeps_moving(self):
        p = self.c.p.speed
        for k in range(30):
            cmd = self.step(ok(0.155, 1 + k * 0.03), timeout(1 + k * 0.03), ok(0.155, 1 + k * 0.03),
                            straight_camera(1 + k * 0.03), 1 + k * 0.03)
        self.assertGreater(cmd.motor_pwm, 0.0)
        self.assertLessEqual(cmd.motor_pwm, p.blind_front_pwm + 1e-9)

    def test_front_timeout_without_other_guidance_stops(self):
        cmd = self.step(missing(), timeout(), missing())
        self.assertEqual(cmd.motor_pwm, 0.0)

    def test_stale_readings_are_ignored(self):
        cmd = self.step(ok(0.15, t=0.0), ok(1.0, t=0.0), ok(0.15, t=0.0), straight_camera(t=0.0), t=1.0)
        self.assertEqual(cmd.motor_pwm, 0.0)

    def test_ultrasonic_turn_towards_opening_and_hold(self):
        # Left wall opened (corner to the left), front wall approaching.
        cmd = self.step(ok(1.2), ok(0.40), ok(0.15), t=1.0)
        self.assertEqual(self.c.debug.turn_dir, 1)
        self.assertGreater(cmd.steering_rad, 0)
        # Front between turn and release distances: keep turning left even if
        # the sides now look like a normal corridor.
        self.step(ok(0.16), ok(0.60), ok(0.15), t=1.05)
        self.assertEqual(self.c.debug.turn_dir, 1)
        # Front opened: release the turn.
        self.step(ok(0.16), ok(1.0), ok(0.15), t=1.10)
        self.assertEqual(self.c.debug.turn_dir, 0)

    def test_camera_corner_memory(self):
        self.step(ok(0.155), ok(1.0), ok(0.155), corner_camera(curvature=2.0), t=1.0)
        self.assertEqual(self.c.debug.mode, "FUSION_CORNER")
        cmd = self.step(ok(0.155, 1.1), ok(1.0, 1.1), ok(0.155, 1.1), TrackState(1.1), t=1.1)
        self.assertEqual(self.c.debug.mode, "MEMORY_TURN")
        self.assertGreater(cmd.steering_rad, 0)

    def test_outputs_stay_in_range(self):
        p = self.c.p
        cases = [(ok(0.01), ok(0.5), ok(1.4)), (ok(1.4), timeout(), ok(0.01)), (missing(), ok(0.3), ok(0.2))]
        for t, (l, f, r) in enumerate(cases):
            cmd = self.step(l, f, r, corner_camera(curvature=-3.0), t=1.0)
            self.assertGreaterEqual(cmd.motor_pwm, 0.0)
            self.assertLessEqual(abs(cmd.steering_rad), p.vehicle.max_steering_rad + 1e-9)

    def test_motor_command_ramps_up(self):
        first = self.step(ok(0.155), ok(1.4), ok(0.155), straight_camera(), t=1.0)
        second = self.step(ok(0.155, 1.03), ok(1.4, 1.03), ok(0.155, 1.03), straight_camera(1.03), t=1.03)
        self.assertEqual(first.motor_pwm, 0.0)
        self.assertLessEqual(second.motor_pwm, self.c.p.speed.max_accel_per_s * 0.03 + 1e-9)


class SimulatorTest(unittest.TestCase):
    def test_example_track_is_closed(self):
        track = Track(example_segments(), 0.45)
        self.assertLess(track.closure_error_m, 1e-9)
        self.assertLess(abs(track.closure_heading_rad), 1e-9)

    def test_side_sensor_reads_wall_distance_when_centred(self):
        sim = Simulator(SimParams(us_noise_m=0.0))
        reading = sim._ultrasonic(0.3, 0.0, 0.0, 30, 0, 0.0)
        self.assertEqual(reading.status, RangeStatus.OK)
        self.assertAlmostEqual(reading.distance_m, 0.45 / 2 - SimParams().side_sensor_offset_m, places=3)

    def test_simulated_three_laps_without_collision(self):
        result = Simulator(SimParams()).run(laps=3)
        self.assertTrue(result.finished, result.stop_reason)
        self.assertEqual(result.collisions, 0)

    def test_simulated_varying_width_without_collision(self):
        result = Simulator(SimParams(), track_width_m=0.40, track_width_max_m=0.50).run(laps=3)
        self.assertTrue(result.finished, result.stop_reason)
        self.assertEqual(result.collisions, 0)

    def test_ultrasonic_only_varying_width_does_not_collide(self):
        result = Simulator(SimParams(camera_enabled=False), track_width_m=0.40,
                           track_width_max_m=0.50).run(laps=1, max_time_s=40)
        self.assertEqual(result.collisions, 0)

    def test_ultrasonic_only_narrow_track_does_not_collide(self):
        result = Simulator(SimParams(camera_enabled=False), track_width_m=0.40).run(laps=1, max_time_s=40)
        self.assertEqual(result.collisions, 0)


if __name__ == "__main__":
    unittest.main()
