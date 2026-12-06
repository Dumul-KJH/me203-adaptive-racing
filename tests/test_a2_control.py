"""Synthetic geometry only: no values in this module describe the real RC car."""
from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest

from racing.control.config import ControllerConfig
from racing.control.controller import RacingController
from racing.control.pure_pursuit import lookahead_point, steering
from racing.control.safety import SafetyController
from racing.control.wall_following import WallFollower, wall_geometry
from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, TrackState, STOP_REQUEST

FIXTURE = Path(__file__).parent / 'fixtures' / 'a2_simulation.json'


def config(**changes):
    return replace(ControllerConfig.from_json(FIXTURE), **changes)


def sensors(left=.3, front=1., right=.3, t=1.):
    def sample(value):
        return RangeSample(t, RangeStatus.OK, value)
    return SensorData(sample(left), sample(front), sample(right))


def path(y=0., t=1.):
    return TrackState(t, True, centerline=((.1, 0.), (.4, y), (.8, y)), confidence=.8)


def unavailable(t=1.):
    return TrackState(t)


class WallTests(unittest.TestCase):
    def test_straight(self):
        out = RacingController(config()).step(sensors(), unavailable(), 1.)
        self.assertGreater(out.motor_pwm, 0)
        self.assertEqual(out.steering_rad, 0)

    def test_left_and_right_displacement(self):
        # Near left wall -> target to right -> negative steering.
        for left, right, sign in ((.2, .4, -1), (.4, .2, 1)):
            with self.subTest(sign=sign):
                out = RacingController(config()).step(sensors(left=left, right=right), unavailable(), 1.)
                self.assertGreater(sign * out.steering_rad, 0)

    def test_asymmetric_mount_and_target(self):
        c = config(left_sensor_y_m=.06, right_sensor_y_m=-.1)
        s = sensors(left=.34, right=.3)
        self.assertAlmostEqual(wall_geometry(s, c)[0], 0)
        c = replace(c, target_lateral_m=.03)
        self.assertAlmostEqual(WallFollower(c).step(s), .03)

    def test_derivative_uses_new_measurements(self):
        w = WallFollower(config(kp=0, derivative_filter_tau_s=0))
        self.assertEqual(w.step(sensors()), 0)
        s = sensors(left=.32, right=.28, t=1.1)
        self.assertAlmostEqual(w.step(s), .02)
        self.assertAlmostEqual(w.step(s), .02)  # Repeated sample: no artificial zero derivative.
        partial = replace(s, left=RangeSample(1.2, RangeStatus.OK, .34))
        self.assertAlmostEqual(w.step(partial), .02)

    def test_pd_clamp(self):
        out = RacingController(config(kp=100)).step(sensors(left=.4, right=.2), unavailable(), 1.)
        self.assertEqual(out.steering_rad, config().max_steering_rad)

    def test_ambiguous_corner(self):
        for s in (sensors(front=.5), sensors(left=1., right=1.), sensors(left=.8)):
            self.assertEqual(RacingController(config()).step(s, unavailable(), 1.), STOP_REQUEST)

    def test_camera_turn_selects_camera_control(self):
        ctrl = RacingController(config())
        self.assertGreater(ctrl.step(sensors(), path(.4), 1.).motor_pwm, 0)
        self.assertEqual(ctrl.last_reason, 'pure_pursuit')


class PursuitTests(unittest.TestCase):
    def test_straight_and_turn_signs(self):
        c = config(mode='pure_pursuit')
        for y in (0., .15, -.15):
            out = RacingController(c).step(sensors(), path(y), 1.)
            self.assertGreater(out.motor_pwm, 0)
            if y == 0:
                self.assertEqual(out.steering_rad, 0)
            else:
                self.assertGreater(y * out.steering_rad, 0)

    def test_interpolated_lookahead_and_formula(self):
        t = path(.2)
        c = config(mode='pure_pursuit')
        x, y = lookahead_point(t.centerline, .5)
        self.assertAlmostEqual(math.hypot(x, y), .5)
        self.assertAlmostEqual(steering(t, c), math.atan2(2 * .2 * y, .25))

    def test_sharp_corner_clamps_and_slows(self):
        c = config(mode='pure_pursuit', wheelbase_m=.27)
        out = RacingController(c).step(sensors(), path(.45), 1.)
        self.assertEqual(out.steering_rad, c.max_steering_rad)
        self.assertEqual(out.motor_pwm, c.cautious_pwm)

    def test_unsupported_geometry_stops(self):
        cases = (((.1, 0.),), ((.1, 0.), (.2, .1)), ((.6, 0.), (.8, 0.)),
                 ((-.1, 0.), (.8, 0.)))
        for points in cases:
            with self.subTest(points=points):
                t = TrackState(1., True, centerline=points)
                self.assertEqual(RacingController(config(mode='pure_pursuit')).step(sensors(), t, 1.), STOP_REQUEST)

    def test_camera_failure_default_stop_optional_fallback(self):
        c = config(mode='pure_pursuit')
        self.assertEqual(RacingController(c).step(sensors(), unavailable(), 1.), STOP_REQUEST)
        c = replace(c, allow_wall_fallback=True)
        out = RacingController(c).step(sensors(), unavailable(), 1.)
        self.assertEqual(out.motor_pwm, c.cautious_pwm)
        self.assertEqual(RacingController(c).step(sensors(front=.5), unavailable(), 1.), STOP_REQUEST)

    def test_stale_and_future_camera(self):
        for t in (0., 2.):
            self.assertEqual(RacingController(config(mode='pure_pursuit')).step(sensors(), path(t=t), 1.), STOP_REQUEST)

    def test_disagreement(self):
        for t in (replace(path(), lateral_error_m=.5),
                  TrackState(1., True, centerline=((.1, .4), (.6, .4)))):
            self.assertEqual(RacingController(config(mode='pure_pursuit')).step(sensors(), t, 1.), STOP_REQUEST)

    def test_side_risk_stops_toward_wall_allows_away(self):
        c = config(mode='pure_pursuit')
        near_left = sensors(left=.12)
        self.assertEqual(RacingController(c).step(near_left, path(.15), 1.), STOP_REQUEST)
        out = RacingController(c).step(near_left, path(-.15), 1.)
        self.assertLess(out.steering_rad, 0)
        self.assertEqual(out.motor_pwm, c.cautious_pwm)


class SafetyTests(unittest.TestCase):
    def test_front_obstacle_and_approach(self):
        c = config(mode='pure_pursuit')
        self.assertEqual(RacingController(c).step(sensors(front=.18), path(), 1.), STOP_REQUEST)
        out = RacingController(c).step(sensors(front=.3), path(), 1.)
        self.assertEqual(out.motor_pwm, c.cautious_pwm)

    def test_body_clearance_uses_sensor_offsets(self):
        c = config(front_sensor_x_m=.1)
        self.assertEqual(RacingController(c).step(sensors(front=.3), unavailable(), 1.), STOP_REQUEST)
        for kw in ({'left': .05}, {'right': .05}):
            self.assertEqual(RacingController(config()).step(sensors(**kw), unavailable(), 1.), STOP_REQUEST)

    def test_every_sensor_failure_status_in_both_modes(self):
        for mode in ('wall', 'pure_pursuit'):
            for name in ('left', 'front', 'right'):
                for status in (RangeStatus.TIMEOUT, RangeStatus.INVALID, RangeStatus.MISSING):
                    with self.subTest(mode=mode, name=name, status=status):
                        s = replace(sensors(), **{name: RangeSample(1., status)})
                        self.assertEqual(RacingController(config(mode=mode)).step(s, path(), 1.), STOP_REQUEST)

    def test_every_sensor_age_and_future_timestamp(self):
        for name in ('left', 'front', 'right'):
            for t in (0., 2.):
                s = replace(sensors(), **{name: RangeSample(t, RangeStatus.OK, .3)})
                self.assertEqual(RacingController(config()).step(s, unavailable(), 1.), STOP_REQUEST)

    def test_per_sensor_age_limits_and_pair_skew(self):
        c = config(front_max_age_s=.01)
        self.assertEqual(RacingController(c).step(sensors(), unavailable(), 1.02), STOP_REQUEST)
        s = replace(sensors(), left=RangeSample(.9, RangeStatus.OK, .3))
        self.assertEqual(RacingController(config()).step(s, unavailable(), 1.), STOP_REQUEST)

    def test_all_invalid_and_timeout_not_open_space(self):
        r = RangeSample(1., RangeStatus.TIMEOUT)
        self.assertEqual(RacingController(config()).step(SensorData(r, r, r), unavailable(), 1.), STOP_REQUEST)
        self.assertGreater(RacingController(config()).step(sensors(front=10.), unavailable(), 1.).motor_pwm, 0)

    def test_output_limits_and_reverse_forbidden(self):
        c = config()
        gate = SafetyController(c)
        self.assertEqual(gate.apply(ControlCommand(-.1, .2), sensors(), 1.), STOP_REQUEST)
        out = gate.apply(ControlCommand(1., 3.), sensors(), 1.)
        self.assertEqual(out.motor_pwm, c.max_pwm)
        self.assertEqual(out.steering_rad, c.max_steering_rad)

    def test_invalid_clock_and_loop_gap(self):
        for t in (float('nan'), float('inf')):
            self.assertEqual(RacingController(config()).step(sensors(), unavailable(), t), STOP_REQUEST)
        for t in (.9, 1., 1.5):
            ctrl = RacingController(config())
            ctrl.step(sensors(), unavailable(), 1.)
            self.assertEqual(ctrl.step(sensors(t=t), unavailable(t), t), STOP_REQUEST)

    def test_sensor_time_regression(self):
        ctrl = RacingController(config())
        ctrl.step(sensors(), unavailable(), 1.)
        self.assertEqual(ctrl.step(sensors(t=.99), unavailable(1.1), 1.1), STOP_REQUEST)

    def test_reset_and_stop_clear_derivative(self):
        ctrl = RacingController(config(kp=0, kd=1.))
        ctrl.step(sensors(), unavailable(), 1.)
        self.assertNotEqual(ctrl.step(sensors(left=.32, right=.28, t=1.1), unavailable(1.1), 1.1).steering_rad, 0)
        ctrl.reset()
        self.assertEqual(ctrl.step(sensors(left=.4, right=.2), unavailable(), 1.).steering_rad, 0)
        ctrl.step(sensors(front=.1, t=1.1), unavailable(1.1), 1.1)
        self.assertEqual(ctrl.step(sensors(left=.35, right=.25, t=1.2), unavailable(1.2), 1.2).steering_rad, 0)

    def test_unconfigured_and_malformed_input_stop(self):
        self.assertEqual(RacingController().step(sensors(), path(), 1.), STOP_REQUEST)
        self.assertEqual(RacingController(config()).step(None, None, 1.), STOP_REQUEST)


class ConfigTests(unittest.TestCase):
    def test_invalid_values(self):
        invalid = dict(wheelbase_m=None, width_m=-1, length_m=float('nan'), kp=-1,
                       kd=float('inf'), mode='auto', provenance='unknown',
                       max_pwm=1.1, cautious_pwm=-.1, max_steering_rad=2.,
                       front_stop_m=2., side_stop_m=.2, left_max_age_s=0,
                       allow_wall_fallback='true', right_sensor_y_m=.1,
                       target_lateral_m=1., lookahead_m=False)
        for name, value in invalid.items():
            with self.subTest(name=name), self.assertRaises(ValueError):
                config(**{name: value})

    def test_json_missing_and_extra_fields(self):
        for data in ({}, {**json.loads(FIXTURE.read_text()), 'gpio': 17}):
            with tempfile.TemporaryDirectory() as d:
                p = Path(d) / 'config.json'
                p.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    ControllerConfig.from_json(p)

    def test_hardware_cannot_be_enabled_by_profile_label(self):
        for provenance in ('simulation', 'measured'):
            c = config(provenance=provenance)
            with self.assertRaises(ValueError):
                c.require_hardware_ready()
            with self.assertRaises(ValueError):
                RacingController(c, execution='hardware')

    def test_existing_real_config_stays_unconfigured(self):
        p = FIXTURE.parents[2] / 'config' / 'example.json'
        self.assertFalse(json.loads(p.read_text())['hardware_enabled'])
        with self.assertRaises(ValueError):
            ControllerConfig.from_json(p)
