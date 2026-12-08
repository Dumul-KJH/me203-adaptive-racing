"""Hardware-free tests for racing.side_sonar (controller logic and offline simulation).

Simulation results are model results, not field results.
"""
import math
import types
import unittest
from dataclasses import replace

from racing.interfaces import RangeSample, RangeStatus
from racing.side_sonar.config import SIN60, SideSonarConfig, Tuning
from racing.side_sonar.controller import CORNER, STOP, STRAIGHT, SideSonarController, SideTracker
from racing.side_sonar.run import LapTimer
from racing.side_sonar.run import (build_config, check_line_constants, loop_period_message, loop_period_summary,
                                   parse_args)
from racing.side_sonar.sim import SimOptions, simulate
from racing.side_sonar.steering import SteeringMap
from racing.side_sonar.track import CourseGeometry

CFG = SideSonarConfig()
PERIOD = 0.036


def ok(t, d):
    return RangeSample(t, RangeStatus.OK, d)


def timeout(t):
    return RangeSample(t, RangeStatus.TIMEOUT)


def straight_ranges(lateral=0.0, width=0.45):
    """Exact +/-60 deg ranges on a straight corridor for a car parallel to the walls."""
    left = (width / 2 - 0.065 - lateral) / SIN60
    right = (width / 2 - 0.065 + lateral) / SIN60
    return left, right


class Driver:
    """Feeds alternating left/right readings like the Pi loop."""

    def __init__(self, controller, t=0.0):
        self.c, self.t, self.k = controller, t, 0
        self.left = self.right = None
        self.last = None

    def feed(self, left, right):
        """left/right: distance, 'timeout', or None (keep the old reading). One sensor per call."""
        name = "left" if self.k % 2 == 0 else "right"
        value = left if name == "left" else right
        if value is not None:
            sample = timeout(self.t) if value == "timeout" else ok(self.t, value)
            setattr(self, name, sample)
        self.last = self.c.step(self.t + 0.004, self.left, self.right)
        self.t += PERIOD
        self.k += 1
        return self.last

    def run(self, n, left, right):
        for _ in range(n):
            self.feed(left, right)
        return self.last


class SteeringMapTest(unittest.TestCase):
    def setUp(self):
        self.m = SteeringMap(CFG.servo, CFG.vehicle.wheelbase_m)

    def test_centre_is_93_4(self):
        self.assertEqual(self.m.curvature_to_steer(0.0), 0.0)
        self.assertAlmostEqual(self.m.steer_to_servo(0.0), 85.0)

    def test_full_lock_matches_measured_radii(self):
        left = self.m.curvature_to_steer(10.0)
        right = self.m.curvature_to_steer(-10.0)
        self.assertAlmostEqual(left, -40.0 / 45.0)       # 85 - 45: full lock at the servo limit
        self.assertAlmostEqual(self.m.steer_to_servo(left), 45.0)
        self.assertAlmostEqual(self.m.steer_to_servo(right), 135.0)
        self.assertAlmostEqual(right, 50.0 / 45.0)       # 135 - 85
        self.assertAlmostEqual(1 / self.m.steer_to_curvature(left), 0.364, places=6)
        self.assertAlmostEqual(-1 / self.m.steer_to_curvature(right), 0.365, places=6)

    def test_low_centre_keeps_full_lock_at_the_servo_limit(self):
        # Field 2026-12-08: centre 85 stopped the right lock at 130 deg (u = 1).
        m = SteeringMap(replace(CFG.servo, center_deg=85.0), CFG.vehicle.wheelbase_m)
        right = m.curvature_to_steer(-10.0)
        self.assertAlmostEqual(m.steer_to_servo(right), 135.0)
        self.assertAlmostEqual(right, 50.0 / 45.0)
        self.assertAlmostEqual(-1 / m.steer_to_curvature(right), 0.365, places=6)
        self.assertAlmostEqual(m.steer_to_servo(m.curvature_to_steer(10.0)), 45.0)

    def test_round_trip_and_sign(self):
        for k in (-2.5, -1.0, -0.2, 0.3, 1.5, 2.7):
            u = self.m.curvature_to_steer(k)
            self.assertAlmostEqual(self.m.steer_to_curvature(u), k, places=9)
            self.assertEqual(math.copysign(1, u), -math.copysign(1, k))   # left = negative steer


class SpeedModelTest(unittest.TestCase):
    def test_e2_speeds_and_time_constants(self):
        m = CFG.speed
        self.assertAlmostEqual(m.steady_speed(60), 0.795)
        self.assertAlmostEqual(m.steady_speed(80), 1.0325)     # E2: 1.03
        self.assertAlmostEqual(m.steady_speed(100), 1.27)
        self.assertEqual(m.steady_speed(0), 0.0)
        v = m.step(0.0, 100, m.accel_tau_s)
        self.assertAlmostEqual(v, 1.27 * (1 - math.exp(-1)))
        self.assertAlmostEqual(m.step(1.0, 0, m.coast_tau_s), math.exp(-1))
        self.assertEqual(m.step(0.03, 0, 0.1), 0.0)            # creeping to a stop
        self.assertAlmostEqual(m.coast_time(1.27, 1.27 / math.e), m.coast_tau_s)
        self.assertEqual(m.coast_time(0.8, 1.0), 0.0)


class PartialLockTest(unittest.TestCase):
    def test_measured_partial_point_bends_the_map(self):
        servo = replace(CFG.servo, left_partial=((22.5, 0.80),))
        m = SteeringMap(servo, CFG.vehicle.wheelbase_m)
        u = -22.5 / 45.0
        self.assertAlmostEqual(1 / m.steer_to_curvature(u), 0.80, places=9)
        self.assertAlmostEqual(m.curvature_to_steer(1 / 0.80), u, places=9)
        for k in (-2.0, 0.5, 1.0, 2.0, 2.7):
            self.assertAlmostEqual(m.steer_to_curvature(m.curvature_to_steer(k)), k, places=9)
        self.assertAlmostEqual(m.steer_to_servo(m.curvature_to_steer(10.0)), 45.0)   # full lock unchanged

    def test_bad_partial_points_rejected(self):
        with self.assertRaises(ValueError):
            SteeringMap(replace(CFG.servo, left_partial=((22.5, 0.30),)), CFG.vehicle.wheelbase_m)
        with self.assertRaises(ValueError):
            SteeringMap(replace(CFG.servo, right_partial=((50.0, 1.0),)), CFG.vehicle.wheelbase_m)


class SideTrackerTest(unittest.TestCase):
    def tracker(self, values, period=0.02):
        tr = SideTracker()
        for k, v in enumerate(values):
            tr.update(timeout(k * period) if v is None else ok(k * period, v))
        return tr, (len(values) - 1) * period

    def test_median_removes_single_spike(self):
        tr, now = self.tracker([0.169, 0.169, 0.315, 0.169])
        self.assertAlmostEqual(tr.filtered_distance(now, 0.2, 0.045), 0.169)
        tr, now = self.tracker([0.169, 0.169, 0.051])         # spike is the newest reading
        self.assertAlmostEqual(tr.filtered_distance(now, 0.2, 0.045), 0.169)

    def test_slow_updates_use_the_raw_reading(self):
        tr, now = self.tracker([0.169, 0.20], period=0.064)
        self.assertAlmostEqual(tr.filtered_distance(now, 0.2, 0.045), 0.20)

    def test_newest_must_be_an_echo(self):
        tr, now = self.tracker([0.169, 0.169, None])
        self.assertIsNone(tr.filtered_distance(now, 0.2, 0.045))

    def test_windowed_rate_smooths_cycle_slip(self):
        tr, now = self.tracker([0.169, 0.169, 0.169, 0.1647])  # one 4.3 mm step
        raw = tr.rate(now, 0.2)
        smooth = tr.rate(now, 0.2, window_s=0.065)
        self.assertAlmostEqual(raw, -0.215, places=3)
        self.assertLess(abs(smooth), abs(raw) / 2)
        tr, now = self.tracker([0.20, 0.19, 0.18, 0.17])       # a real approach is kept
        self.assertAlmostEqual(tr.rate(now, 0.2, window_s=0.065), -0.5, places=6)


class StraightTest(unittest.TestCase):
    def test_lateral_estimate_both_sides_and_width_independent(self):
        for width in (0.42, 0.45, 0.48):
            c = SideSonarController(CFG)
            left, right = straight_ranges(0.03, width)
            c.step(0.0, ok(0.0, left), ok(0.0, right))
            self.assertAlmostEqual(c.lateral_estimate(0.01), 0.03, places=9)

    def test_lateral_estimate_single_side_uses_nominal_width(self):
        c = SideSonarController(CFG)
        left, right = straight_ranges(-0.04)
        c.step(0.0, ok(0.0, left), timeout(0.0))
        self.assertAlmostEqual(c.lateral_estimate(0.01), -0.04, places=9)

    def test_steers_back_toward_target(self):
        c = SideSonarController(CFG)
        drv = Driver(c)
        d = drv.run(4, *straight_ranges(0.06))          # left of centre
        self.assertEqual(d.mode, STRAIGHT)
        self.assertLess(d.curvature, 0)                 # turn right
        self.assertGreater(d.steer, 0)
        c2 = SideSonarController(CFG)
        d2 = Driver(c2).run(4, *straight_ranges(-0.10))
        self.assertGreater(d2.curvature, 0)

    def test_lane_keep_step_only_steers(self):
        c = SideSonarController(CFG)
        left, right = straight_ranges(0.06)
        steer, lateral = c.lane_keep_step(0.0, ok(0.0, left), ok(0.0, right), 1.0)
        self.assertAlmostEqual(lateral, 0.06, places=9)
        self.assertGreater(steer, 0)                    # left of centre -> steer right
        self.assertEqual(c.mode, STRAIGHT)
        steer, lateral = c.lane_keep_step(0.5, timeout(0.5), timeout(0.5), 1.0)
        self.assertEqual((steer, lateral), (0.0, None))
        self.assertEqual(c.mode, STRAIGHT)              # no corner logic

    def test_unsettled_car_does_not_get_full_duty(self):
        d = Driver(SideSonarController(CFG)).run(6, *straight_ranges(0.08))
        self.assertLessEqual(d.duty_pct, CFG.tuning.approach_duty)


class CornerTest(unittest.TestCase):
    def straight(self, start_corner=1, n=20):
        c = SideSonarController(CFG, start_corner=start_corner, first_straight_m=0.0)
        drv = Driver(c)
        drv.run(n, *straight_ranges(-0.03))
        self.assertEqual(c.mode, STRAIGHT)
        return c, drv

    def test_launch_runs_max_duty_then_approach_duty(self):
        c = SideSonarController(CFG, launch_s=0.5)
        drv = Driver(c)
        d = drv.run(10, *straight_ranges(-0.03))         # 0.36 s
        self.assertEqual(d.duty_pct, CFG.tuning.max_duty)
        self.assertEqual(SideSonarController(CFG).step(0.0, None, None).duty_pct, CFG.tuning.corner_duty)
        drv.run(10, *straight_ranges(-0.03))             # 0.72 s: launch over
        self.assertLessEqual(drv.last.duty_pct, CFG.tuning.approach_duty)

    def test_launch_holds_the_first_right_wall_reading(self):
        # Hand-off 4 cm left of the lane centre: launch keeps that line, lane keeping would pull right.
        left0, right0 = straight_ranges(0.04)
        c = SideSonarController(CFG, launch_s=0.5)
        drv = Driver(c)
        d = drv.run(6, left0, right0)
        self.assertTrue(c.launching(drv.t))
        self.assertAlmostEqual(d.curvature, 0.0, places=6)
        self.assertLess(SideSonarController(CFG).step(0.0, ok(0.0, left0), ok(0.0, right0)).curvature, 0.0)
        # Drifting away from the right wall: steer back right (the left reading is not used).
        left_c, _ = straight_ranges(-0.10)
        _, right_far = straight_ranges(0.06)
        d = drv.run(4, left_c, right_far)
        self.assertLess(d.curvature, 0.0)
        self.assertEqual(d.duty_pct, CFG.tuning.max_duty)
        drv.run(10, left0, right0)                       # 0.72 s: launch over, lane keeping
        self.assertFalse(c.launching(drv.t))
        self.assertLess(drv.last.curvature, 0.0)

    def test_course_only_launch_is_straight(self):
        # Course only: placed aligned at the light; 0.5 s straight, wheels centred, no corner.
        left0, right0 = straight_ranges(0.04)
        c = SideSonarController(CFG, launch_s=0.5, launch_straight=True)
        drv = Driver(c)
        d = drv.run(6, left0, right0)
        self.assertTrue(c.launching(drv.t))
        self.assertEqual((d.duty_pct, d.curvature, d.reason), (CFG.tuning.max_duty, 0.0, "launch_straight"))
        _, right_far = straight_ranges(0.06)
        d = drv.run(4, 0.9, right_far)                   # left open, right wall drifting: still straight
        self.assertEqual((d.curvature, c.mode), (0.0, STRAIGHT))
        drv.run(10, left0, right0)                       # 0.72 s: launch over, lane keeping
        self.assertFalse(c.launching(drv.t))
        self.assertLess(drv.last.curvature, 0.0)

    def _launch_turn_run(self, rights, cfg=CFG):
        """Launch with a 10 deg left turn; feed right readings (left ignored). Returns the driver."""
        c = SideSonarController(cfg, launch_s=0.5, launch_turn_rad=math.radians(10))
        drv = Driver(c)
        left = straight_ranges(-0.03)[0]
        for r in rights:
            drv.feed(left, None)
            drv.feed(None, r)
        return c, drv

    def test_launch_turn_ends_when_moving_away_from_the_right_wall(self):
        # Base from one reading so the away readings arrive well before the dead-reckoned end.
        cfg = replace(CFG, tuning=replace(CFG.tuning, launch_init_samples=1))
        c, drv = self._launch_turn_run([0.070], cfg)
        drv.feed(None, None); drv.feed(None, 0.096)                    # +2.6 cm: 1 of 2
        self.assertEqual(drv.last.reason, "launch_turn")
        drv.feed(None, None); drv.feed(None, 0.097)                    # 2 in a row: hold this reading
        self.assertEqual(drv.last.reason, "launch_hold")
        self.assertAlmostEqual(c.launch_right_m, 0.097)
        self.assertLess(c.launch_turned, math.radians(10) * 0.8)       # ended by the wall, not the target

    def test_launch_turn_ends_at_once_when_closing_in_and_holds_the_base(self):
        c, drv = self._launch_turn_run([0.070, 0.071, 0.069])
        drv.feed(None, None); drv.feed(None, 0.058)                    # 1.2 cm closer: one reading is enough
        self.assertEqual(drv.last.reason, "launch_hold")
        self.assertIsNone(c.launch_right_m)                            # holds the base (mean of the first 3)
        self.assertAlmostEqual(sum(c.launch_init) / len(c.launch_init), 0.070)
        self.assertGreater(drv.last.curvature, 0.0)                    # steers left, away from the wall
        self.assertGreaterEqual(len(c.launch_init), 3)

    def test_no_corner_during_launch(self):
        # 2026-12-08: at the traffic light the left side is open; the launch entered C1 at 0.12 s.
        c = SideSonarController(CFG, launch_s=0.5)
        drv = Driver(c)
        right = straight_ranges(-0.03)[1]
        drv.run(12, 0.9, right)                          # 0.43 s, left open the whole time
        self.assertEqual(c.mode, STRAIGHT)
        self.assertEqual(drv.last.duty_pct, CFG.tuning.max_duty)
        drv.run(20, 0.9, right)                          # after the launch: normal corner logic
        self.assertEqual(c.mode, CORNER)

    def test_launch_first_turns_by_the_line_stage_heading_then_holds_the_right_wall(self):
        turn = math.radians(16)                          # tape 16 deg left of the car at the red light
        c = SideSonarController(CFG, launch_s=0.5, launch_turn_rad=turn)
        drv = Driver(c)
        left, right = straight_ranges(-0.03)
        d = drv.feed(left, right)
        wheelbase = CFG.vehicle.wheelbase_m
        self.assertAlmostEqual(d.curvature, math.tan(turn) / wheelbase)      # wheels along the tape
        self.assertEqual((d.duty_pct, d.reason), (CFG.tuning.max_duty, "launch_turn"))
        while drv.last.reason == "launch_turn":
            drv.feed(left, right)
        self.assertGreaterEqual(c.launch_turned, turn)
        self.assertLess(drv.t, 0.5)
        self.assertEqual(drv.last.reason, "launch_hold")
        with self.assertRaises(ValueError):
            SideSonarController(CFG, launch_turn_rad=math.radians(50))

    def test_far_echo_on_expected_side_enters_after_one_reading(self):
        c, drv = self.straight()
        right = straight_ranges(-0.03)[1]
        if drv.k % 2:
            drv.feed(None, right)
        d = drv.feed(0.8, right)
        self.assertEqual(d.mode, CORNER)
        self.assertEqual(d.corner, 1)
        self.assertGreater(d.curvature, 0)
        self.assertEqual(d.duty_pct, 0.0)               # entry braking from speed

    def test_single_timeout_is_not_a_corner(self):
        c, drv = self.straight()
        right = straight_ranges(-0.03)[1]
        if drv.k % 2:
            drv.feed(None, right)
        drv.feed("timeout", right)
        drv.feed(None, right)
        self.assertEqual(c.mode, STRAIGHT)

    def test_timeout_corner_needs_the_timeout_count(self):
        c, drv = self.straight()
        right = straight_ranges(-0.03)[1]
        left_timeouts = 0
        while c.mode == STRAIGHT and left_timeouts < 10:
            if drv.k % 2 == 0:
                left_timeouts += 1
            drv.feed("timeout", right)
        self.assertEqual(c.mode, CORNER)
        self.assertEqual(left_timeouts, CFG.tuning.open_samples_timeout)

    def test_timeout_corner_rejected_early_on_a_long_straight(self):
        c = SideSonarController(CFG, start_corner=2, first_straight_m=3.04)   # long straight ahead
        drv = Driver(c)
        drv.run(4, *straight_ranges(-0.03))
        right = straight_ranges(-0.03)[1]
        drv.run(10, "timeout", right)
        self.assertEqual(c.mode, STRAIGHT)

    def test_first_straight_after_line_tracing_has_no_distance_prior(self):
        c = SideSonarController(CFG, start_corner=2)    # default: distance to C2 unknown
        drv = Driver(c)
        d = drv.run(4, *straight_ranges(-0.03))
        self.assertLessEqual(d.duty_pct, CFG.tuning.approach_duty)
        right = straight_ranges(-0.03)[1]
        drv.run(10, "timeout", right)
        self.assertEqual(c.mode, CORNER)                # TIMEOUT corner accepted at once

    def test_single_near_far_reading_does_not_enter(self):
        # Field 2026-12-08: one 0.365 m reading on a straight entered C2 early.
        c, drv = self.straight()
        right = straight_ranges(-0.03)[1]
        drv.feed(0.365, right)
        drv.feed(0.365, right)
        left = straight_ranges(-0.03)[0]
        drv.run(4, left, right)
        self.assertEqual(c.mode, STRAIGHT)
        drv.feed(0.75, right)                           # a real opening: one far echo
        self.assertEqual(c.mode, CORNER)

    def test_wall_glitch_entry_is_cancelled(self):
        # Field 2026-12-08: 0.63 / 0.45 m on the long straight, then the wall again.
        c, drv = self.straight()
        left, right = straight_ranges(-0.03)
        drv.feed(0.63, right)
        self.assertEqual(c.mode, CORNER)
        drv.feed(0.45, right)
        d = drv.run(6, left, right)
        self.assertEqual(c.mode, STRAIGHT)
        self.assertEqual((c.corners_done, d.next_corner), (0, 1))
        events = []
        for _ in range(2):
            events.append(drv.feed(0.8, right).event)
        self.assertEqual(c.mode, CORNER)                # the real opening still enters C1
        self.assertEqual(c.corner_number, 1)

    def test_real_corner_is_not_cancelled(self):
        c, drv = self.straight()
        right = straight_ranges(-0.03)[1]
        drv.run(40, "timeout", right)                   # turning: inner open, outer wall
        self.assertEqual(c.mode, CORNER)
        self.assertGreater(c.corner_turn, math.radians(CFG.tuning.cancel_max_turn_deg))
        drv.run(4, 0.2, right)                          # inner wall back after the turn
        self.assertEqual(c.mode, STRAIGHT)
        self.assertEqual(c.corners_done, 1)

    def test_outer_contact_keeps_full_lock(self):
        # Field 2026-12-08 (C5): at 2-5 cm the outer echo became timeouts and single far
        # readings; the turn must not loosen on those.
        c, drv = self.straight()
        drv.run(30, "timeout", 0.12)                    # in C1 (left), outer = right
        self.assertEqual(c.mode, CORNER)
        full = c.map.max_left_curvature
        drv.run(4, "timeout", 0.03)
        self.assertAlmostEqual(drv.last.curvature, full)
        for right in (0.55, "timeout", "timeout", "timeout"):
            drv.feed("timeout", None)
            d = drv.feed("timeout", right)
            self.assertAlmostEqual(d.curvature, full)
        drv.run(30, "timeout", 0.12)                    # guard released: normal gap control
        self.assertLess(drv.last.curvature, full)

    def test_outer_far_reading_without_contact_still_loosens(self):
        c, drv = self.straight()
        drv.run(30, "timeout", 0.12)
        drv.run(4, "timeout", 0.25)                     # far from the outer wall: turn less
        self.assertLess(drv.last.curvature, CFG.tuning.corner_feedforward)

    def test_unexpected_side_needs_more_evidence(self):
        c, drv = self.straight()                        # next corner C1 is a left
        left = straight_ranges(-0.03)[0]
        drv.run(4, left, 0.8)                           # 2 right readings
        self.assertEqual(c.mode, STRAIGHT)
        drv.run(6, left, 0.8)
        self.assertEqual(c.mode, CORNER)
        self.assertEqual(c.corner_dir, -1)
        self.assertEqual(c.corner_number, 5)            # the only right bend re-anchors the order

    def test_exit_when_inner_wall_returns(self):
        c, drv = self.straight()
        drv.run(2, 0.8, 0.12)
        self.assertEqual(c.mode, CORNER)
        drv.run(14, 0.6, 0.10)                          # inside the bend
        self.assertEqual(c.mode, CORNER)
        events = [drv.feed(0.20, 0.15).event for _ in range(6)]
        d = drv.last
        self.assertEqual(c.mode, STRAIGHT)
        self.assertEqual(sum("corner_exit" in e for e in events), 1)
        self.assertEqual(c.corners_done, 1)
        self.assertEqual(d.next_corner, 2)

    def test_outer_gap_regulation(self):
        c, drv = self.straight()
        drv.run(2, 0.8, 0.12)
        drv.run(12, 0.6, 0.10)
        mid = c.corner_magnitude
        drv.run(4, 0.6, 0.05)                           # drifting toward the outer wall
        self.assertGreater(c.corner_magnitude, mid)
        drv.run(8, 0.6, 0.20)                           # far from the outer wall
        self.assertLess(c.corner_magnitude, mid)

    def test_s_bend_hands_over_to_right_corner(self):
        c, drv = self.straight(start_corner=4)
        drv.run(2, 0.8, 0.12)
        self.assertEqual((c.mode, c.corner_number), (CORNER, 4))
        drv.run(14, 0.25, 0.10)                         # inner wall seen early: no exit before the S
        self.assertEqual((c.mode, c.corner_number), (CORNER, 4))
        drv.run(4, 0.20, 0.8)                           # outer of C4 opens = inner of C5
        self.assertEqual((c.mode, c.corner_number, c.corner_dir), (CORNER, 5, -1))
        self.assertLessEqual(c.last_curvature, -CFG.tuning.handover_curvature + 1e-9)
        self.assertEqual(c.last_duty, CFG.tuning.corner_duty_by_corner[4])   # no braking in the S

    def test_s_handover_on_timeouts_needs_the_timeout_count(self):
        need = CFG.tuning.open_samples_timeout
        c, drv = self.straight(start_corner=4)
        drv.run(2, 0.8, 0.12)
        drv.run(14, 0.25, 0.10)
        drv.run(2 * (need - 1), 0.25, "timeout")       # fewer right TIMEOUTs: may be dropped echoes
        self.assertEqual(c.corner_number, 4)
        drv.run(2, 0.25, "timeout")                     # the last one confirms the opening
        self.assertEqual((c.corner_number, c.corner_dir), (5, -1))

    def test_s_handover_after_growing_outer_range_needs_two_timeouts(self):
        c, drv = self.straight(start_corner=4)
        drv.run(2, 0.8, 0.12)
        drv.run(14, 0.25, 0.10)
        drv.run(2, 0.25, 0.14)
        drv.run(2, 0.25, 0.18)                          # outer wall falling away
        drv.run(4, 0.25, "timeout")
        self.assertEqual((c.corner_number, c.corner_dir), (5, -1))

    def test_s_early_handover_when_outer_wall_falls_away(self):
        # Field 2026-12-08: inner beam on the C5 outer wall, then the right range grew
        # 0.12 -> 0.17 -> 0.20 m well before the opening.
        for early_m, expected in ((CFG.tuning.s_early_outer_m, 5), (None, 4)):
            cfg = replace(CFG, tuning=replace(CFG.tuning, s_early_outer_m=early_m))
            c = SideSonarController(cfg, start_corner=4, first_straight_m=0.0)
            drv = Driver(c)
            drv.run(20, *straight_ranges(-0.03))
            drv.run(2, 0.8, 0.12)
            drv.run(14, 0.25, 0.10)                     # inner beam on the next outer wall
            self.assertEqual(c.corner_number, 4)
            drv.run(4, 0.25, 0.20)                      # right wall falling away, no opening yet
            self.assertEqual(c.corner_number, expected)

    def test_right_corner_before_long_straight_exits_normally(self):
        # C5 (right) is followed by C6 (left) only after a long straight: not an S bend.
        c, drv = self.straight(start_corner=4)
        drv.run(2, 0.8, 0.12)
        drv.run(14, 0.25, 0.10)
        drv.run(4, 0.20, 0.8)
        self.assertEqual(c.corner_number, 5)
        drv.run(12, 0.12, 0.6)                          # inside C5: left is the outer side
        self.assertEqual((c.mode, c.corner_number), (CORNER, 5))
        drv.run(4, 0.15, 0.20)                          # right (inner) wall back = straight ahead
        self.assertEqual(c.mode, STRAIGHT)
        self.assertEqual(c.corners_done, 2)               # C4 and C5 since the start
        self.assertEqual(drv.last.next_corner, 6)

    def test_corner_duty_per_corner(self):
        c, drv = self.straight(start_corner=4)
        drv.run(10, 0.8, 0.12)
        self.assertEqual(c.last_duty, CFG.tuning.corner_duty_by_corner[3])


class SafetyTest(unittest.TestCase):
    def test_blind_stop(self):
        c = SideSonarController(CFG)
        c.step(0.0, ok(0.0, 0.18), ok(0.0, 0.18))
        bad = RangeSample(0.6, RangeStatus.INVALID)
        d = c.step(0.6, bad, bad)
        self.assertEqual((d.mode, d.reason, d.duty_pct), (STOP, "blind", 0.0))
        self.assertEqual(c.step(0.7, ok(0.7, 0.18), ok(0.7, 0.18)).mode, STOP)   # latched

    def test_contact_does_not_stop_by_default(self):
        c = SideSonarController(CFG)
        self.assertNotEqual(c.step(0.0, ok(0.0, 0.025), ok(0.0, 0.30)).mode, STOP)
        strict = replace(CFG, tuning=replace(CFG.tuning, contact_stop=True))
        self.assertEqual(SideSonarController(strict).step(0.0, ok(0.0, 0.025), ok(0.0, 0.30)).reason,
                         "contact_left")

    def test_corner_timeout_stops(self):
        c = SideSonarController(CFG, first_straight_m=0.0)
        drv = Driver(c)
        drv.run(20, *straight_ranges())
        d = drv.run(int(CFG.tuning.max_corner_s / PERIOD) + 10, 0.8, 0.10)
        self.assertEqual((d.mode, d.reason), (STOP, "corner_timeout"))

    def test_finish_after_corners(self):
        c = SideSonarController(CFG, finish_after_corners=1, finish_straight_s=0.2, first_straight_m=0.0)
        drv = Driver(c)
        drv.run(20, *straight_ranges())
        drv.run(16, 0.8, 0.10)
        d = drv.run(20, *straight_ranges())
        self.assertEqual((d.mode, d.reason), (STOP, "finished"))
        self.assertEqual(d.duty_pct, 0.0)
        d = drv.run(4, *straight_ranges(lateral=0.08))  # drifted left while coasting out
        self.assertEqual((d.mode, d.duty_pct), (STOP, 0.0))
        self.assertLess(d.curvature, 0.0)               # still steers back toward the lane

    def test_invalid_config_rejected(self):
        with self.assertRaises(ValueError):
            SideSonarController(replace(CFG, tuning=replace(CFG.tuning, corner_duty_by_corner=(40.0,))))
        with self.assertRaises(ValueError):
            SideSonarController(CFG, start_corner=7)
        self.assertEqual(CFG.problems(), [])


class SimulationTest(unittest.TestCase):
    """Closed-loop model runs (sensor/servo/speed models are assumptions)."""

    def test_default_profile_one_lap_nominal_geometry(self):
        r = simulate(CFG, CourseGeometry(), SimOptions(seed=1, laps=1))
        self.assertFalse(r.collided, r.events[-3:])
        self.assertEqual(r.completed_laps, 1)
        # At race duties the 0.78 m top straight can end before the 0.5 s finish delay,
        # so the car may already be in C1 of the next lap when it stops.
        self.assertIn(r.corners, (6, 7))
        self.assertGreater(r.min_clearance_m, 0.01)

    def test_sketch_geometry_one_lap(self):
        r = simulate(CFG, CourseGeometry(corner_radius_m=0.38, s_radius_m=0.39, width_m=0.48),
                     SimOptions(seed=2, laps=1))
        self.assertFalse(r.collided, r.events[-3:])
        self.assertEqual(r.completed_laps, 1)

    def test_track_closes(self):
        for geo in (CourseGeometry(), CourseGeometry(corner_radius_m=0.38, s_radius_m=0.39)):
            track = geo.build()
            self.assertTrue(track.closed)
            self.assertAlmostEqual(track.length, geo.labels_by_distance()[-1][1], delta=0.05)


class SweepTest(unittest.TestCase):
    def test_duty_and_option_arguments(self):
        from racing.side_sonar.sweep import build_opts, build_tune, parse_args
        args = parse_args(["--corner-duty", "80", "--s-duty", "60", "--approach-duty", "85",
                           "--tune", '{"s_unwind_curvature": null}', "--opt", "noise_std_m=0.01",
                           "--stress", "to10"])
        tune = build_tune(args)
        self.assertEqual(tune["corner_duty_by_corner"], (80, 80, 80, 60, 60, 80))
        self.assertEqual((tune["approach_duty"], tune["s_unwind_curvature"]), (85, None))
        self.assertEqual(build_opts(args, "to10"), {"timeout_probability": 0.10, "noise_std_m": 0.01})

    def test_single_case_in_process(self):
        from racing.side_sonar.sweep import evaluate, summarize
        results = evaluate({}, {}, geometries=((0.345, 0.345, 0.45),), seeds=(1,), workers=1)
        s = summarize(results)
        self.assertEqual((s["cases"], s["failed"]), (1, 0))
        self.assertGreater(s["mean_lap_s"], 0)


class RunnerTest(unittest.TestCase):
    def test_duty_overrides(self):
        cfg = build_config(parse_args(["--corner-duty", "45", "--s-duty", "28", "--straight-duty", "80",
                                       "--battery-v", "12"]))
        self.assertEqual(cfg.tuning.corner_duty_by_corner, (45, 45, 45, 28, 28, 45))
        self.assertEqual(cfg.tuning.straight_duty, 80)
        self.assertEqual(cfg, build_config(parse_args(["--corner-duty", "45", "--s-duty", "28",
                                                       "--straight-duty", "80", "--battery-v", "12"])))
        self.assertEqual(build_config(parse_args([])).servo.center_deg, 85.0)

    def test_12v_is_the_backup_and_13v_keeps_corner_speeds(self):
        argv = ["--straight-duty", "100", "--approach-duty", "100", "--corner-duty", "100", "--s-duty", "80"]
        v12 = build_config(parse_args(argv + ["--battery-v", "12"]))
        v13 = build_config(parse_args(argv + ["--battery-v", "13"]))
        self.assertEqual(v12.speed, CFG.speed)                            # untouched 12 V setup
        self.assertEqual(v12.tuning.corner_duty_by_corner, (100, 100, 100, 80, 80, 100))
        k = 12 / 13
        for d12, d13 in zip(v12.tuning.corner_duty_by_corner, v13.tuning.corner_duty_by_corner):
            self.assertAlmostEqual(d13, d12 * k)                          # same mean motor voltage
        self.assertAlmostEqual(v13.tuning.approach_duty, 100 * k)
        self.assertEqual((v13.tuning.straight_duty, v13.tuning.max_duty), (100, 100))   # straights use 13 V
        self.assertAlmostEqual(v13.speed.steady_speed(80 * k), v12.speed.steady_speed(80))
        self.assertGreater(v13.speed.steady_speed(100), v12.speed.steady_speed(100))
        SideSonarController(v13)                                          # valid config
        with self.assertRaises(SystemExit):
            parse_args(["--battery-v", "24"])

    def test_14v_hands_the_s_bend_over_earlier(self):
        from racing.side_sonar.run import DEFAULT_BATTERY_V
        self.assertIn(DEFAULT_BATTERY_V, (13.0, 14.0))                    # 13 V / 14 V course-only versions
        self.assertEqual(parse_args([]).battery_v, DEFAULT_BATTERY_V)
        argv = ["--straight-duty", "100", "--approach-duty", "100", "--corner-duty", "100", "--s-duty", "80"]
        v13 = build_config(parse_args(argv + ["--battery-v", "13"]))
        v14 = build_config(parse_args(argv + ["--battery-v", "14"]))
        self.assertEqual(v14.speed.battery_v, 14.0)
        for d, d13 in zip(v14.tuning.corner_duty_by_corner, v13.tuning.corner_duty_by_corner):
            self.assertAlmostEqual(d, d13 * 13 / 14)                      # still 12 V corner speeds
        self.assertEqual((v13.tuning.s_early_outer_m, v13.tuning.s_early_min_turn_deg),
                         (CFG.tuning.s_early_outer_m, CFG.tuning.s_early_min_turn_deg))   # 13 V backup
        self.assertEqual((v14.tuning.s_early_outer_m, v14.tuning.s_early_min_turn_deg), (0.15, 40.0))
        self.assertEqual(v14.tuning.s_unwind_curvature, 0.7)
        self.assertGreater(v14.speed.steady_speed(100), v13.speed.steady_speed(100))
        tuned = build_config(parse_args(argv + ["--battery-v", "14", "--tune", '{"s_early_outer_m": 0.17}']))
        self.assertEqual(tuned.tuning.s_early_outer_m, 0.17)              # --tune wins
        SideSonarController(v14)

    def test_line_constant_check(self):
        good = types.SimpleNamespace(STEER_DIR=1, SERVO_LIMIT=(45, 135))
        self.assertEqual(check_line_constants(CFG, good), [])
        bad = types.SimpleNamespace(STEER_DIR=-1, SERVO_LIMIT=(40, 140))
        self.assertEqual(len(check_line_constants(CFG, bad)), 2)

    def test_tune_json(self):
        cfg = build_config(parse_args(["--tune", '{"corner_feedforward": 2.6, "outer_gap_ref_m": 0.11}']))
        self.assertEqual((cfg.tuning.corner_feedforward, cfg.tuning.outer_gap_ref_m), (2.6, 0.11))
        with self.assertRaises(SystemExit):
            build_config(parse_args(["--tune", '{"no_such_field": 1}']))

    def test_circle_args(self):
        from racing.side_sonar.bench import parse_args as bench_args
        self.assertFalse(bench_args(["circle", "--steer", "-0.5"]).live)
        with self.assertRaises(SystemExit):
            bench_args(["circle", "--steer", "-1.5"])

    def test_servo_center_option(self):
        from racing.side_sonar.bench import bench_config, parse_args as bench_args
        self.assertEqual(build_config(parse_args([])).servo.center_deg, 85.0)
        self.assertEqual(build_config(parse_args(["--servo-center", "90.5"])).servo.center_deg, 90.5)
        args = bench_args(["circle", "--steer", "0", "--servo-center", "92"])
        self.assertEqual(bench_config(args).servo.center_deg, 92.0)
        self.assertEqual(bench_config(bench_args(["servo"])).servo.center_deg, 85.0)
        for bad in (["--servo-center", "9.1"], ["--servo-center", "101"]):
            with self.assertRaises(SystemExit):
                parse_args(bad)
        with self.assertRaises(SystemExit):
            bench_args(["speed", "--duty", "60", "--run-s", "1", "--servo-center", "910"])

    def test_lap_timer(self):
        timer = LapTimer(6, 1)
        events = [(0.5, "corner_enter", 1), (0.6, "corner_cancel:5deg", 0),     # glitch dropped
                  (1.0, "corner_enter", 1), (1.5, "corner_exit", 0)]
        t = 1.5
        for lap in range(3):
            for corner in range(2, 7):
                if corner == 5:                                              # S handover
                    events.append((t + 0.3, "corner_exit corner_enter", 5))
                else:
                    events.append((t + 0.3, "corner_enter", corner))
                events.append((t + 0.8, "corner_exit", 0))
                t += 1.0
            if lap < 2:
                events.append((t + 0.4, "corner_enter", 1))
                events.append((t + 0.9, "corner_exit", 0))
                t += 1.0
        for when, event, corner in events:
            timer.update(when, event, corner)
        timer.end_s = t + 0.5
        laps = timer.summary()["laps"]
        self.assertEqual([x["lap"] for x in laps], [1, 2, 3])
        self.assertEqual([x["lap_s"] for x in laps], [5.9, 6.0, None])    # C1 at 1.0, 6.9, 12.9
        self.assertEqual([x["corners_s"] for x in laps], [5.3, 5.4, 5.4])  # C6 exit 6.3, 12.3, 18.3
        self.assertIn("lap 3", timer.message())

    def test_dry_is_default(self):
        self.assertFalse(parse_args([]).drive)

    def test_loop_period_summary_and_warning(self):
        self.assertIsNone(loop_period_summary([1.0]))
        fast = loop_period_summary([i * 0.010 for i in range(101)])
        self.assertAlmostEqual(fast["median_s"], 0.010, places=6)
        self.assertNotIn("WARNING", loop_period_message(fast))
        slow = loop_period_summary([i * 0.022 for i in range(51)])
        self.assertIn("WARNING", loop_period_message(slow))




class BenchTest(unittest.TestCase):
    def test_servo_schedule(self):
        from racing.side_sonar.bench import SERVO_STEPS, servo_schedule
        sched = servo_schedule(CFG, repeats=2, hold_s=1.0)
        self.assertEqual(len(sched), 2 * len(SERVO_STEPS))
        self.assertEqual([s[0] for s in sched[:3]], [0.0, 1.0, 2.0])
        servos = {round(s[3], 1) for s in sched}
        self.assertEqual(servos, {85.0, 116.5, 53.5, 45.0, 126.4})
        self.assertTrue(all(45 <= s[3] <= 135 for s in sched))

    def test_dry_servo_run_writes_log(self):
        import tempfile
        from pathlib import Path
        from racing.side_sonar.bench import parse_args, run_servo
        with tempfile.TemporaryDirectory() as tmp:
            folder = run_servo(parse_args(["servo", "--hold-s", "0.3", "--repeats", "1", "--log-dir", tmp]))
            lines = (Path(folder) / "servo.csv").read_text().splitlines()
            self.assertEqual(len(lines), 11)

    def test_sonar_plan_patterns(self):
        from racing.side_sonar.bench import sonar_plan
        plan = sonar_plan((0.032, 0.015), ("LR", "LLR"), 6)
        self.assertEqual([(iv, pat) for iv, pat, _ in plan],
                         [(0.032, "LR"), (0.032, "LLR"), (0.015, "LR"), (0.015, "LLR")])
        self.assertEqual(plan[1][2], ["left", "left", "right", "left", "left", "right"])

    def test_sonar_summary(self):
        from racing.side_sonar.bench import sonar_summary
        rows = []
        for k, (status, dist) in enumerate([("ok", 0.17), ("ok", 0.172), ("timeout", None), ("ok", 0.30),
                                            ("invalid", None)]):
            rows.append({"interval_s": 0.02, "pattern": "LR", "sensor": "left", "k": k, "t_s": 0.04 * k,
                         "status": status, "distance_m": dist, "read_s": 0.002})
        (s,) = sonar_summary(rows)
        self.assertEqual((s["n"], s["ok_pct"], s["timeout_pct"], s["invalid_pct"]), (5, 60.0, 20.0, 20.0))
        self.assertEqual(s["median_m"], 0.172)
        self.assertEqual(s["outlier_pct"], 33.3)        # 0.30 is a spike
        self.assertEqual(s["period_ms"], 40.0)

    def test_speed_plan_and_args(self):
        from racing.side_sonar.bench import parse_args, speed_plan
        p = speed_plan(CFG, 100, 1.0)
        v, tau = CFG.speed.steady_speed(100), CFG.speed.accel_tau_s
        self.assertAlmostEqual(p["run_m"], round(v * (1.0 - tau * (1 - math.exp(-1.0 / tau))), 2))
        self.assertAlmostEqual(p["brake_m"], round(v * (1 - math.exp(-1.0 / tau)) * CFG.speed.coast_tau_s, 2))
        short = speed_plan(CFG, 100, 0.3)                # still accelerating at duty 0
        self.assertLess(short["brake_m"], p["brake_m"])
        args = parse_args(["speed", "--duty", "80", "--run-s", "1.2"])
        self.assertFalse(args.live)
        self.assertEqual((args.duty, args.run_s, args.offset), (80, 1.2, 0.0))
        with self.assertRaises(SystemExit):
            parse_args(["speed", "--duty", "120", "--run-s", "1"])

    def test_sonar_args_validated(self):
        from racing.side_sonar.bench import parse_args
        self.assertEqual(parse_args(["sonar"]).pings, 150)
        with self.assertRaises(SystemExit):
            parse_args(["sonar", "--patterns", "LX"])


if __name__ == "__main__":
    unittest.main()


class FromLineTest(unittest.TestCase):
    """Line stage -> racing hand-off with fake hardware modules (no Pi, no camera)."""

    def setUp(self):
        import sys
        import tempfile
        import time as _time
        self.tmp = tempfile.TemporaryDirectory()
        events = self.events = []

        class FakeCar:
            def __init__(self, dry, center=94, steer_range=45):
                self.dry, self.center, self.steer_range = dry, center, steer_range
                self.closed = False
                self.angles = []

            def steer(self, u):
                angle = max(45, min(135, self.center + self.steer_range * u))
                self.angles.append(angle)
                return angle

            def drive(self, duty):
                events.append(("drive", duty))

            def close(self):
                self.closed = True

        class FakeLineCar:                          # line_tracing.Car: module-constant centre
            def __init__(self, dry):
                self.dry, self.closed, self.angles = dry, False, []
                self.duty_scale = 12 / 14                   # line stage at 14 V

            def steer(self, s):
                angle = max(45, min(135, 94 + 45 * s))
                self.angles.append(angle)
                return angle

            def drive(self, speed, pulse_s=None):
                events.append(("drive", speed))

            def close(self):
                self.closed = True

        class FakeReader:
            def __init__(self, gpio, pins, hw, max_range):
                events.append(("sonar_pins", tuple(sorted(pins))))

            def read(self, name):
                events.append(("ping", name))
                return RangeSample(_time.monotonic(), RangeStatus.OK, 0.19)

            def close(self):
                events.append(("sonar_close",))

        gpio = types.SimpleNamespace(BCM="BCM", setmode=lambda mode: events.append(("setmode", mode)))
        line = types.SimpleNamespace(Car=FakeCar, STEER_DIR=1, SERVO_LIMIT=(45, 135))
        tracing = types.SimpleNamespace(Car=FakeLineCar, STEER_DIR=1, SERVO_LIMIT=(45, 135),
                                        SERVO_CENTER=94, STEER_RANGE=45)
        sonar_mod = types.SimpleNamespace(UltrasonicReader=FakeReader)
        rpi = types.ModuleType("RPi")
        rpi.GPIO = gpio
        self.FakeCar, self.FakeLineCar = FakeCar, FakeLineCar
        fakes = {"RPi": rpi, "RPi.GPIO": gpio, "racing.course.line_tracing_low_mount": line,
                 "racing.course.line_tracing": tracing, "racing.fusion.sonar": sonar_mod}
        self.saved = {k: sys.modules.get(k) for k in fakes}
        sys.modules.update(fakes)
        import racing.course
        self.saved_attr = {k: getattr(racing.course, k, None) for k in ("line_tracing_low_mount", "line_tracing")}
        racing.course.line_tracing_low_mount = line
        racing.course.line_tracing = tracing

    def tearDown(self):
        import sys
        import racing.course
        for k, v in self.saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v
        for k, v in self.saved_attr.items():
            if v is None:
                if hasattr(racing.course, k):
                    delattr(racing.course, k)
            else:
                setattr(racing.course, k, v)
        self.tmp.cleanup()

    def test_line_args_pass_through_only_with_from_line(self):
        from racing.side_sonar.run import line_argv
        args = parse_args(["--from-line", "--curve-outside-cm", "2.0"])
        self.assertEqual(line_argv(parse_args(["--from-line", "--battery-v", "14", "--curve-outside-cm", "2.0"])),
                         ["--dry", "--battery-v", "14", "--curve-outside-cm", "2.0"])
        self.assertEqual(line_argv(parse_args(["--from-line", "--drive", "--battery-v", "12"])),
                         ["--battery-v", "12"])
        with self.assertRaises(SystemExit):
            parse_args(["--curve-outside-cm", "2.0"])

    def test_launch_default_with_and_without_the_line_stage(self):
        # line_tracing hands off at green without its blind sprint; the racing launch replaces it.
        # Course only (line stage already passed): the same 0.5 s, straight.
        self.assertEqual(parse_args(["--from-line"]).launch_s, 0.5)
        self.assertEqual(parse_args([]).launch_s, 0.5)
        self.assertEqual(parse_args(["--launch-s", "0"]).launch_s, 0.0)
        self.assertEqual(parse_args(["--from-line", "--launch-s", "0.3"]).launch_s, 0.3)
        with self.assertRaises(SystemExit):
            parse_args(["--launch-s", "5"])

    def test_from_green_waits_at_the_light_then_launches_straight(self):
        from racing.side_sonar.run import main
        seen = {}

        def fake_line_main(argv, on_green):
            seen["argv"] = argv
            seen["ready"] = list(self.events)       # racing set-up done before the light
            car = self.FakeLineCar(True)
            car.drive(0)
            on_green(car, True, None)               # no tape seen
            seen["car"] = car

        main(["--from-green", "--battery-v", "14", "--max-run-s", "0.15", "--log-dir", self.tmp.name],
             line_main=fake_line_main)
        car = seen["car"]
        self.assertEqual(seen["argv"], ["--dry", "--battery-v", "14", "--wait-green"])
        self.assertEqual(set(car.angles), {CFG.servo.center_deg})   # wheels centred for the whole run
        self.assertIn(("sonar_pins", ("left", "right")), seen["ready"])
        drives = [d for e, *d in self.events if e == "drive"]
        self.assertEqual(drives[1], [CFG.tuning.max_duty])
        first_ping = next(i for i, e in enumerate(self.events) if e[0] == "ping")
        self.assertIn(("drive", CFG.tuning.max_duty), self.events[:first_ping])   # moving before the first ping
        pings = [e[1] for e in self.events if e[0] == "ping"]
        self.assertEqual(pings[:6], ["left", "right"] * 3)          # alternate: no right-wall holding
        import json
        from pathlib import Path
        meta = json.loads((next(Path(self.tmp.name).iterdir()) / "meta.json").read_text())
        self.assertEqual((meta["from_line"], meta["from_green"]), (False, True))
        with self.assertRaises(SystemExit):
            parse_args(["--from-green", "--from-line"])

    def test_from_green_without_green_releases_the_prepared_racing(self):
        from racing.side_sonar.run import main
        main(["--from-green", "--log-dir", self.tmp.name], line_main=lambda argv, on_green: None)
        self.assertIn(("sonar_close",), self.events)                # dry: prepared sonar closed
        self.assertFalse(any(e[0] in ("ping", "drive") for e in self.events))

    def test_green_hands_the_line_car_to_racing(self):
        from racing.side_sonar.run import main
        seen = {}

        def fake_line_main(argv, on_green):
            seen["argv"] = argv
            car = self.FakeLineCar(True)            # line stage: its own centre 94
            car.drive(0)                            # stopped at the light
            on_green(car, True)
            seen["car"] = car

        main(["--from-line", "--battery-v", "14", "--max-run-s", "0.15", "--log-dir", self.tmp.name],
             line_main=fake_line_main)
        car = seen["car"]
        self.assertEqual(seen["argv"], ["--dry", "--battery-v", "14"])
        self.assertEqual(car.angles[0], CFG.servo.center_deg)    # steered around 85, not 94
        self.assertEqual(car.duty_scale, 1.0)                    # racing duties are not scaled twice
        drives = [d for e, *d in self.events if e == "drive"]
        self.assertEqual(drives[1], [CFG.tuning.max_duty])       # launch right after green
        pings = [e[1] for e in self.events if e[0] == "ping"]
        self.assertGreaterEqual(len(pings), 11)
        self.assertEqual(pings[:11], ["right"] * 5 + ["right", "right", "left"] * 2)   # inside the launch
        self.assertFalse(car.closed)                             # the line stage closes it
        self.assertIn(("sonar_close",), self.events)             # dry: racing closes its sonar
        import json
        from pathlib import Path
        folders = list(Path(self.tmp.name).iterdir())
        self.assertEqual(len(folders), 1)
        self.assertTrue(json.loads((folders[0] / "meta.json").read_text())["from_line"])
        self.assertTrue((folders[0] / "laps.json").exists())

    def test_line_stage_heading_starts_the_launch_with_a_turn(self):
        from racing.side_sonar.run import launch_turn, main
        seen = {}

        def fake_line_main(argv, on_green):
            car = self.FakeLineCar(True)
            on_green(car, True, math.radians(-16))        # tape 16 deg left of the car
            seen["car"] = car

        main(["--from-line", "--max-run-s", "0.1", "--log-dir", self.tmp.name], line_main=fake_line_main)
        self.assertLess(seen["car"].angles[0], CFG.servo.center_deg)      # first command: turn left
        import json
        from pathlib import Path
        folder, = Path(self.tmp.name).iterdir()
        self.assertAlmostEqual(json.loads((folder / "meta.json").read_text())["tape_heading_deg"], -16)
        self.assertEqual(launch_turn(None), 0.0)
        self.assertAlmostEqual(launch_turn(math.radians(-17)), math.radians(8.5))      # half
        self.assertAlmostEqual(launch_turn(math.radians(-50)), math.radians(10))       # capped

    def test_dry_mismatch_is_refused(self):
        from racing.side_sonar.run import run
        with self.assertRaises(RuntimeError):
            run(parse_args(["--from-line", "--drive", "--log-dir", self.tmp.name]), self.FakeLineCar(True), True)

    def test_bad_racing_option_fails_before_the_line_stage(self):
        from racing.side_sonar.run import main
        called = []
        with self.assertRaises(SystemExit):
            main(["--from-line", "--tune", '{"outer_close_m": 0.5}'],
                 line_main=lambda argv, on_green: called.append(argv))
        self.assertEqual(called, [])
