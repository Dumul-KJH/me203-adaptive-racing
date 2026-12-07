"""Offline tests for the M1 angled sonar controller and supervisor."""
import unittest
from dataclasses import replace

from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
from racing.fusion.params import FusionParams
from racing.field.angled_race import AngledController,AngledSupervisor,AngledCalibration,AngledTuning
from racing.field.supervisor import SupervisorParams,SupervisorStop


def sample(at,d):
    return RangeSample(at,RangeStatus.OK,d) if d is not None else RangeSample(at,RangeStatus.TIMEOUT)


def state(at,left=.1655,front=.75,right=.1726):
    return SensorData(sample(at,left),sample(at,front),sample(at,right))


class TestAngledRace(unittest.TestCase):
    def setUp(self):
        p=FusionParams()
        p.vehicle=replace(p.vehicle,max_steering_rad=.3844)
        p.speed=replace(p.speed,front_stop_m=.20)
        self.p=p
        self.inner=AngledController(p)

    def step(self,at,left=.1655,front=.75,right=.1726):
        return self.inner.step(state(at,left,front,right),TrackState(at),at)

    def test_center(self):
        cmd=self.step(10.)
        self.assertAlmostEqual(cmd.steering_rad,0.,places=7)
        self.assertAlmostEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")

    def test_segment_right_offset_only_on_clear_paired_straight(self):
        c=AngledCalibration(straight_right_offset_m=.015)
        self.inner=AngledController(self.p,calibration=c)
        cmd=self.step(10.,front=.85)
        self.assertAlmostEqual(cmd.steering_rad,-.045)
        self.assertAlmostEqual(self.inner.debug.offset_m,-.015)
        self.inner.reset()
        # At the shifted physical target the paired PD error cancels the bias.
        dr=.015/(2*c.offset_gain)
        cmd=self.step(10.,left=c.left_ref_m+dr,right=c.right_ref_m-dr,front=.85)
        self.assertAlmostEqual(cmd.steering_rad,0.,places=7)
        for l,r,f in [(None,.17,.85),(.1655,.1726,.60),(.20,.115,.85)]:
            self.inner=AngledController(self.p,calibration=c)
            shifted=self.step(10.,left=l,right=r,front=f)
            self.inner=AngledController(self.p)
            original=self.step(10.,left=l,right=r,front=f)
            self.assertEqual(shifted,original)
        self.inner=AngledController(self.p,calibration=c)
        self.assertGreater(self.step(10.,left=.21,right=.08,front=.85).steering_rad,0.)

    def test_left_and_right_signs_from_second_measurement(self):
        self.assertLess(self.step(10.,left=.1151,right=.2180).steering_rad,0)
        self.inner.reset()
        self.assertGreater(self.step(10.,left=.2080,right=.1253).steering_rad,0)

    def test_open_left_at_start_not_corner(self):
        for i in range(3):
            cmd=self.step(10.+i*.0962,left=None)
        self.assertEqual(self.inner.debug.mode,"ANGLED_RIGHT_WALL")
        self.assertAlmostEqual(cmd.steering_rad,0.,places=7)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertGreater(cmd.motor_pwm,0)

    def test_corner_assist_left(self):
        self.step(10.,left=.60,right=.115,front=.48)
        cmd=self.step(10.0962,left=.61,right=.115,front=.43)
        self.assertEqual(self.inner.debug.mode,"ANGLED_CORNER")
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreater(cmd.steering_rad,.25)

    def test_corner_assist_right(self):
        self.step(10.,left=.115,right=.60,front=.48)
        cmd=self.step(10.0962,left=.115,right=.61,front=.43)
        self.assertEqual(self.inner.debug.turn_dir,-1)
        self.assertLess(cmd.steering_rad,-.25)

    def test_confirmed_right_opening_triggers_at_159mm(self):
        self.step(10.,left=.168,right=.60,front=.80)
        cmd=self.step(10.0962,left=.159,right=.61,front=.80)
        self.assertEqual(self.inner.debug.turn_dir,-1)
        self.assertAlmostEqual(cmd.steering_rad,-.92*.3844)

    def test_right_corner_retains_assist_on_outer_wall_bounce(self):
        self.step(10.,left=.159,right=.60,front=.80)
        self.step(10.0962,left=.110,right=.61,front=.80)
        cmd=self.step(10.1924,left=.142,right=.62,front=.80)
        self.assertEqual(self.inner.debug.turn_dir,-1)
        self.assertAlmostEqual(cmd.steering_rad,-.92*.3844)

    def test_confirmed_right_turn_full_lock_near_outer_wall(self):
        self.step(10.,left=.155,right=.60,front=.80)
        cmd=self.step(10.0962,left=.130,right=.61,front=.80)
        self.assertAlmostEqual(cmd.steering_rad,-.3844)
        self.assertAlmostEqual(cmd.motor_pwm,.25)

    def test_left_turn_unchanged_at_159mm(self):
        self.step(10.,left=.60,right=.168,front=.80)
        self.step(10.0962,left=.61,right=.159,front=.80)
        self.assertEqual(self.inner.debug.turn_dir,0)
        cmd=self.step(10.1924,left=.62,right=.118,front=.80)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertAlmostEqual(cmd.steering_rad,.92*.3844)

    def test_front_assisted_left_starts_early_at_two_near_echoes(self):
        self.step(10.,left=.73,front=.616,right=.166)
        cmd=self.step(10.0962,left=.364,front=.587,right=.163)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertAlmostEqual(cmd.steering_rad,.3844)
        self.assertAlmostEqual(cmd.motor_pwm,.25)

    def test_front_assisted_left_holds_across_two_far_echoes(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        self.step(10.1924,left=.595,front=.352,right=.286)
        for at,front,right in ((10.2886,.8247,.2482),
                               (10.3848,.8222,.2518),
                               (10.4810,.3037,.2601)):
            cmd=self.step(at,left=None,front=front,right=right)
            self.assertEqual(self.inner.debug.turn_dir,1)
            self.assertAlmostEqual(cmd.steering_rad,.3844)
            self.assertAlmostEqual(cmd.motor_pwm,.25)

    def test_front_assist_releases_when_pair_returns(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        self.step(10.1924)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.step(10.2886)
        self.assertFalse(self.inner._front_left_assist)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")

    def test_front_assist_expiry_does_not_reverse_confirmed_turn(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        for i in range(1,5):
            cmd=self.step(10.0962+i*.0962,left=None,front=.85,right=.24)
            self.assertGreater(cmd.steering_rad,0.)
        self.assertFalse(self.inner._front_left_assist)
        self.assertEqual(self.inner.debug.turn_dir,1)

    def test_left_corner_does_not_reverse_on_outer_wall_bounce(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        cmd=self.step(10.1924,left=.65,right=.235)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreater(cmd.steering_rad,0.)

    def test_right_corner_does_not_reverse_on_outer_wall_bounce(self):
        self.step(10.,left=.13,right=.70)
        self.step(10.0962,left=.13,right=.70)
        cmd=self.step(10.1924,left=.23,right=.65)
        self.assertEqual(self.inner.debug.turn_dir,-1)
        self.assertLess(cmd.steering_rad,0.)

    def test_unbalanced_pair_requires_distinct_exit_samples(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        s=state(10.1924,left=.14,right=.23)
        cmd=self.inner.step(s,TrackState(10.1924),10.1924)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreaterEqual(cmd.steering_rad,0.)
        self.inner.step(s,TrackState(10.22),10.22)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.step(10.2886,left=.14,right=.23)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")

    def test_normal_corner_cannot_exit_on_centered_outer_echo_alone(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        # C1: a perpendicular wall reflection can resemble straight distance
        # for several pings while the opposite wall is still open.
        for i in range(1,7):
            cmd=self.step(10.0962+i*.0962,left=.695,front=.737,right=.160)
            self.assertAlmostEqual(cmd.steering_rad,.92*.3844)
            self.assertEqual(self.inner.debug.turn_dir,1)
            self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.step(10.7696,left=.196,front=.884,right=.139)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.step(10.8658,left=.186,front=.807,right=.165)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")

    def test_c2_late_front_assist_cannot_enable_open_exit(self):
        self.step(10.,left=.70,front=.885,right=.12)
        self.step(10.0962,left=.70,front=.885,right=.115)
        self.assertFalse(self.inner._turn_open_exit_allowed)
        self.step(10.1924,left=.688,front=.445,right=.162)
        self.step(10.2886,left=.70,front=.445,right=.180)
        self.assertTrue(self.inner._front_left_assist)
        self.assertFalse(self.inner._turn_open_exit_allowed)
        # Even repeated straight-like outer readings must not release C2.
        for i in range(1,20):
            cmd=self.step(10.2886+i*.0962,left=.70,front=.972,right=.181)
            self.assertEqual(self.inner.debug.turn_dir,1)
            self.assertGreater(cmd.steering_rad,.85*.3844)
            self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.step(12.2126,left=.196,front=.88,right=.139)
        self.step(12.3088,left=.186,front=.80,right=.165)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")

    def test_open_finish_cannot_exit_without_outer_excursion(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        self.assertTrue(self.inner._turn_open_exit_allowed)
        for i in range(1,22):
            self.step(10.0962+i*.0962,left=.70,front=.85,right=.181)
        self.assertFalse(self.inner._turn_outer_receded)
        self.assertEqual(self.inner.debug.turn_dir,1)

    def test_open_finish_widens_only_after_distinct_clear_front_echoes(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        for i in range(1,8):
            cmd=self.step(10.0962+i*.0962,left=.70,front=.41,right=.26)
            self.assertAlmostEqual(cmd.steering_rad,.3844)
        self.assertTrue(self.inner._turn_outer_receded)
        at=10.8658
        cmd=self.step(at,left=.70,front=.85,right=.26)
        self.assertAlmostEqual(cmd.steering_rad,.3844)
        # Reusing the same front ping does not confirm clear front twice.
        s=SensorData(sample(at+.03,.70),sample(at,.85),sample(at+.03,.26))
        cmd=self.inner.step(s,TrackState(at+.03),at+.03)
        self.assertAlmostEqual(cmd.steering_rad,.3844)
        cmd=self.step(10.962,left=.70,front=.85,right=.26)
        self.assertAlmostEqual(cmd.steering_rad,.88*.3844)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        cmd=self.step(11.0582,left=.70,front=.41,right=.26)
        self.assertAlmostEqual(cmd.steering_rad,.3844)

    def test_open_finish_excursion_can_be_observed_in_wide_bridge(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        for i in range(1,3):
            cmd=self.step(10.0962+i*.0962,left=.5629,front=.4138,right=.3829)
            self.assertEqual(self.inner.debug.mode,"ANGLED_CORNER_WIDE")
            self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertTrue(self.inner._turn_outer_receded)

    def test_front_assisted_open_finish_requires_four_centered_samples(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        for i in range(1,14):
            self.step(10.0962+i*.0962,left=.70,front=.85,right=.24)
        for i in range(14,17):
            cmd=self.step(10.0962+i*.0962,left=.70,front=.85,right=.17)
            self.assertEqual(self.inner.debug.turn_dir,1)
            self.assertGreater(cmd.steering_rad,.7*.3844)
        self.step(10.0962+17*.0962,left=.70,front=.85,right=.17)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.inner.debug.mode,"ANGLED_RIGHT_WALL")

    def test_short_s_handoff_to_confirmed_opposite_opening(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        cmd=self.step(10.1924,left=.14,right=.70)
        self.assertGreaterEqual(cmd.steering_rad,0.)
        self.step(10.2886,left=.13,right=.70)
        self.assertEqual(self.inner.debug.turn_dir,-1)

    def test_curve_outer_45mm_allowed_at_low_speed(self):
        sup=AngledSupervisor(self.inner,SupervisorParams(front_stop_m=.20,
                             v_max_mps=.60,front_reliable_range_m=1.,side_contact_m=.035))
        for at,right in ((10.,.12),(10.0962,.115),(10.1924,.045)):
            cmd=sup.step(state(at,left=.70,right=right),TrackState(at),at)
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertAlmostEqual(cmd.steering_rad,.3844)
        with self.assertRaises(SupervisorStop):
            sup.step(state(10.2886,left=.70,right=.025),TrackState(10.2886),10.2886)

    def test_curve_outer_relaxation_not_used_on_straight_or_inner_wall(self):
        self.assertEqual(self.step(10.,right=.035).motor_pwm,0.)
        self.inner.reset()
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        self.assertEqual(self.step(10.1924,left=.035,right=.12).motor_pwm,0.)

    def test_nominal_curve_geometry_is_not_straight_projection(self):
        from racing.field.angled_race import nominal_outer_clearance
        c=AngledCalibration()
        self.assertAlmostEqual(nominal_outer_clearance(.04149,c),.04149,delta=.004)
        self.assertLess(nominal_outer_clearance(.04,c),nominal_outer_clearance(.09,c))

    def test_c6_valid_wide_echoes_continue_confirmed_left_turn(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        for i in range(1,6):
            cmd=self.step(10.0962+i*.0962,left=.5629,front=.4138,right=.3829)
            self.assertEqual(self.inner.debug.mode,"ANGLED_CORNER_WIDE")
            self.assertAlmostEqual(cmd.motor_pwm,.25)
            self.assertAlmostEqual(cmd.steering_rad,.3844)
            self.assertEqual(self.inner.debug.turn_dir,1)

    def test_wide_echoes_never_start_turn(self):
        cmd=self.step(10.,left=.5629,front=.4138,right=.3829)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_NO_WALL")

    def test_wide_echoes_do_not_refresh_turn_bridge(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        for i in range(1,11):
            cmd=self.step(10.0962+i*.0962,left=.5629,front=.4138,right=.3829)
            if cmd.motor_pwm == 0.:
                break
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_TURN_EVIDENCE_LOST")

    def test_wide_bridge_preserves_close_front_stop(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        cmd=self.step(10.1924,left=.5629,front=.19,right=.3829)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_FRONT_STOP")

    def test_wide_echo_with_missing_other_side_cannot_bridge(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        cmd=self.step(10.1924,left=.5629,front=.4138,right=None)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_TURN_PAUSE")

    def test_single_wall_exit_candidate_does_not_snap_to_straight_pd(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        cmd=self.step(10.1924,left=.71,right=.149)
        self.assertGreaterEqual(cmd.steering_rad,.7*.3844)
        self.assertEqual(self.inner.debug.turn_dir,1)
        cmd=self.step(10.2886,left=.70,right=.12)
        self.assertAlmostEqual(cmd.steering_rad,.92*.3844)

    def test_turn_recovers_after_two_opening_samples_within_pause_window(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        for at in (10.1924,10.2886):
            sensors=SensorData(RangeSample(at,RangeStatus.INVALID),
                               sample(at,.75),sample(at,.17))
            cmd=self.inner.step(sensors,TrackState(at),at)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_TURN_PAUSE")
        self.assertEqual(self.inner._turn_dir,1)
        cmd=self.step(10.3848,left=.70,right=.115)
        self.assertEqual(cmd.motor_pwm,0.)
        cmd=self.step(10.4810,left=.70,right=.115)
        self.assertGreater(cmd.motor_pwm,0.)
        self.assertGreater(cmd.steering_rad,0.)
        self.assertEqual(self.inner.debug.turn_dir,1)

    def test_reacquisition_expiry_ends_turn(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        for i in range(1,6):
            at=10.0962+i*.0962
            sensors=SensorData(RangeSample(at,RangeStatus.INVALID),
                               sample(at,.75),sample(at,.17))
            cmd=self.inner.step(sensors,TrackState(at),at)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_TURN_EVIDENCE_LOST")
        self.assertEqual(self.inner._turn_dir,0)

    def test_single_invalid_echo_pauses_motor_without_centering_steer(self):
        self.step(10.,left=.70,right=.12)
        before=self.step(10.0962,left=.70,right=.115)
        at=10.1924
        s=SensorData(sample(at,.70),sample(at,.75),RangeSample(at,RangeStatus.INVALID))
        cmd=self.inner.step(s,TrackState(at),at)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(cmd.steering_rad,before.steering_rad)
        self.assertEqual(self.inner._turn_dir,1)

    def test_corner_memory_never_overrides_side_stop(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        self.assertEqual(self.step(10.1924,left=.70,right=.030).motor_pwm,0.)
        self.assertEqual(self.inner._turn_dir,0)

    def test_corner_memory_timeout_stops_unresolved_turn(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        for i in range(1,54):
            cmd=self.step(10.0962+i*.0962,left=.70,right=.115)
            if cmd.motor_pwm == 0.:
                break
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_TURN_UNRESOLVED")

    def test_front_assist_does_not_count_duplicate_echo(self):
        s=state(10.,left=.73,front=.61,right=.165)
        self.inner.step(s,TrackState(10.),10.)
        s=SensorData(sample(10.0962,.37),s.front,sample(10.0962,.16))
        self.inner.step(s,TrackState(10.0962),10.0962)
        self.assertFalse(self.inner._front_left_assist)
        self.assertEqual(self.inner.debug.turn_dir,0)

    def test_front_assist_does_not_override_close_front_stop(self):
        self.step(10.,left=.73,front=.616,right=.166)
        self.step(10.0962,left=.364,front=.587,right=.163)
        cmd=self.step(10.1924,left=.65,front=.19,right=.24)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.inner.debug.mode,"ANGLED_FRONT_STOP")
        self.assertFalse(self.inner._front_left_assist)

    def test_open_count_needs_new_sample(self):
        s=state(10.,left=.6,front=.48,right=.15)
        self.inner.step(s,TrackState(10.),10.)
        self.inner.step(s,TrackState(10.03),10.03)
        self.assertEqual(self.inner.debug.turn_dir,0)

    def test_return_to_pair_has_no_time_lock(self):
        self.step(10.,left=.60,right=.115,front=.48)
        self.step(10.0962,left=.60,right=.115,front=.45)
        self.step(10.1924)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.step(10.2886)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")
        self.assertEqual(self.inner.debug.turn_dir,0)

    def test_close_side_stops(self):
        self.assertEqual(self.step(10.,left=.035).motor_pwm,0.)

    def test_close_front_stops(self):
        self.assertEqual(self.step(10.,front=.19).motor_pwm,0.)

    def test_both_missing_stops(self):
        self.assertEqual(self.step(10.,left=None,right=None).motor_pwm,0.)

    def test_stale_stops(self):
        self.assertEqual(self.inner.step(state(10.),TrackState(10.2),10.2).motor_pwm,0.)

    def test_duplicate_does_not_update_derivative(self):
        self.step(10.)
        s=state(10.0962,left=.18)
        self.inner.step(s,TrackState(10.0962),10.0962)
        d=self.inner._d
        self.inner.step(s,TrackState(10.13),10.13)
        self.assertEqual(self.inner._d,d)

    def test_recent_front_single_timeout(self):
        self.step(10.)
        cmd=self.step(10.0962,front=None)
        self.assertGreater(cmd.motor_pwm,0.)

    def test_front_invalid_not_invented_as_far(self):
        self.step(10.)
        s=SensorData(sample(10.0962,.1655),
                     RangeSample(10.0962,RangeStatus.INVALID),
                     sample(10.0962,.1726))
        self.assertEqual(self.inner.step(s,TrackState(10.0962),10.0962).motor_pwm,0.)

    def test_supervisor_near_obstacle_not_erased_by_timeout(self):
        sup=AngledSupervisor(self.inner,SupervisorParams(front_stop_m=.20,
                             v_max_mps=.60,front_reliable_range_m=1.,side_contact_m=.055))
        sup.step(state(10.,front=.30),TrackState(10.),10.)
        sup.step(state(10.0962,front=None),TrackState(10.0962),10.0962)
        with self.assertRaises(SupervisorStop):
            sup.step(state(10.1924,front=None),TrackState(10.1924),10.1924)

    def test_low_speed_front_margin_c2_snapshot_and_close_stop(self):
        self.p.speed=replace(self.p.speed,front_stop_m=.17)
        sup=AngledSupervisor(self.inner,SupervisorParams(front_stop_m=.17,
                             v_max_mps=.60,front_reliable_range_m=1.,side_contact_m=.035))
        sup.step(state(10.,left=.70,right=.115),TrackState(10.),10.)
        sup.step(state(10.0962,left=.70,right=.101),TrackState(10.0962),10.0962)
        now=10.1924
        s=SensorData(sample(now-.0073,.83308),sample(now-.07147,.231878),
                     sample(now-.0394,.094964))
        cmd=sup.step(s,TrackState(now),now)
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertAlmostEqual(sup.debug.front_bound_m,.188996,places=5)
        with self.assertRaises(SupervisorStop):
            sup.step(state(10.2886,left=.70,front=.15,right=.095),
                     TrackState(10.2886),10.2886)

    def test_supervisor_close_stop_latched_for_trial(self):
        sup=AngledSupervisor(self.inner,SupervisorParams(front_stop_m=.20,
                             v_max_mps=.60,front_reliable_range_m=1.,side_contact_m=.055))
        with self.assertRaises(SupervisorStop):
            sup.step(state(10.,front=.18),TrackState(10.),10.)

    def test_corrected_coast_budget_and_elapsed_delay_once(self):
        from racing.field.angled_race import low_speed_front_budget,AngledSupervisorParams
        vmax,stop,credit=low_speed_front_budget(.317,.0037,.0962,.04367)
        self.assertAlmostEqual(vmax,.60)
        self.assertAlmostEqual(stop,.11855)
        self.assertAlmostEqual(credit,.10)
        self.p.speed=replace(self.p.speed,front_stop_m=stop)
        sup=AngledSupervisor(self.inner,AngledSupervisorParams(
            front_stop_m=stop,v_max_mps=vmax,front_reliable_range_m=1.,
            side_contact_m=.030,front_age_credit_s=credit))
        sup._bound=(.13,10.,"ok")
        self.assertAlmostEqual(sup._front_bound(10.07)[0],.13)
        self.assertAlmostEqual(sup._front_bound(10.15)[0],.10)
        # A fresh 13 cm echo may pass; the same echo with 150 ms age
        # must stop, because the unspent response reserve is retained.
        cmd=sup.step(state(11.,front=.13),TrackState(11.),11.)
        self.assertGreater(cmd.motor_pwm,0.)
        s=SensorData(sample(11.15,.1655),sample(11.,.13),sample(11.15,.1726))
        with self.assertRaises(SupervisorStop):
            sup.step(s,TrackState(11.15),11.15)

    def test_corrected_side_floors_apply_only_to_confirmed_outer_wall(self):
        self.assertEqual(self.step(10.,right=.039).motor_pwm,0.)
        self.inner.reset()
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.115)
        self.assertGreater(self.step(10.1924,left=.70,right=.032).motor_pwm,0.)
        self.assertEqual(self.step(10.2886,left=.70,right=.029).motor_pwm,0.)

    def test_m1_cap_cannot_be_raised(self):
        with self.assertRaises(ValueError):
            AngledTuning(cap_pct=40.)


if __name__=="__main__":
    unittest.main()
