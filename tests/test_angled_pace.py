"""Pure regression tests for opt-in pacing; no GPIO or motor access."""
import unittest
from dataclasses import replace

from racing.field.angled_race import AngledCalibration, AngledController, AngledSupervisorParams
from racing.field.angled_pace import FastPacePlan, PacePlan, PacedSupervisor, corrected_copy
from racing.field.supervisor import SupervisorStop
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState


def sample(at,d):
    return RangeSample(at,RangeStatus.OK,d) if d is not None else RangeSample(at,RangeStatus.TIMEOUT)


def state(at,left=.1655,front=.85,right=.1726):
    return SensorData(sample(at,left),sample(at,front),sample(at,right))


class TestAngledPace(unittest.TestCase):
    def setUp(self):
        self.pace=PacePlan(straight_pct=60,corner_pct=25)
        self.p=FusionParams()
        self.p.vehicle=replace(self.p.vehicle,max_steering_rad=.3844)
        v,stop,credit=self.pace.budget(30)
        self.p.speed=replace(self.p.speed,front_stop_m=stop)
        self.inner=AngledController(self.p)
        self.sup=PacedSupervisor(self.inner,AngledSupervisorParams(
            front_stop_m=stop,v_max_mps=v,front_reliable_range_m=1.,
            side_contact_m=.030,front_age_credit_s=credit),self.pace)

    def step(self,at,**kw):
        return self.sup.step(state(at,**kw),TrackState(at),at)

    def accelerate(self):
        cmd=None
        for i in range(12):
            cmd=self.step(10+i*.0962)
        return cmd

    def test_coast_conversion_no_mutation(self):
        data={"motor":{"speed_table":[{"duty_pct":30,"coast_stop_m":.0037}]}}
        out=corrected_copy(data)
        self.assertEqual(data["motor"]["speed_table"][0]["coast_stop_m"],.0037)
        self.assertEqual(out["motor"]["speed_table"][0]["coast_stop_m"],.00037)
        self.assertAlmostEqual(self.pace.budget(30)[1],.113555)
        self.assertEqual(self.pace.coast100_user_m,.0037)
        self.assertEqual(self.pace.coast80_user_m,.0037)
        for obsolete in (.037,.0037,.00037):
            raw={"motor":{"speed_table":[{"duty_pct":30,"coast_stop_m":obsolete}]}}
            self.assertEqual(corrected_copy(raw)["motor"]["speed_table"][0]["coast_stop_m"],.00037)
            self.assertEqual(raw["motor"]["speed_table"][0]["coast_stop_m"],obsolete)
        self.assertGreater(self.pace.budget(100)[1],self.pace.budget(80)[1])

    def test_straight_requires_distinct_confirmations(self):
        cmd=self.step(10.)
        self.assertAlmostEqual(cmd.motor_pwm,.30)
        s=state(10.)
        for at in (10.03,10.06,10.09):
            cmd=self.sup.step(s,TrackState(at),at)
            self.assertLessEqual(cmd.motor_pwm,.30)
        cmd=self.step(10.12)
        self.assertLessEqual(cmd.motor_pwm,.30)
        cmd=self.step(10.22)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertLessEqual(cmd.motor_pwm,.34+1e-9)

    def test_straight_ramps_to_cap(self):
        cmd=self.accelerate()
        self.assertAlmostEqual(cmd.motor_pwm,.60)
        self.assertAlmostEqual(cmd.steering_rad,0.)

    def test_single_wall_immediately_loses_boost(self):
        self.accelerate()
        cmd=self.step(11.1544,left=None,right=.15)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertGreater(self.sup.sp.v_max_mps,self.pace.budget(30)[0])
        self.assertEqual(self.sup._straight_count,0)

    def test_corner_is_not_boosted_by_default(self):
        self.accelerate()
        self.step(11.1544,left=.70,right=.12)
        cmd=self.step(11.2506,left=.70,right=.115)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertAlmostEqual(cmd.motor_pwm,.25)

    def test_front_timeout_removes_boost(self):
        self.accelerate()
        cmd=self.step(11.1544,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)

    def test_close_front_stops_even_during_high_pace(self):
        self.accelerate()
        with self.assertRaises(SupervisorStop):
            self.step(11.1544,front=.08)

    def test_braking_does_not_use_new_lower_duty_bound(self):
        self.accelerate()
        # Return to low duty on an off-centre pair, while prior high-speed
        # envelope still applies during the following control cycle.
        cmd=self.step(11.1544,left=.19,right=.12)
        self.assertLessEqual(cmd.motor_pwm,.30)
        previous=self.pace.budget(60)[1]
        self.assertAlmostEqual(self.sup.sp.front_stop_m,previous)
        self.step(11.2506,left=.19,right=.12)
        self.assertAlmostEqual(self.sup.sp.front_stop_m,previous)

    def test_cap_contract(self):
        with self.assertRaises(ValueError):
            PacePlan(straight_pct=101)
        with self.assertRaises(ValueError):
            PacePlan(straight_pct=30,corner_pct=40)


class TestFastPace(unittest.TestCase):
    def setUp(self):
        self.pace=FastPacePlan(straight_pct=80,corner_pct=40)
        self.p=FusionParams()
        self.p.vehicle=replace(self.p.vehicle,max_steering_rad=.3844)
        v,stop,credit=self.pace.budget(30)
        self.p.speed=replace(self.p.speed,front_stop_m=stop)
        self.inner=AngledController(self.p,calibration=AngledCalibration(
            general_arc_relax_fraction=self.pace.arc_relax_fraction))
        self.sup=PacedSupervisor(self.inner,AngledSupervisorParams(
            front_stop_m=stop,v_max_mps=v,front_reliable_range_m=1.,
            side_contact_m=.030,front_age_credit_s=credit),self.pace)

    def step(self,at,**kw):
        return self.sup.step(state(at,**kw),TrackState(at),at)

    def accelerate(self):
        for i in range(6):
            cmd=self.step(10+i*.0962)
        self.assertAlmostEqual(cmd.motor_pwm,.80)
        return 10+5*.0962

    def test_two_distinct_confirmations_then_faster_ramp(self):
        s=state(10.)
        self.assertAlmostEqual(self.sup.step(s,TrackState(10.),10.).motor_pwm,.30)
        self.assertAlmostEqual(self.sup.step(s,TrackState(10.03),10.03).motor_pwm,.30)
        cmd=self.step(10.0962)
        self.assertGreater(cmd.motor_pwm,.39)
        self.assertLessEqual(cmd.motor_pwm,.45)
        self.assertEqual(self.sup.debug.pace_reason,"straight_boost")

    def test_reaches_cap(self):
        self.accelerate()

    def test_single_timeout_maintains_but_does_not_raise_active_pace(self):
        self.step(10.)
        before=self.step(10.0962)
        after=self.step(10.1924,front=None)
        self.assertAlmostEqual(after.motor_pwm,before.motor_pwm)
        self.assertTrue(self.sup.debug.pace_front_hold)
        self.assertEqual(self.sup.debug.pace_straight_count,2)

    def test_two_timeouts_remove_boost_and_keep_real_bound(self):
        t=self.accelerate()
        original=self.sup._bound
        self.step(t+.0962,front=None)
        cmd=self.step(t+.1924,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.sup._bound,original)
        self.assertEqual(self.sup.debug.pace_straight_count,0)

    def test_timeout_never_starts_boost(self):
        self.step(10.)
        cmd=self.step(10.0962,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)

    def test_close_front_stop_preserved(self):
        t=self.accelerate()
        with self.assertRaises(SupervisorStop):
            self.step(t+.0962,front=.08)

    def test_side_opening_immediately_cuts_straight_boost(self):
        t=self.accelerate()
        cmd=self.step(t+.0962,left=.70,right=.15)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.sup.debug.pace_straight_count,0)
        self.assertAlmostEqual(self.sup.sp.v_max_mps,self.pace.budget(80)[0])

    def test_corner_pace_scales_with_outer_clearance(self):
        self.step(10.,left=.70,right=.12)
        cmd=self.step(10.0962,left=.70,right=.12)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertLess(cmd.motor_pwm,.40)
        cmd=self.step(10.1924,left=.70,right=.18)
        self.assertAlmostEqual(cmd.motor_pwm,.40)
        cmd=self.step(10.2886,left=.70,right=.065)
        self.assertAlmostEqual(cmd.motor_pwm,.25)

    def test_ordinary_corner_relaxation_only_with_clear_front_and_outer(self):
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.12)
        for i in range(1,6):
            cmd=self.step(10.0962+i*.0962,left=.70,right=.26)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreater(cmd.steering_rad,.80*.3844)
        self.assertLess(cmd.steering_rad,.92*.3844)
        cmd=self.step(10.6734,left=.70,right=.12)
        self.assertGreaterEqual(cmd.steering_rad,.92*.3844-1e-8)

    def test_front_distance_hysteresis_does_not_start_at_hold_threshold(self):
        for i in range(4):
            cmd=self.step(10+i*.0962,front=.67)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.sup.reset()
        t=self.accelerate()
        self.assertAlmostEqual(self.step(t+.0962,front=.67).motor_pwm,.80)

    def trigger_right_spike(self):
        t=self.accelerate()
        self.step(t+.0962,left=.7457,front=.965,right=.1494)
        at=t+.1924
        cmd=self.step(at,left=None,front=.8457,right=.0243)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.sup.debug.mode,"ANGLED_SIDE_RECHECK")
        self.assertEqual(self.sup.debug.pace_reason,"side_recheck_trigger")
        self.assertEqual(self.sup.debug.side_recheck_side,"right")
        return at

    def test_actual_right_spike_stops_then_resumes_low_after_new_echoes(self):
        at=self.trigger_right_spike()
        for i in range(1,4):
            cmd=self.step(at+i*.0962,left=None,right=.1494)
            self.assertEqual(cmd.motor_pwm,0.)
        cmd=self.step(at+4*.0962,left=None,right=.1494)
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertEqual(self.sup.debug.pace_reason,"side_recheck_clear")
        for i in range(5,10):
            cmd=self.step(at+i*.0962)
            self.assertLessEqual(cmd.motor_pwm,.25)
        self.assertEqual(self.sup._straight_count,0)
        self.assertEqual(self.sup._side_recheck_count,1)

    def test_same_retained_close_echo_does_not_count_as_confirmation(self):
        at=self.trigger_right_spike()
        s=state(at,left=None,front=.8457,right=.0243)
        for dt in (.032,.064):
            cmd=self.sup.step(s,TrackState(at+dt),at+dt)
            self.assertEqual(cmd.motor_pwm,0.)
            self.assertEqual(self.sup.debug.side_recheck_clear,0)

    def test_second_distinct_contact_ends_trial(self):
        at=self.trigger_right_spike()
        with self.assertRaises(SupervisorStop):
            self.step(at+.0962,left=None,right=.025)

    def test_persistent_gradual_close_is_not_recoverable(self):
        t=self.accelerate()
        self.step(t+.0962,left=.70,right=.07)
        with self.assertRaises(SupervisorStop):
            self.step(t+.1924,left=None,right=.0243)

    def test_recheck_never_restarts_without_clear_front(self):
        at=self.trigger_right_spike()
        for i in range(1,5):
            cmd=self.step(at+i*.0962,left=None,right=.1494,front=None)
            self.assertEqual(cmd.motor_pwm,0.)
        with self.assertRaises(SupervisorStop):
            self.step(at+5*.0962,left=None,right=.1494,front=.08)

    def test_recovery_limit_and_disable(self):
        self.pace=replace(self.pace,side_recheck_enabled=0)
        self.sup.pace=self.pace
        t=self.accelerate()
        self.step(t+.0962,left=.7457,right=.1494)
        with self.assertRaises(SupervisorStop):
            self.step(t+.1924,left=None,right=.0243)

    def test_no_more_than_two_rechecks(self):
        t=self.accelerate()
        self.sup._side_recheck_count=2
        self.step(t+.0962,left=.7457,right=.1494)
        with self.assertRaises(SupervisorStop):
            self.step(t+.1924,left=None,right=.0243)

    def trigger_front_spike(self):
        self.pace=replace(self.pace,straight_pct=100)
        self.sup.pace=self.pace
        for i in range(8):
            cmd=self.step(10+i*.0962)
        self.assertAlmostEqual(cmd.motor_pwm,1.)
        t=10+7*.0962
        self.step(t+.0962,left=.70,right=.12,front=.786)
        at=t+.1924
        cmd=self.step(at,left=None,right=.094923,front=.223314)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.sup.debug.mode,"ANGLED_FRONT_RECHECK")
        self.assertEqual(self.sup.debug.pace_reason,"front_recheck_trigger")
        self.assertAlmostEqual(self.sup.sp.front_stop_m,self.pace.budget(100)[1])
        return at

    def test_front_spike_stops_and_only_resumes_after_fresh_clearance(self):
        at=self.trigger_front_spike()
        for i in range(1,6):
            cmd=self.step(at+i*.0962,left=None,right=.15)
            self.assertEqual(cmd.motor_pwm,0.)
        cmd=self.step(at+6*.0962,left=None,right=.15)
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertEqual(self.sup.debug.pace_reason,"front_recheck_clear")
        for i in range(7,12):
            cmd=self.step(at+i*.0962,left=None,right=.15)
            self.assertLessEqual(cmd.motor_pwm,.25)
        self.assertEqual(self.sup._straight_count,0)

    def test_front_recheck_second_close_echo_terminates(self):
        at=self.trigger_front_spike()
        with self.assertRaises(SupervisorStop):
            self.step(at+.0962,left=None,right=.15,front=.223314)

    def test_front_recheck_repeated_old_echo_cannot_resume(self):
        at=self.trigger_front_spike()
        s=state(at,left=None,right=.094923,front=.223314)
        for dt in (.032,.064):
            cmd=self.sup.step(s,TrackState(at+dt),at+dt)
            self.assertEqual(cmd.motor_pwm,0.)
            self.assertEqual(self.sup.debug.front_recheck_clear,0)

    def test_front_recheck_timeout_cannot_resume(self):
        at=self.trigger_front_spike()
        # A new unavailable echo may either end the trial or leave PWM zero.
        try:
            cmd=self.step(at+.0962,left=None,right=.15,front=None)
        except SupervisorStop:
            return
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(self.sup.debug.front_recheck_clear,0)

    def test_front_recheck_does_not_mask_side_contact(self):
        at=self.trigger_front_spike()
        with self.assertRaises(SupervisorStop):
            self.step(at+.0962,left=None,right=.025,front=.85)

    def test_straight_front_obstacle_still_terminates(self):
        t=self.accelerate()
        with self.assertRaises(SupervisorStop):
            self.step(t+.0962,front=.223314)

    def test_front_recheck_can_be_disabled(self):
        self.pace=replace(self.pace,front_recheck_enabled=0)
        self.sup.pace=self.pace
        t=self.accelerate()
        self.step(t+.0962,left=.70,right=.12,front=.786)
        with self.assertRaises(SupervisorStop):
            self.step(t+.1924,left=None,right=.094923,front=.223314)

    def test_side_trend_preview_reduces_pace_before_side_opening(self):
        t=self.accelerate()
        cmd=self.step(t+.0962,right=.133)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.sup.debug.pace_reason,"corner_preview_brake")
        self.assertEqual(self.sup.debug.corner_preview_side,"right")
        self.assertAlmostEqual(self.sup.sp.front_stop_m,self.pace.budget(80)[1])
        cmd=self.step(t+.1924)
        self.assertLessEqual(cmd.motor_pwm,.30)

    def test_corner_preview_disable_keeps_legacy_configuration(self):
        self.pace=replace(self.pace,corner_preview_enabled=0)
        self.sup.pace=self.pace
        t=self.accelerate()
        self.step(t+.0962,right=.133)
        self.assertEqual(self.sup.debug.corner_preview_side,"")

    def test_phased_corner_cap_is_opt_in_and_bounded(self):
        self.assertEqual(FastPacePlan(straight_pct=80,corner_pct=60).corner_pct,60)
        with self.assertRaises(ValueError):
            PacePlan(straight_pct=80,corner_pct=50)
        with self.assertRaises(ValueError):
            FastPacePlan(straight_pct=80,corner_pct=65)

    def enter_phased_corner(self):
        self.pace=replace(self.pace,corner_pct=60)
        self.sup.pace=self.pace
        self.step(10.,left=.70,right=.12)
        cmd=self.step(10.0962,left=.70,right=.12)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertLessEqual(cmd.motor_pwm,.40)
        return 10.0962

    def test_phased_corner_waits_then_reaches_cap(self):
        at=self.enter_phased_corner()
        for i in range(1,4):
            cmd=self.step(at+i*.0962,left=.70,right=.20)
            self.assertLessEqual(cmd.motor_pwm,.40)
        for i in range(4,8):
            cmd=self.step(at+i*.0962,left=.70,right=.20)
        self.assertAlmostEqual(cmd.motor_pwm,.60)
        self.assertEqual(self.sup.debug.corner_phase,"corner_arc")
        self.assertGreaterEqual(self.sup.debug.corner_clear_samples,2)
        self.assertAlmostEqual(self.sup.debug.corner_outer_pred_m,.20)

    def test_phased_corner_falling_outer_echo_immediately_removes_boost(self):
        at=self.enter_phased_corner()
        for i in range(1,8):
            cmd=self.step(at+i*.0962,left=.70,right=.20)
        self.assertAlmostEqual(cmd.motor_pwm,.60)
        cmd=self.step(at+8*.0962,left=.70,right=.12)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertLess(self.sup.debug.corner_outer_pred_m,.105)
        self.assertEqual(self.sup.debug.corner_clear_samples,0)

    def test_phased_corner_retained_samples_do_not_confirm(self):
        at=self.enter_phased_corner()
        for i in range(1,4):
            self.step(at+i*.0962,left=.70,right=.20)
        t=at+3*.0962
        s=state(t,left=.70,right=.20)
        for dt in (.032,.064,.096):
            cmd=self.sup.step(s,TrackState(t+dt),t+dt)
            self.assertLessEqual(cmd.motor_pwm,.40)
        self.assertLess(self.sup.debug.corner_clear_samples,2)

    def test_phased_corner_recent_high_duty_keeps_entry_low(self):
        self.pace=replace(self.pace,corner_pct=60)
        self.sup.pace=self.pace
        t=self.accelerate()
        self.step(t+.0962,left=.70,right=.12)
        # Two distinct openings plus a close outer echo are required
        # to establish the turn. A wide echo alone cannot arm it.
        cmd=self.step(t+.1924,left=.70,right=.12)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertLessEqual(cmd.motor_pwm,.30)
        cmd=self.step(t+.2886,left=.70,right=.20)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.sup.debug.corner_phase,"corner_entry")
        self.assertEqual(self.sup.debug.corner_clear_samples,0)
        self.assertAlmostEqual(self.sup.sp.front_stop_m,self.pace.budget(80)[1])

    def test_phased_corner_unconfirmed_opening_keeps_uncertain_low(self):
        self.pace=replace(self.pace,corner_pct=60)
        self.sup.pace=self.pace
        t=self.accelerate()
        self.step(t+.0962,left=.70,right=.12)
        cmd=self.step(t+.1924,left=.70,right=.20)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.sup.debug.corner_phase,"corner_uncertain")
        self.assertEqual(self.sup.debug.corner_clear_samples,0)
        self.assertAlmostEqual(self.sup.sp.front_stop_m,self.pace.budget(80)[1])

    def test_phased_corner_front_timeout_or_near_side_cuts_boost(self):
        at=self.enter_phased_corner()
        for i in range(1,8):
            cmd=self.step(at+i*.0962,left=.70,right=.20)
        self.assertAlmostEqual(cmd.motor_pwm,.60)
        cmd=self.step(at+8*.0962,left=.70,right=.20,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertEqual(self.sup.debug.corner_clear_samples,0)
        cmd=self.step(at+9*.0962,left=.70,right=.065)
        self.assertLessEqual(cmd.motor_pwm,.25)

    def test_phased_corner_close_front_remains_terminal(self):
        at=self.enter_phased_corner()
        for i in range(1,8):
            self.step(at+i*.0962,left=.70,right=.20)
        with self.assertRaises(SupervisorStop):
            self.step(at+8*.0962,left=.70,right=.20,front=.08)

    def enable_early_turn(self):
        self.pace=replace(self.pace,corner_pct=50,early_turn_enabled=1)
        self.sup.pace=self.pace
        self.inner.c=replace(self.inner.c,early_turn_enabled=True)

    def test_v6_c3_pair_trend_brakes_and_presteers_before_opening(self):
        self.enable_early_turn()
        t=self.accelerate()
        # C3 trace: both sensors trend coherently before the inner wall opens.
        a=t+.0962
        cmd=self.step(a,left=.198086,right=.142283,front=.851174)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.sup.debug.early_turn_dir,1)
        self.assertEqual(self.sup.debug.pace_reason,"early_turn_prepare")
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertGreaterEqual(cmd.steering_rad,.54*.3844)
        self.assertAlmostEqual(self.sup.sp.front_stop_m,self.pace.budget(80)[1])
        cmd=self.step(a+.032,left=.617597,right=.142283,front=.851174)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.sup.debug.early_turn_source,"opening_after_trend")
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertGreaterEqual(cmd.steering_rad,.79*.3844)
        # Second distinct opening confirms even before outer range <=.125.
        cmd=self.step(a+.1282,left=.597729,right=.142283,front=.801681)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreaterEqual(cmd.steering_rad,.90*.3844)
        self.assertLessEqual(cmd.motor_pwm,.40)

    def test_v6_mirrored_pair_trend_prepares_right(self):
        self.enable_early_turn()
        t=self.accelerate()
        cmd=self.step(t+.0962,left=.135,right=.210,front=.85)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.sup.debug.early_turn_dir,-1)
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertLessEqual(cmd.steering_rad,-.54*.3844)

    def test_v6_open_start_without_pair_history_not_previewed(self):
        self.enable_early_turn()
        for i in range(5):
            cmd=self.step(10+i*.0962,left=None,right=.17)
            self.assertEqual(self.inner.debug.turn_dir,0)
            self.assertEqual(self.sup.debug.early_turn_dir,0)
            self.assertLessEqual(cmd.motor_pwm,.30)

    def test_v6_lone_opening_and_centered_outer_not_previewed(self):
        self.enable_early_turn()
        t=self.accelerate()
        cmd=self.step(t+.0962,left=.70,right=.17)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.sup.debug.early_turn_dir,0)
        self.assertLessEqual(cmd.motor_pwm,.30)

    def test_v6_preview_expires_on_retained_pair(self):
        self.enable_early_turn()
        t=self.accelerate()+.0962
        s=state(t,left=.198086,right=.142283)
        self.sup.step(s,TrackState(t),t)
        for dt in (.03,.06,.09,.12,.15,.18,.19):
            cmd=self.sup.step(s,TrackState(t+dt),t+dt)
        self.assertEqual(self.sup.debug.early_turn_dir,0)
        self.assertLessEqual(cmd.motor_pwm,.30)

    def test_v6_centered_return_cancels_preview(self):
        self.enable_early_turn()
        t=self.accelerate()
        self.step(t+.0962,left=.198086,right=.142283)
        self.assertEqual(self.sup.debug.early_turn_dir,1)
        self.step(t+.1924)
        self.assertEqual(self.sup.debug.early_turn_dir,0)
        self.assertEqual(self.inner.debug.turn_dir,0)

    def test_v6_preview_cannot_override_front_contact(self):
        self.enable_early_turn()
        t=self.accelerate()
        self.step(t+.0962,left=.198086,right=.142283)
        with self.assertRaises(SupervisorStop):
            self.step(t+.1924,left=.70,right=.142,front=.08)

    def test_v6_disabled_by_default(self):
        t=self.accelerate()
        self.step(t+.0962,left=.198086,right=.142283)
        self.assertEqual(self.sup.debug.early_turn_dir,0)
        self.assertEqual(self.inner.debug.turn_dir,0)

    def enter_exit_flow(self):
        self.pace=replace(self.pace,corner_pct=50,exit_flow_enabled=1)
        self.sup.pace=self.pace
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.12)
        self.assertEqual(self.inner.debug.turn_dir,1)
        cmd=self.step(10.1924,left=.22,right=.118)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertLessEqual(cmd.motor_pwm,.30)
        cmd=self.step(10.2886,left=.22,right=.118)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.inner.debug.mode,"ANGLED_PAIR")
        self.assertEqual(self.sup.debug.pace_reason,"exit_flow_recenter")
        self.assertTrue(self.sup.debug.exit_flow_active)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertLessEqual(cmd.motor_pwm,.60)
        self.assertGreater(cmd.steering_rad,self.pace.straight_steer_rad)
        self.assertEqual(self.sup._straight_count,0)
        return 10.2886,cmd

    def test_v7_exit_flow_accelerates_while_pd_recenters(self):
        t,cmd=self.enter_exit_flow()
        self.assertAlmostEqual(cmd.steering_rad,self.inner._steer)
        self.assertGreater(self.sup.debug.exit_flow_target_pct,35.)
        cmd=self.step(t+.0962,left=.19,right=.145)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertEqual(self.sup.debug.pace_reason,"exit_flow_recenter")
        cmd=self.step(t+.1924)
        self.assertGreater(cmd.motor_pwm,.30)
        for i in range(3,9):
            cmd=self.step(t+i*.0962)
        self.assertAlmostEqual(cmd.motor_pwm,.80)
        self.assertFalse(self.sup.debug.exit_flow_active)

    def test_v7_exit_flow_closing_side_cancels_immediately(self):
        t,_=self.enter_exit_flow()
        cmd=self.step(t+.0962,left=.22,right=.106)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertFalse(self.sup.debug.exit_flow_active)
        self.assertEqual(self.sup.debug.pace_reason,"exit_flow_cancel")

    def test_v7_exit_flow_new_opening_cannot_keep_boost(self):
        t,_=self.enter_exit_flow()
        cmd=self.step(t+.0962,left=.22,right=.70)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertFalse(self.sup.debug.exit_flow_active)

    def test_v7_exit_flow_front_timeout_cancels(self):
        t,_=self.enter_exit_flow()
        cmd=self.step(t+.0962,left=.22,right=.118,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertFalse(self.sup.debug.exit_flow_active)

    def test_v7_exit_flow_close_front_stop_preserved(self):
        t,_=self.enter_exit_flow()
        with self.assertRaises(SupervisorStop):
            self.step(t+.0962,left=.22,right=.118,front=.08)

    def test_v7_exit_flow_not_armed_at_start(self):
        self.pace=replace(self.pace,corner_pct=50,exit_flow_enabled=1)
        self.sup.pace=self.pace
        cmd=self.step(10.,left=.22,right=.118)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertFalse(self.sup.debug.exit_flow_active)

    def test_v7_disabled_preserves_old_recenter_pace(self):
        self.pace=replace(self.pace,corner_pct=50)
        self.sup.pace=self.pace
        self.step(10.,left=.70,right=.12)
        self.step(10.0962,left=.70,right=.12)
        self.step(10.1924,left=.22,right=.118)
        cmd=self.step(10.2886,left=.22,right=.118)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertFalse(self.sup.debug.exit_flow_active)

    def test_v8_exit_wait_then_resumes_on_fresh_safe_pair(self):
        self.pace=replace(self.pace,exit_flow_enabled=1,adaptive_exit_enabled=1)
        self.sup.pace=self.pace
        t,_=self.enter_exit_flow()
        cmd=self.step(t+.0962,left=.22,right=.101)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertTrue(self.sup.debug.exit_flow_active)
        self.assertEqual(self.sup.debug.pace_reason,"exit_flow_wait")
        self.assertEqual(self.sup.debug.exit_flow_reason,"side_margin")
        cmd=self.step(t+.1924,left=.20,right=.135)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertTrue(self.sup.debug.exit_flow_active)
        self.assertEqual(self.sup.debug.pace_reason,"exit_flow_recenter")

    def test_v8_exit_wait_never_uses_retained_echo_to_resume(self):
        self.pace=replace(self.pace,exit_flow_enabled=1,adaptive_exit_enabled=1)
        self.sup.pace=self.pace
        t,_=self.enter_exit_flow()
        s=state(t+.0962,left=.22,right=.101)
        self.sup.step(s,TrackState(t+.0962),t+.0962)
        for dt in (.032,.064):
            cmd=self.sup.step(s,TrackState(t+.0962+dt),t+.0962+dt)
            self.assertLessEqual(cmd.motor_pwm,.30)
            self.assertEqual(self.sup.debug.pace_reason,"exit_flow_wait")

    def test_v8_exit_front_timeout_waits_for_new_clear_echo(self):
        self.pace=replace(self.pace,exit_flow_enabled=1,adaptive_exit_enabled=1)
        self.sup.pace=self.pace
        t,_=self.enter_exit_flow()
        cmd=self.step(t+.0962,left=.20,right=.135,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertTrue(self.sup.debug.exit_flow_active)
        cmd=self.step(t+.1924,left=.19,right=.145,front=.85)
        self.assertGreater(cmd.motor_pwm,.30)

    def test_v8_exit_new_opening_ends_retry_window(self):
        self.pace=replace(self.pace,exit_flow_enabled=1,adaptive_exit_enabled=1)
        self.sup.pace=self.pace
        t,_=self.enter_exit_flow()
        cmd=self.step(t+.0962,left=.22,right=.70)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertFalse(self.sup.debug.exit_flow_active)

    def test_v8_exit_hard_stop_unchanged(self):
        self.pace=replace(self.pace,exit_flow_enabled=1,adaptive_exit_enabled=1)
        self.sup.pace=self.pace
        t,_=self.enter_exit_flow()
        with self.assertRaises(SupervisorStop):
            self.step(t+.0962,left=.22,right=.118,front=.08)

    def enable_early_turn_v2(self):
        self.enable_early_turn()
        self.pace=replace(self.pace,early_turn_v2_enabled=1)
        self.sup.pace=self.pace
        self.inner.c=replace(self.inner.c,early_turn_v2_enabled=True)

    def test_v8_c3_asynchronous_opening_and_outer_drop(self):
        self.enable_early_turn_v2()
        t=self.accelerate()
        self.step(t+.032,left=.174,right=.169,front=.962)
        a=t+.0962
        s=SensorData(sample(a,.724),sample(t+.064,.962),sample(t+.032,.169))
        cmd=self.sup.step(s,TrackState(a),a)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.sup.debug.early_turn_dir,0)
        b=t+.1282
        s=SensorData(sample(a,.724),sample(t+.064,.962),sample(b,.133))
        cmd=self.sup.step(s,TrackState(b),b)
        self.assertEqual(self.inner.debug.turn_dir,0)
        self.assertEqual(self.sup.debug.early_turn_source,"opening_outer_trend")
        self.assertAlmostEqual(cmd.motor_pwm,.25)
        self.assertGreater(cmd.steering_rad,.15)
        at=t+.1924
        s=SensorData(sample(at,None),sample(t+.16,.923),sample(b,.133))
        self.sup.step(s,TrackState(at),at)
        self.assertEqual(self.inner.debug.turn_dir,1)

    def test_v8_opening_alone_never_presteers(self):
        self.enable_early_turn_v2()
        t=self.accelerate()
        for i in range(1,4):
            cmd=self.step(t+i*.0962,left=.72,right=.17)
            self.assertEqual(self.inner.debug.turn_dir,0)
            self.assertEqual(self.sup.debug.early_turn_dir,0)
            self.assertLessEqual(cmd.motor_pwm,.30)

    def test_v8_open_start_never_presteers_without_pair_history(self):
        self.enable_early_turn_v2()
        for i,right in enumerate((.17,.15,.14)):
            cmd=self.step(10+i*.0962,left=None,right=right)
            self.assertEqual(self.inner.debug.turn_dir,0)
            self.assertEqual(self.sup.debug.early_turn_dir,0)

    def test_v8_option_dependencies(self):
        with self.assertRaises(ValueError):
            FastPacePlan(adaptive_exit_enabled=1)
        with self.assertRaises(ValueError):
            FastPacePlan(early_turn_v2_enabled=1)

    def test_fast_plan_limits(self):
        with self.assertRaises(ValueError):
            FastPacePlan(accel_pct_s=200.)
        with self.assertRaises(ValueError):
            FastPacePlan(straight_confirm=1)
        with self.assertRaises(ValueError):
            FastPacePlan(arc_relax_fraction=.2)


if __name__=="__main__":
    unittest.main()
