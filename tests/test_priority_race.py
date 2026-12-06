import unittest
from dataclasses import replace
from racing.field.priority_race import PriorityRace,progressive_fraction
import math
from racing.field.target_tune import Tuning
from racing.field.image_corner import ImageCue,with_image_cue
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState


class PriorityRaceTests(unittest.TestCase):
    def setUp(self):
        self.t=replace(Tuning(),priority_control=True,image_corner=True,
                       course_prior_start=2,race_line_offset_m=.04,
                       straight_pct=80,curve_pct=60,approach_pct=50,
                       turn_start_m=.80)
        self.c=PriorityRace(FusionParams(),100,self.t)
        self.now=1.
    def tick(self,l=.15,r=.15,f=.9,d=0,bilateral=False,row=0.,ls=0,rs=0,curvature=None,
             path=None,kind="",heading=None):
        self.now+=.1
        s=lambda x:RangeSample(self.now,RangeStatus.INVALID) if x is None else RangeSample(self.now,RangeStatus.OK,x)
        v=with_image_cue(TrackState(self.now,True,centerline=path or ((.2,0.),),
                                    confidence=.8,curvature_inv_m=curvature,
                                    heading_error_rad=heading),ImageCue(d,bilateral,left_span=ls,right_span=rs,center_row=row),kind)
        out=self.c.step(SensorData(s(l),s(f),s(r)),v,self.now)
        self.c.last_moving=out.motor_pwm>0
        return out
    def arm(self):
        for _ in range(4): self.tick()
    def test_outside_and_prepare(self):
        self.arm()
        self.assertAlmostEqual(self.c.target_offset,.04)
        self.assertLess(self.tick().steering_rad,0.)
        self.tick(d=1)
        self.assertEqual(self.c.phase,"PREPARE")
        self.assertAlmostEqual(self.c.target_offset,.04)
        self.tick(d=-1)
        self.assertEqual(self.c.phase,"PREPARE")
        self.assertEqual(self.c.armed_direction,1)
    def test_front_trigger_and_angle(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.assertEqual(self.c.phase,"PREPARE")
        self.tick(f=.79)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera")
        self.assertAlmostEqual(self.c.requested,.25*self.c.p.vehicle.max_steering_rad)
        self.tick(f=.79)
        self.assertGreater(self.c.requested,.25*self.c.p.vehicle.max_steering_rad)
    def test_wrong_cue_no_turn(self):
        self.arm()
        for _ in range(5): self.tick(f=.75,d=-1)
        self.assertEqual(self.c.phase,"STRAIGHT")
    def test_stop_priority(self):
        self.arm()
        out=self.tick(f=.10,d=1)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"FRONT_STOP")
    def test_side_outlier_stops_then_recover(self):
        self.arm()
        out=self.tick(r=.06)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"SIDE_ECHO_CHECK")
        self.tick(r=.15)
        self.assertEqual(self.c.phase,"STRAIGHT")
    def test_real_near_overrides_turn(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.tick(l=.07,f=.79)
        self.tick(l=.07,f=.79)
        self.assertEqual(self.c.debug.mode,"PRIORITY_NEAR_LEFT")
        self.assertLess(self.c.requested,0.)
    def test_exit_requires_opening(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        for _ in range(7): self.tick(f=.85)
        self.assertEqual(self.c.corner,2)
        for _ in range(4): self.tick(l=.35,r=.13,f=.85)
        self.assertTrue(self.c.opening_seen)
        for _ in range(6): self.tick(l=.15,r=.15,f=.85)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")
    def test_off_center_exit_restores_right_target(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        for _ in range(4): self.tick(l=.35,r=.13,f=.85)
        self.assertTrue(self.c.opening_seen)
        for _ in range(3): self.tick(l=.095,r=.211,f=.85)
        self.assertEqual(self.c.phase,"RECOVER")
        self.assertGreater(self.c.target_offset,0.)
        self.assertLess(self.c.requested,0.)
        for _ in range(4): self.tick(l=.095,r=.211,f=.85)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertLess(self.c.requested,0.)

    def test_image_exit_needs_rotation_and_fresh_bilateral(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        for _ in range(6): self.tick(l=.095,r=.211,f=.85,bilateral=True)
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.phase,"TURN")
        self.c.turn_yaw=1.1
        for _ in range(3): self.tick(l=.095,r=.211,f=.85)
        self.assertEqual(self.c.phase,"TURN")
        for _ in range(5): self.tick(l=.095,r=.211,f=.85,bilateral=True)
        self.assertEqual(self.c.corner,3)

    def test_near_guard_records_opening_and_keeps_authority(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        for _ in range(4): self.tick(l=.35,r=.07,f=.85)
        self.assertTrue(self.c.opening_seen)
        self.assertEqual(self.c.debug.mode,"PRIORITY_NEAR_RIGHT")
        self.assertEqual(self.c.corner,2)
        self.assertGreater(self.c.requested,0.)

    def enable_progressive(self,immediate=False):
        rows=[dict(duty_pct=80,speed_mps=1.1,coast_stop_m=.02),
              dict(duty_pct=100,speed_mps=1.45,coast_stop_m=.025)]
        self.c=PriorityRace(FusionParams(),100,replace(self.t,progressive_turn=True,
                           camera_immediate_turn=immediate),rows)

    def test_immediate_camera_turn_above_old_threshold(self):
        self.enable_progressive(immediate=True)
        self.arm()
        self.tick(f=.93,d=1)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera")
        self.assertEqual(self.c.front_count,0)
        self.assertAlmostEqual(self.c.requested,.25*self.c.p.vehicle.max_steering_rad)
        self.assertAlmostEqual(self.c.debug.target_pwm,.50)

    def test_immediate_wrong_direction_still_rejected(self):
        self.enable_progressive(immediate=True)
        self.arm()
        for _ in range(5): self.tick(f=.93,d=-1)
        self.assertEqual(self.c.phase,"STRAIGHT")

    def test_immediate_retains_front_and_side_protection(self):
        self.enable_progressive(immediate=True)
        self.arm()
        out=self.tick(f=.10,d=1)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"FRONT_STOP")
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.tick(r=.07,f=.93,d=1)
        self.assertNotEqual(self.c.phase,"TURN")
        self.tick(r=.07,f=.93,d=1)
        self.assertEqual(self.c.debug.mode,"PRIORITY_NEAR_RIGHT")
        self.assertNotEqual(self.c.phase,"TURN")

    def test_immediate_requires_progressive(self):
        with self.assertRaises(ValueError):
            replace(self.t,camera_immediate_turn=True).validate()

    def test_progressive_profile(self):
        def f(d): return progressive_fraction(math.radians(d),.25,1.,30.,55.,90.)
        self.assertAlmostEqual(f(0),.25)
        self.assertGreater(f(15),f(0))
        self.assertAlmostEqual(f(30),1.)
        self.assertAlmostEqual(f(55),1.)
        self.assertGreater(f(65),f(80))
        self.assertAlmostEqual(f(90),0.)
        self.assertEqual(f(110),0.)

    def test_progressive_uses_mapped_movement_not_elapsed(self):
        self.enable_progressive()
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.tick(f=.79)
        self.assertAlmostEqual(self.c.turn_feedforward,.25*self.c.p.vehicle.max_steering_rad)
        self.c.mapped(self.now,80,.3)
        self.c.mapped(self.now+.1,0,.3)
        yaw=self.c.turn_yaw
        self.assertGreater(yaw,0.)
        self.c.mapped(self.now+.2,0,.3)
        self.assertAlmostEqual(self.c.turn_yaw,yaw)
        self.tick(f=.79)
        self.assertGreater(self.c.turn_feedforward,.25*self.c.p.vehicle.max_steering_rad)

    def test_progressive_exit_does_not_rearm_on_bad_echo(self):
        self.enable_progressive()
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.c.turn_yaw=1.1
        self.c.opening_seen=True
        self.tick(f=.85)
        self.assertEqual(self.c.phase,"TURN") # minimum turn elapsed
        for _ in range(3): self.tick(l=.15,r=.15,f=.85)
        self.assertEqual(self.c.phase,"RECOVER")
        self.tick(l=.15,r=.15,f=self.c.p.speed.front_stop_m+.10)
        self.assertEqual(self.c.phase,"RECOVER")
        self.assertEqual(self.c.debug.mode,"PRIORITY_EXIT_UNCERTAIN")
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.turn_feedforward,0.)

    def test_progressive_no_timer_only_exit(self):
        self.enable_progressive()
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.c.turn_yaw=math.pi/2
        for _ in range(6): self.tick(f=.85)
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.debug.mode,"PRIORITY_EXIT_CHECK")

    def test_contact_invalid_cannot_resume_turn(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.tick(l=.02).motor_pwm,0.)
        self.assertEqual(self.tick(l=None).motor_pwm,0.)
        self.assertTrue(self.c.guard_left.contact)
        self.assertEqual(self.tick(l=.15).motor_pwm,0.)
        self.tick(l=.15)
        self.assertFalse(self.c.guard_left.active)

    def test_side_missing_during_turn_stops(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.assertEqual(self.tick(l=None).motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_SIDE_UNKNOWN")

    def test_camera_row_gate(self):
        self.enable_progressive(immediate=True)
        self.c=PriorityRace(FusionParams(),100,
                            replace(self.c.tune,camera_turn_row_px=80.),
                            [dict(duty_pct=80,speed_mps=1.1,coast_stop_m=.02),
                             dict(duty_pct=100,speed_mps=1.45,coast_stop_m=.025)])
        self.arm()
        self.tick(f=.93,d=1,row=70.)
        self.assertEqual(self.c.phase,"PREPARE")
        self.tick(f=.93,d=0,row=85.)
        self.assertEqual(self.c.phase,"PREPARE")
        self.tick(f=.93,d=-1,row=85.)
        self.assertEqual(self.c.phase,"PREPARE")
        self.assertAlmostEqual(self.c.debug.target_pwm,.80)
        self.tick(f=.93,d=0,row=85.,ls=2,rs=9)
        self.assertEqual(self.c.phase,"PREPARE")
        self.tick(f=.93,d=0,row=85.,ls=2,rs=9)
        self.assertEqual(self.c.phase,"TURN")
        self.assertLessEqual(self.c._pwm,.50)

    def test_row_gate_expiry_stops_not_straight(self):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,camera_turn_row_px=65.)
        self.arm()
        self.tick(d=1,row=60.)
        self.c.cue_at=self.now-2.
        out=self.tick(row=61.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_CAMERA_GATE_EXPIRED")
        self.assertEqual(self.tick(d=1,row=70.).motor_pwm,0.)

    def test_missed_opening_stops_even_with_near_guard(self):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,camera_turn_row_px=65.)
        self.arm()
        self.tick(d=1,row=60.)
        first=self.tick(l=.41,r=.04,row=60.)
        self.assertEqual(first.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"SIDE_ECHO_CHECK")
        self.assertEqual(self.c.open_count,1)
        out=self.tick(l=.41,r=.04,row=60.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_CAMERA_GATE_MISSED")
        self.assertGreater(out.steering_rad,0.)
        self.assertEqual(self.tick(l=.15,r=.15,d=1,row=70.).motor_pwm,0.)
        self.assertEqual(self.c.gate_failure,"PRIORITY_CAMERA_GATE_MISSED")

    def test_missed_opening_needs_distinct_valid_echoes(self):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,camera_turn_row_px=65.)
        self.arm()
        self.tick(d=1,row=60.)
        self.tick(l=.41,r=.04,row=60.)
        stamp=self.c.open_stamp
        self.assertEqual(self.c.open_count,1)
        # Reusing the same inner echo is not independent confirmation.
        self.assertEqual(self.c._observe_opening(1,
            RangeSample(stamp,RangeStatus.OK,.41),
            RangeSample(stamp,RangeStatus.OK,.04)),0)
        self.tick(l=None,r=.04,row=60.)
        self.assertEqual(self.c.open_count,0)
        self.assertFalse(self.c.gate_failure)

    def test_soft_offset_yields_without_pace_penalty(self):
        self.c=PriorityRace(FusionParams(),100,replace(self.t,race_line_offset_m=.06))
        self.arm()
        for _ in range(4):
            out=self.tick(l=.18,r=.099)
        self.assertAlmostEqual(self.c.debug.target_pwm,.80)
        self.assertGreaterEqual(out.steering_rad,0.)

    def test_very_close_wall_never_powers_escape(self):
        self.arm()
        self.c._steer=.25
        self.tick(r=.042)
        out=self.tick(r=.042)
        self.assertEqual(out.motor_pwm,0.)
        self.assertGreater(out.steering_rad,0.)

    def test_emergency_steering_bypasses_slew_on_pending_echo(self):
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.c._steer=.35
        out=self.tick(l=.07,f=.79)
        self.assertEqual(out.motor_pwm,0.)
        self.assertLess(out.steering_rad,0.)
        self.assertEqual(self.c.debug.mode,"SIDE_ECHO_CHECK")

    def test_predictive_inner_wall_guard(self):
        self.enable_progressive()
        self.arm()
        self.tick(f=.79,d=1)
        self.tick(f=.79)
        self.c._steer=.35
        out=self.tick(l=.11,f=.79)
        self.assertEqual(self.c.debug.mode,"PRIORITY_NEAR_LEFT")
        self.assertEqual(out.motor_pwm,0.)
        self.assertLess(out.steering_rad,0.)

    def test_six_cm_offset_and_narrow_corridor_limit(self):
        self.c=PriorityRace(FusionParams(),100,replace(self.t,race_line_offset_m=.06))
        self.arm()
        self.assertAlmostEqual(self.c.target_offset,.06)
        for _ in range(4): self.tick(l=.13,r=.13)
        self.assertAlmostEqual(self.c.target_offset,.04)

    def test_offset_above_four_requires_priority(self):
        with self.assertRaises(ValueError):
            replace(self.t,priority_control=False,camera_corner_control=True,
                    race_line_offset_m=.06).validate()

    def start_row_return_trial(self):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,camera_turn_row_px=65.)
        self.arm()
        self.tick(d=1,row=65.)
        self.tick(d=1,row=65.)
        self.assertEqual(self.c.phase,"TURN")
        self.tick(row=79.,curvature=1.5)
        self.c.turn_yaw=math.radians(73.)
        for _ in range(3):
            self.tick(row=79.,curvature=.2)

    def test_ridge_return_without_bilateral_or_opening(self):
        self.start_row_return_trial()
        for _ in range(3):
            self.tick(l=.175,r=.15,row=66.,curvature=.2,rs=18)
        self.assertEqual(self.c.phase,"RECOVER")
        self.assertEqual(self.c.exit_evidence,"ridge_return")
        self.assertFalse(self.c.opening_seen)
        for _ in range(3):
            self.tick(l=.175,r=.15,row=66.,curvature=.2,rs=18)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")

    def test_ridge_return_rejects_yaw_only_and_high_curvature(self):
        self.start_row_return_trial()
        for _ in range(4):
            self.tick(row=66.,curvature=1.5)
        self.assertEqual(self.c.phase,"TURN")
        for _ in range(3):
            self.tick(row=79.,curvature=.2)
        self.assertEqual(self.c.phase,"TURN")
        self.c.turn_yaw=math.radians(45.)
        for _ in range(3):
            self.tick(row=66.,curvature=.2)
        self.assertEqual(self.c.phase,"TURN")

    def start_timed_trial(self):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,camera_turn_row_px=65.,turn_drive_s=1.8).validate()
        self.arm()
        self.tick(d=1,row=65.)
        self.tick(d=1,row=65.)
        self.assertEqual(self.c.phase,"TURN")

    def test_timed_exit_without_camera_or_opening(self):
        self.start_timed_trial()
        self.c.turn_at=self.now-1.79
        self.c.turn_drive_s=1.79
        self.tick(row=0.)
        self.assertEqual(self.c.phase,"TURN")
        self.c.turn_drive_s=1.8
        self.tick(row=0.)
        self.assertEqual(self.c.phase,"RECOVER")
        self.assertEqual(self.c.exit_evidence,"timed")
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.turn_feedforward,0.)
        for _ in range(3):
            self.tick(row=0.)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertAlmostEqual(self.c.debug.target_pwm,.8)

    def test_timed_exit_does_not_drive_into_unknown_corridor(self):
        self.start_timed_trial()
        self.c.turn_drive_s=1.8
        out=self.tick(l=None)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)
        out=self.tick(l=.15,r=.15,f=.25)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_timed_accumulator_excludes_stop_and_wall_recovery(self):
        self.start_timed_trial()
        self.c.mapped(self.now,35,.15)
        self.c.mapped(self.now+.1,0,.15)
        self.assertAlmostEqual(self.c.turn_drive_s,.1)
        self.c.mapped(self.now+.2,30,.15)
        self.assertAlmostEqual(self.c.turn_drive_s,.1)
        self.c.debug.mode="PRIORITY_NEAR_RIGHT"
        self.c.mapped(self.now+.3,30,.15)
        self.assertAlmostEqual(self.c.turn_drive_s,.2)
        self.c.mapped(self.now+.4,30,.15)
        self.assertAlmostEqual(self.c.turn_drive_s,.2)

    def test_timed_exit_requires_timeout_reserve(self):
        with self.assertRaises(ValueError):
            replace(self.t,progressive_turn=True,camera_immediate_turn=True,
                    camera_turn_row_px=65.,turn_drive_s=2.9).validate()

    def enable_stable_straight(self):
        self.c=PriorityRace(FusionParams(),100,
                            replace(self.t,stable_straight=True,race_line_offset_m=.06))
        self.arm()

    def test_stable_straight_advisory_offset_and_pace(self):
        self.enable_stable_straight()
        self.assertAlmostEqual(self.c.target_offset,.04)
        for l,r in ((.19,.11),(.21,.09),(.19,.11),(.11,.21),(.15,.15)):
            out=self.tick(l=l,r=r)
            self.assertIn(self.c.debug.mode,("PRIORITY_STRAIGHT","PRIORITY_PREPARE"))
            self.assertAlmostEqual(self.c.debug.target_pwm,.8)
            self.assertLessEqual(abs(out.steering_rad),self.c.p.vehicle.max_steering_rad*.20+1e-9)

    def test_stable_straight_soft_wall_steering(self):
        self.enable_stable_straight()
        self.tick(l=.19,r=.11)
        out=self.tick(l=.21,r=.09)
        self.assertGreater(out.steering_rad,0.)
        self.assertAlmostEqual(self.c.debug.target_pwm,.8)

    def test_stable_straight_guard_tapers_only_after_clearance(self):
        self.enable_stable_straight()
        self.tick(l=.225,r=.075)
        out=self.tick(l=.225,r=.075)
        self.assertAlmostEqual(out.steering_rad,
                               self.c.p.vehicle.max_steering_rad*self.c.p.corner.side_near_steer_frac)
        out=self.tick(l=.19,r=.11)
        self.assertTrue(self.c.guard_right.active)
        self.assertAlmostEqual(out.steering_rad,self.c.p.vehicle.max_steering_rad*.15)
        self.assertLessEqual(out.motor_pwm,.30)
        self.tick(l=.19,r=.11)
        self.assertFalse(self.c.guard_right.active)

    def test_stable_straight_contact_still_stops(self):
        self.enable_stable_straight()
        out=self.tick(l=.28,r=.02)
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.contact)

    def start_path_trial(self):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,stable_straight=True,path_turn=True,
                            camera_turn_row_px=65.,turn_drive_s=1.8).validate()
        self.arm()
        self.bend=((.20,.04),(.30,.10),(.40,.18))
        for _ in range(2):
            self.tick(path=self.bend,kind="BEND",curvature=2.,row=30.)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera_path")

    def test_path_turn_no_row_or_timer_dependence(self):
        self.start_path_trial()
        self.c.turn_drive_s=2.
        self.c.turn_yaw=math.pi/2
        out=self.tick(path=self.bend,kind="BEND",curvature=2.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_TURN")
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreater(out.steering_rad,0.)
        self.assertEqual(self.c.corner,2)

    def test_path_exit_observed_straight_distinct_pairs(self):
        self.start_path_trial()
        self.c.path_strong_bend=True
        for _ in range(7):
            self.tick(path=((.2,0.),(.35,0.),(.5,0.)),kind="STRAIGHT",curvature=0.,heading=0.)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")

    def test_path_unknown_synthetic_arc_stops(self):
        self.start_path_trial()
        out=self.tick(path=self.bend,kind="OPENING",curvature=2.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_UNKNOWN")
        self.assertEqual(self.c.corner,2)

    def test_path_hard_front_stop_unchanged(self):
        self.start_path_trial()
        out=self.tick(path=self.bend,kind="BEND",curvature=2.,f=.10)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"FRONT_STOP")

    def exam_timeout_setup(self, overdue=True):
        self.start_path_trial()
        self.c.cap_pct=30
        self.c.tune=replace(self.c.tune,turn_max_s=4.).validate()
        self.c.path_strong_bend=True
        self.c.opening_seen=True
        self.c.turn_yaw=0.
        self.c.turn_at=self.now-(4. if overdue else .3)

    def test_exam_before_timeout_path_loss_without_exit_history_stops(self):
        self.exam_timeout_setup(False)
        self.c.opening_seen=False
        self.c._steer=.2
        out=self.tick(kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(out.steering_rad,0.)
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_UNKNOWN")

    def test_exam_before_timeout_bend_tracking_matches_baseline(self):
        self.exam_timeout_setup(False)
        out=self.tick(path=self.bend,kind="BEND",curvature=2.)
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreater(out.steering_rad,0.)
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_TURN")

    def test_exam_timeout_recorded_corridor_snapshot(self):
        # Sensor snapshot from the C2 exit log at 10.708 s.
        # This is a snapshot-based regression, not full dynamic replay.
        self.exam_timeout_setup()
        out=self.tick(l=.1822528786,r=.1178625174,
                      f=.8606991612,kind="OPENING")
        self.assertGreater(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT")
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_timeout")

    def test_exam_timeout_near_wall_stays_stopped(self):
        self.exam_timeout_setup()
        self.c.guard_right.active=True
        out=self.tick(l=.24,r=.07,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_timeout_front_stop_unchanged(self):
        self.exam_timeout_setup()
        out=self.tick(f=.10,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"FRONT_STOP")
        self.assertEqual(self.c.corner,2)

    def test_exam_timeout_missing_echo_then_safe_recovery(self):
        self.exam_timeout_setup()
        self.assertEqual(self.tick(l=None,kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.c.corner,2)
        self.assertGreater(self.tick(kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.c.corner,3)

    def test_exam_timeout_strong_bend_never_advances(self):
        self.exam_timeout_setup()
        out=self.tick(path=self.bend,kind="BEND",curvature=2.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_timeout_no_history_never_advances(self):
        self.exam_timeout_setup()
        self.c.path_strong_bend=False
        self.c.opening_seen=False
        self.assertEqual(self.tick(kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.c.corner,2)
        self.assertTrue(self.c.failed)

    def test_exam_timeout_higher_cap_retains_original_stop(self):
        self.exam_timeout_setup()
        self.c.cap_pct=100
        self.assertEqual(self.tick(kind="OPENING").motor_pwm,0.)
        self.assertTrue(self.c.failed)
        self.assertEqual(self.c.corner,2)

    def test_exam_timeout_near_recovery_then_corridor_handover(self):
        # The field failure was a near-right latch at the watchdog.
        # Synthetic sequence uses similar distances, not a full replay.
        self.exam_timeout_setup()
        self.tick(l=.243,r=.068,f=.893,kind="OPENING")
        out=self.tick(l=.227,r=.078,f=.963,kind="OPENING")
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreater(out.steering_rad,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_NEAR_RIGHT")
        self.assertEqual(self.c.corner,2)
        self.tick(l=.19,r=.112,f=.90,kind="OPENING")
        out=self.tick(l=.19,r=.112,f=.90,kind="OPENING")
        self.assertGreater(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_timeout")

    def test_exam_timeout_recovery_is_bounded(self):
        self.exam_timeout_setup()
        self.c.turn_at=self.now-5.1
        self.c.guard_right.active=True
        self.c._steer=.2
        for _ in range(3):
            self.assertEqual(self.tick(l=.23,r=.075,kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_timeout_recovery_rejects_contact_and_unknown_front(self):
        self.exam_timeout_setup()
        self.c.guard_right.active=True
        self.c._steer=.2
        self.assertEqual(self.tick(l=.23,r=.075,f=None,kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.tick(l=.26,r=.04,f=.90,kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_timeout_latest_logged_deadband_snapshot(self):
        # priority_latest_failure: step 344, exact raw ranges.
        # Recorded history: both bend/opening seen; guards inactive;
        # camera mode OPENING, no valid observed path steering.
        self.exam_timeout_setup()
        self.c._steer=0.
        self.c._pwm=0.
        out=self.tick(l=.2364113781877677,r=.08080977100962627,
                      f=.8743183189735646,kind="OPENING")
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT")
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreaterEqual(out.steering_rad,0.)
        self.assertFalse(self.c.guard_right.active)

    def test_exam_timeout_at_near_boundary_does_not_handover(self):
        self.exam_timeout_setup()
        self.c._steer=0.
        out=self.tick(l=.237,r=.08,kind="OPENING")
        self.assertEqual(self.c.corner,2)
        self.assertTrue(self.c.guard_right.active)
        self.assertEqual(out.motor_pwm,0.)

    def test_exam_timeout_latched_guard_keeps_release_band(self):
        self.exam_timeout_setup()
        self.c.guard_right.active=True
        self.c._steer=0.
        for _ in range(3):
            self.tick(l=.22,r=.09,kind="OPENING")
            self.assertEqual(self.c.corner,2)
            self.assertTrue(self.c.guard_right.active)
        for _ in range(2):
            self.tick(l=.19,r=.112,kind="OPENING")
        self.assertFalse(self.c.guard_right.active)
        self.assertEqual(self.c.corner,3)

    def test_exam_active_bend_allows_six_cm_without_near_override(self):
        self.exam_timeout_setup(False)
        for _ in range(3):
            out=self.tick(l=.24,r=.065,path=self.bend,kind="BEND",curvature=2.)
        self.assertFalse(self.c.guard_right.active)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_TURN")
        self.assertGreater(out.motor_pwm,0.)

    def test_exam_active_bend_four_cm_still_stops(self):
        self.exam_timeout_setup(False)
        for _ in range(2):
            out=self.tick(l=.26,r=.04,path=self.bend,kind="BEND",curvature=2.)
        self.assertTrue(self.c.guard_right.active)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_straight_keeps_eight_cm_guard(self):
        self.c.cap_pct=30
        self.arm()
        self.tick(l=.24,r=.065)
        self.assertTrue(self.c.guard_right.active)

    def test_exam_high_cap_bend_keeps_eight_cm_guard(self):
        self.start_path_trial()
        self.tick(l=.24,r=.065,path=self.bend,kind="BEND",curvature=2.)
        self.assertTrue(self.c.guard_right.active)

    def test_exam_bend_exit_requires_original_straight_clearance(self):
        self.exam_timeout_setup(False)
        for _ in range(7):
            self.tick(l=.24,r=.065,path=((.2,0.),(.35,0.),(.5,0.)),
                      kind="STRAIGHT",curvature=0.,heading=0.)
        self.assertEqual(self.c.corner,2)
        self.assertFalse(self.c.guard_right.active)

    def test_exam_c3_recorded_opposed_path_reselects_left_points(self):
        self.exam_timeout_setup(False)
        self.c.corner=3
        # Real centerline/range snapshot: priority_c2_pass_c3_fail,
        # 18.084 s relative to first control tick.
        path=((.27582828628682443,-.17867887156614431),
              (.372355294696901,.24869279372210598),
              (.40781862335016156,.24202251877727718),
              (.44266074651629816,.29197993803413586),
              (.4590393291408943,.3314274706109255))
        out=self.tick(l=.23142861700580397,r=.087987388908914,
                      f=.24478315035867126,path=path,kind="BEND",
                      curvature=2.4807685469172607)
        self.assertAlmostEqual(self.c.path_steer_rad,.419971479486412)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_TURN")
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreater(out.steering_rad,0.)
        self.assertEqual(self.c.corner,3)

    def test_exam_opposed_path_without_enough_left_points_stops(self):
        self.exam_timeout_setup(False)
        path=((.28,-.17),(.32,-.21),(.5,.20))
        out=self.tick(path=path,kind="BEND",curvature=2.)
        self.assertIsNone(self.c.path_steer_rad)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_UNKNOWN")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_rejected_bend_is_not_timeout_exit_evidence(self):
        self.exam_timeout_setup()
        path=((.28,-.17),(.32,-.21),(.5,.20))
        out=self.tick(path=path,kind="BEND",curvature=2.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_TURN_TIMEOUT")
        self.assertEqual(self.c.corner,2)

    def test_exam_direction_retry_does_not_change_valid_path(self):
        self.exam_timeout_setup(False)
        path=((.2,.04),(.3,.10),(.4,.18),(.65,-.05))
        self.tick(path=path,kind="BEND",curvature=2.)
        self.assertGreater(self.c.path_steer_rad,0.)
        # Valid near lookahead stays identical with and without the
        # distant opposite-side point.
        prior=self.c.path_steer_rad
        self.tick(path=path[:3],kind="BEND",curvature=2.)
        self.assertAlmostEqual(self.c.path_steer_rad,prior)

    def test_exam_direction_retry_retains_front_stop(self):
        self.exam_timeout_setup(False)
        path=((.28,-.17),(.4,.20),(.45,.25),(.5,.3))
        out=self.tick(path=path,kind="BEND",curvature=2.,f=.10)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"FRONT_STOP")

    def test_high_cap_opposed_path_retains_original_stop(self):
        self.start_path_trial()
        path=((.2,-.1),(.3,-.15),(.4,-.2))
        out=self.tick(path=path,kind="BEND",curvature=2.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_OPPOSED")

    def test_exam_early_corridor_handover_after_path_loss(self):
        self.exam_timeout_setup(False)
        # Recorded C2 loss snapshot, with fresh independently renewed pairs.
        # This exercises controller handover, not a closed-loop replay.
        for _ in range(5):
            out=self.tick(l=.2341,r=.0954,f=.7279,
                          path=((.2,.05),(.3,.10)),kind="BEND")
            if self.c.corner==3:
                break
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT")
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreaterEqual(out.steering_rad,0.)
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_path_loss")

    def test_exam_early_handover_needs_both_histories(self):
        self.exam_timeout_setup(False)
        self.c.opening_seen=False
        for _ in range(3):
            self.assertEqual(self.tick(kind="OPENING").motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_early_handover_front_stop_clears_confirmation(self):
        self.exam_timeout_setup(False)
        self.tick(kind="OPENING")
        self.assertIsNotNone(self.c.handover_pair)
        out=self.tick(kind="OPENING",f=.10)
        self.assertEqual(out.motor_pwm,0.)
        self.assertIsNone(self.c.handover_pair)
        self.tick(kind="OPENING")
        self.assertEqual(self.c.corner,2)

    def test_exam_early_handover_rejects_opposite_bend(self):
        self.exam_timeout_setup(False)
        for _ in range(3):
            out=self.tick(path=((.28,-.17),(.32,-.21),(.5,.20)),
                          kind="BEND",curvature=2.)
            self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def test_exam_early_handover_keeps_straight_clearance(self):
        self.exam_timeout_setup(False)
        for _ in range(3):
            self.tick(l=.24,r=.065,kind="OPENING")
        self.assertEqual(self.c.corner,2)
        self.assertIsNone(self.c.handover_pair)

    def test_exam_early_handover_does_not_interrupt_valid_bend(self):
        self.exam_timeout_setup(False)
        for _ in range(3):
            out=self.tick(path=self.bend,kind="BEND",curvature=2.)
            self.assertGreater(out.motor_pwm,0.)
            self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_TURN")
        self.assertEqual(self.c.corner,2)

    def scene_turn_setup(self,l=.2341,r=.0954):
        self.exam_timeout_setup(False)
        for _ in range(4):
            self.tick(l=l,r=r,path=self.bend,kind="BEND",
                      curvature=2.,ls=0,rs=20,row=81.)
        self.assertTrue(self.c.scene_wall_seen)
        self.assertEqual(self.c.corner,2)

    def test_exam_scene_change_handover_without_straight_path(self):
        self.scene_turn_setup()
        for _ in range(4):
            # Still classified BEND; no straight centerline required.
            out=self.tick(l=.2341,r=.0954,f=.7279,path=self.bend,
                          kind="BEND",curvature=2.,ls=13,rs=8,row=73.)
            if self.c.corner==3:
                break
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_scene_change")
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT")
        self.assertGreater(out.motor_pwm,0.)

    def test_exam_scene_handover_restores_straight_wall_guard_same_tick(self):
        self.scene_turn_setup(l=.24,r=.065)
        for _ in range(4):
            out=self.tick(l=.24,r=.065,path=self.bend,kind="BEND",
                          curvature=2.,ls=13,rs=8,row=73.)
            if self.c.corner==3:
                break
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_scene_change")
        self.assertTrue(self.c.guard_right.active)
        self.assertEqual(self.c.debug.mode,"PRIORITY_NEAR_RIGHT")
        self.assertGreaterEqual(out.steering_rad,0.)

    def test_exam_scene_change_without_one_sided_history_does_not_advance(self):
        self.exam_timeout_setup(False)
        for _ in range(4):
            self.tick(path=self.bend,kind="BEND",curvature=2.,
                      bilateral=True,ls=13,rs=8,row=73.)
        self.assertEqual(self.c.corner,2)
        self.assertFalse(self.c.scene_wall_seen)

    def test_exam_scene_change_without_opening_does_not_advance(self):
        self.scene_turn_setup()
        self.c.opening_seen=False
        for _ in range(4):
            self.tick(path=self.bend,kind="BEND",curvature=2.,
                      bilateral=True,ls=13,rs=8,row=73.)
        self.assertEqual(self.c.corner,2)

    def test_exam_scene_change_front_stop_has_priority(self):
        self.scene_turn_setup()
        for _ in range(4):
            out=self.tick(f=.10,path=self.bend,kind="BEND",curvature=2.,
                          bilateral=True,ls=13,rs=8,row=73.)
            self.assertEqual(out.motor_pwm,0.)
            self.assertEqual(self.c.debug.mode,"FRONT_STOP")
        self.assertEqual(self.c.corner,2)

    def test_exam_scene_change_does_not_enable_s_connector(self):
        self.exam_timeout_setup(False)
        self.c.corner=4
        self.tick(path=self.bend,kind="BEND",curvature=2.,
                  ls=0,rs=20,row=81.)
        self.assertFalse(self.c.scene_wall_seen)
        self.assertNotEqual(self.c.exit_evidence,"assumed_corridor_scene_change")

    def test_exam_exit_flow_moves_without_advancing_on_first_pair(self):
        self.exam_timeout_setup(False)
        self.c._steer=0.
        out=self.tick(kind="OPENING")
        self.assertEqual(self.c.debug.mode,"PRIORITY_EXIT_FLOW")
        self.assertGreater(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)
        self.tick(kind="OPENING")
        self.assertEqual(self.c.corner,3)

    def test_exam_exit_flow_budget_exhausted_stops_until_confirmation(self):
        self.exam_timeout_setup(False)
        self.c.exit_flow_at=self.now-.31
        out=self.tick(kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_UNKNOWN")

    def test_exam_exit_flow_scene_candidate_steers_away(self):
        self.scene_turn_setup(l=.24,r=.065)
        self.c._steer=.1
        out=self.tick(l=.24,r=.065,kind="BEND",path=((.2,.05),(.3,.10)),
                      ls=13,rs=8,row=73.)
        self.assertEqual(self.c.corner,2)
        self.assertEqual(self.c.debug.mode,"PRIORITY_EXIT_FLOW")
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreaterEqual(out.steering_rad,0.)

    def test_exam_exit_flow_below_five_cm_never_powers(self):
        self.scene_turn_setup(l=.24,r=.065)
        for _ in range(3):
            out=self.tick(l=.26,r=.048,kind="BEND",
                          path=((.2,.05),(.3,.10)),ls=13,rs=8,row=73.)
            self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,2)

    def exam_s_entry_setup(self,corner=4,cap=30):
        self.enable_progressive(immediate=True)
        self.c.tune=replace(self.c.tune,stable_straight=True,path_turn=True,
                            camera_turn_row_px=65.,turn_drive_s=1.8).validate()
        self.c.cap_pct=cap
        self.c.corner=corner
        self.arm()

    def test_exam_c4_sonar_entry_without_camera_gate(self):
        self.exam_s_entry_setup()
        # Similar to the observed C4 opening in the field console.
        self.tick(l=.735,r=.095,f=.902)
        self.assertIsNone(self.c.turn_at)
        for _ in range(3):
            out=self.tick(l=.735,r=.095,f=.902)
            if self.c.turn_at is not None:
                break
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"ultrasonic")
        self.assertTrue(self.c.opening_seen)
        self.assertFalse(self.c.gate_failure)
        self.assertGreater(out.motor_pwm,0.)
        self.assertGreater(out.steering_rad,0.)

    def test_exam_c4_wrong_opening_still_latches_stop(self):
        self.exam_s_entry_setup()
        for _ in range(3):
            out=self.tick(l=.12,r=.735,f=.902)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.gate_failure,"PRIORITY_CAMERA_GATE_MISSED")
        self.assertIsNone(self.c.turn_at)

    def test_exam_c4_missing_front_does_not_enter(self):
        self.exam_s_entry_setup()
        for _ in range(3):
            out=self.tick(l=.735,r=.12,f=None)
        self.assertEqual(out.motor_pwm,0.)
        self.assertIsNone(self.c.turn_at)

    def test_exam_c5_keeps_existing_entry_gate(self):
        self.exam_s_entry_setup(corner=5)
        for _ in range(3):
            out=self.tick(l=.12,r=.735,f=.902)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.gate_failure,"PRIORITY_CAMERA_GATE_MISSED")

    def test_high_cap_c4_keeps_existing_entry_gate(self):
        self.exam_s_entry_setup(cap=100)
        for _ in range(3):
            out=self.tick(l=.735,r=.12,f=.902)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.gate_failure,"PRIORITY_CAMERA_GATE_MISSED")

    def far_entry_tick(self,**kwargs):
        # Actual control loops are approximately 33 ms, not the default
        # 100 ms fixture cadence.
        self.now-=.066
        return self.tick(**kwargs)

    def far_entry_setup(self,cap=30):
        self.exam_s_entry_setup(corner=3,cap=cap)
        # Recorded C3 centerlines, 15.881 / 15.915 / 15.944 s.
        self.far_paths=(
            ((.348187,-.083280),(.414188,.032369),(.461273,.042198),
             (.556971,.107813),(.616182,.151482),(.623676,.215175)),
            ((.304617,-.161559),(.374716,.018795),(.437051,.042571),
             (.457237,.045795),(.512775,.121582),(.548358,.128208),
             (.607036,.157206),(.635666,.221568)),
            ((.304617,-.161559),(.392582,.034165),(.413781,.033904),
             (.475432,.071740),(.515766,.109220),(.501404,-.112079),
             (.614588,.187420),(.634210,.226118)))

    def test_exam_far_bend_enters_despite_weak_near_steering(self):
        self.far_entry_setup()
        for i,path in enumerate(self.far_paths):
            out=self.far_entry_tick(l=.20,r=.11,path=path,kind="BEND",curvature=.4)
            if i<2:
                self.assertIsNone(self.c.turn_at)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera_path")
        self.assertEqual(self.c.corner,3)
        self.assertGreater(out.motor_pwm,0.)
        self.assertLess(self.c.path_steer_rad,self.c.tune.path_entry_rad)

    def test_exam_far_bend_survives_one_intervening_weak_frame(self):
        self.far_entry_setup()
        self.far_entry_tick(path=self.far_paths[0],kind="BEND",curvature=.4)
        self.far_entry_tick(path=((.2,0.),(.35,0.),(.5,0.)),kind="STRAIGHT",curvature=0.)
        self.far_entry_tick(path=self.far_paths[1],kind="BEND",curvature=.4)
        self.far_entry_tick(path=self.far_paths[2],kind="BEND",curvature=.4)
        self.assertEqual(self.c.phase,"TURN")

    def test_exam_confirmed_opening_does_not_veto_far_visual_entry(self):
        self.far_entry_setup()
        self.far_entry_tick(path=self.far_paths[0],kind="BEND",curvature=.4)
        self.far_entry_tick(l=.735,r=.11,path=self.far_paths[1],kind="BEND",curvature=.4)
        out=self.far_entry_tick(l=.735,r=.11,path=self.far_paths[2],kind="BEND",curvature=.4)
        self.assertFalse(self.c.gate_failure)
        self.assertEqual(self.c.source,"camera_path")
        self.assertTrue(self.c.opening_seen)
        self.assertGreater(out.motor_pwm,0.)

    def test_exam_far_bend_rejects_constant_offset_and_opposite_direction(self):
        self.far_entry_setup()
        for path in (((.25,.03),(.42,.15),(.53,.15),(.65,.15)),
                     tuple((x,-y) for x,y in self.far_paths[0])):
            self.assertFalse(self.c._far_bend(
                with_image_cue(TrackState(self.now,True,centerline=path,confidence=.8),
                               ImageCue(),"BEND"),1))

    def test_exam_far_bend_never_overrides_front_stop(self):
        self.far_entry_setup()
        for path in self.far_paths:
            out=self.far_entry_tick(f=.10,path=path,kind="BEND",curvature=.4)
            self.assertEqual(out.motor_pwm,0.)
        self.assertIsNone(self.c.turn_at)

    def test_exam_far_bend_old_frames_expire(self):
        self.far_entry_setup()
        for path in self.far_paths:
            self.now+=.2
            self.tick(path=path,kind="BEND",curvature=.4)
        self.assertIsNone(self.c.turn_at)

    def test_high_cap_far_bend_keeps_original_entry(self):
        self.far_entry_setup(cap=100)
        for path in self.far_paths:
            self.far_entry_tick(path=path,kind="BEND",curvature=.4)
        self.assertIsNone(self.c.turn_at)

    def uniform_exam_setup(self):
        self.exam_timeout_setup(False)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
        for _ in range(4):
            self.tick(l=.23965,r=.09506,path=self.bend,kind="BEND",curvature=2.)
        self.c._steer=.20

    def test_uniform_exit_recorded_c2_camera_flicker(self):
        self.uniform_exam_setup()
        # Raw sample times and paths from 040254_race1, 9.386..9.482 s.
        # Initialize with the witnessed bend and opening (fixture above).
        # This is a controller trace regression, not closed-loop replay.
        origin=self.now+.10
        trace=(
            (9.3855,.24190,.69673,.09506,9.3815,9.3173,9.3494,9.3564,
             ((.33728,.07083),(.37063,.09573)),4,17,71.,False),
            (9.4193,.24190,.84566,.09506,9.3815,9.4136,9.3494,9.3886,
             ((.29067,.04239),(.34108,.09478),(.64590,.24321)),3,20,69.,False),
            (9.4487,.24190,.84566,.08163,9.3815,9.4136,9.4456,9.4231,
             ((.24726,.00467),(.26033,.02349)),13,9,76.5,False),
            (9.4817,.23928,.84566,.08163,9.4777,9.4136,9.4456,9.4517,
             ((.24726,.00467),(.26358,.01346)),13,8,77.,True))
        def ts(x): return origin+x-9.3855
        for i,(at,l,f,r,lt,ft,rt,ct,path,ls,rs,row,bi) in enumerate(trace):
            self.now=ts(at)
            samples=SensorData(RangeSample(ts(lt),RangeStatus.OK,l),
                               RangeSample(ts(ft),RangeStatus.OK,f),
                               RangeSample(ts(rt),RangeStatus.OK,r))
            track=with_image_cue(TrackState(ts(ct),True,centerline=path,confidence=.6,
                                           curvature_inv_m=1.3),
                                 ImageCue(0,bi,left_span=ls,right_span=rs,center_row=row),"BEND")
            out=self.c.step(samples,track,self.now)
            self.c.last_moving=out.motor_pwm>0
            self.assertGreater(out.motor_pwm,0.,msg=str(i))
            self.assertGreaterEqual(out.steering_rad,0.,msg=str(i))
            self.assertIn(self.c.phase,("STRAIGHT","PREPARE"))
            self.assertEqual(self.c.corner,3)
            self.assertEqual(self.c.post_turn_dir,1)
        # Once handover is qualified, the new corner is counted exactly
        # once. Centering can continue through residual camera flicker.
        for _ in range(8):
            out=self.tick(l=.15,r=.15,kind="OPENING")
            if not self.c.post_turn_dir:
                break
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.post_turn_dir,0)
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_path_loss")

    def test_uniform_straight_alignment_front_stop_does_not_reenter_turn(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertEqual(self.c.corner,3)
        out=self.tick(l=.24,r=.09,f=.10,path=self.bend,kind="BEND")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertIsNone(self.c.turn_at)
        self.assertEqual(self.c.corner,3)

    def test_uniform_straight_alignment_has_no_exit_timeout(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        self.assertEqual(self.c.phase,"STRAIGHT")
        start=self.now
        for _ in range(35):
            out=self.tick(l=.21,r=.09,kind="OPENING")
            self.assertGreater(out.motor_pwm,0.)
            self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT_ALIGN")
            self.assertEqual(self.c.corner,3)
            self.assertIsNone(self.c.turn_at)
        self.assertGreater(self.now-start,self.c.tune.exit_window_s)
        self.assertEqual(self.c.post_turn_dir,1)

    def test_uniform_side_clearance_straight_and_s_connector(self):
        for corner in (1,2,3,4,5,6):
            self.exam_s_entry_setup(corner=corner)
            self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
            for _ in range(4):
                self.tick(l=.23,r=.07)
            self.assertFalse(self.c.guard_right.active,msg=str(corner))
            self.assertEqual(self.c.phase,"STRAIGHT")
            self.tick(l=.26,r=.035)
            self.assertTrue(self.c.guard_right.active,msg=str(corner))
            for _ in range(3):
                self.tick(l=.24,r=.065)
            self.assertFalse(self.c.guard_right.active,msg=str(corner))

    def test_uniform_timeout_does_not_raise_side_guard_to_eight_cm(self):
        self.uniform_exam_setup()
        self.c.turn_at=self.now-4.
        for _ in range(3):
            self.tick(l=.24,r=.065,kind="OPENING")
        self.assertFalse(self.c.guard_right.active)

    def test_uniform_side_clearance_preserves_contact_and_front_stop(self):
        self.uniform_exam_setup()
        out=self.tick(l=.26,r=.025,f=.10,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.contact)

    def test_uniform_side_clearance_rejects_high_cap(self):
        self.exam_s_entry_setup()
        with self.assertRaises(ValueError):
            PriorityRace(FusionParams(),100,replace(self.c.tune,priority_side_near_m=.04),
                         [dict(duty_pct=80,speed_mps=1.1,coast_stop_m=.02),
                          dict(duty_pct=100,speed_mps=1.45,coast_stop_m=.025)])

    def test_uniform_straight_restores_old_reference_not_hard_guard(self):
        # Compare the same straight sensor sequence with/without uniform
        # clearance. Only the hard guard should differ below 8 cm.
        def run(uniform):
            self.exam_s_entry_setup(corner=2)
            self.c.tune=replace(self.c.tune,priority_side_near_m=uniform,
                                race_line_offset_m=.06).validate()
            result=[]
            for l,r in ((.15,.15),(.15,.15),(.18,.12),(.20,.10),
                        (.205,.095),(.21,.09)):
                out=self.tick(l=l,r=r)
                result.append((self.c.target_offset,out.steering_rad,out.motor_pwm))
            return result
        baseline=run(0.)
        updated=run(.04)
        self.assertEqual(len(baseline),len(updated))
        for old,new in zip(baseline,updated):
            for x,y in zip(old,new):
                self.assertAlmostEqual(x,y)
        self.assertAlmostEqual(updated[0][0],.04)
        for _ in range(4):
            out=self.tick(l=.23,r=.07)
        self.assertFalse(self.c.guard_right.active)
        self.assertGreaterEqual(out.steering_rad,0.)
        self.assertGreater(out.motor_pwm,0.)

    def test_uniform_rejects_recorded_offset_straight_false_entry(self):
        self.exam_s_entry_setup(corner=2)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,
                            race_line_offset_m=.06).validate()
        # Actual 3.741 and 3.774 s frames were geometrically identical.
        path=((.532170,.099530),(.572477,.098547),
              (.602841,.105431),(.664866,.107897))
        for r in (.11,.09,.075,.068,.0585,.0585,.0585):
            out=self.tick(l=.30-r,r=r,path=path,kind="BEND",curvature=.679128)
        self.assertGreater(self.c.path_steer_rad,self.c.tune.path_entry_rad)
        self.assertIsNone(self.c.turn_at)
        self.assertFalse(self.c.gate_failure)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertGreater(out.motor_pwm,0.)

    def test_uniform_accepts_recorded_c2_near_bend(self):
        self.exam_s_entry_setup(corner=2)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
        paths=(
            ((.313440,.032536),(.372269,.075144),(.409337,.104959),
             (.445111,.130811),(.541875,.190035),(.572370,.239911),(.606735,.311735)),
            ((.264997,-.045591),(.338534,.049036),(.371448,.095103),
             (.410106,.116067),(.447927,.169319),(.541772,.191784),
             (.569992,.251425),(.604452,.296934)))
        for path,curvature in zip(paths,(1.215519,1.277861)):
            out=self.tick(l=.20,r=.11,path=path,kind="BEND",curvature=curvature)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera_path")
        self.assertGreater(out.motor_pwm,0.)

    def test_uniform_preserves_recorded_c3_far_entry(self):
        self.far_entry_setup()
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
        for path in self.far_paths:
            out=self.far_entry_tick(l=.20,r=.11,path=path,kind="BEND",curvature=.4)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.corner,3)
        self.assertGreater(out.motor_pwm,0.)

    def test_uniform_exit_alignment_recorded_c2(self):
        self.uniform_exam_setup()
        self.c._steer=.372436
        origin=self.now+.10
        # 042949_race1: 9.15654..9.252699 s. Real asynchronous
        # measurements and camera paths; initialize witnessed TURN history.
        trace=(
            (9.156540,.253758,.849061,.078012,9.089414,9.121480,9.153545,9.135966,
             .4,.606224,"OPENING",((.1,.003),(.35,.037),(.68,.146))),
            (9.189692,.260418,.849061,.078012,9.185609,9.121480,9.153545,9.167345,
             .6,1.880952,"BEND",((.265318,.083230),(.318687,.094012),(.355965,.136758))),
            (9.223198,.260418,.824556,.078012,9.185609,9.217671,9.153545,9.198811,
             .6,1.579103,"BEND",((.257964,.036995),(.328079,.081599),(.346049,.088590),(.383168,.129074))),
            (9.252699,.260418,.824556,.075547,9.185609,9.217671,9.249736,9.230320,
             .6,1.326572,"BEND",((.314255,.053013),(.359972,.123788),(.395537,.131839),
                                (.451470,.150148),(.489194,.185295),(.542209,.202890),(.564473,.239307))))
        def ts(x): return origin+x-9.156540
        for at,l,f,r,lt,ft,rt,ct,conf,k,kind,path in trace:
            self.now=ts(at)
            samples=SensorData(RangeSample(ts(lt),RangeStatus.OK,l),
                               RangeSample(ts(ft),RangeStatus.OK,f),
                               RangeSample(ts(rt),RangeStatus.OK,r))
            track=with_image_cue(TrackState(ts(ct),True,centerline=path,confidence=conf,
                                           curvature_inv_m=k),ImageCue(),kind)
            out=self.c.step(samples,track,self.now)
            self.c.last_moving=out.motor_pwm>0
            self.assertIn(self.c.phase,("STRAIGHT","PREPARE"))
            self.assertEqual(self.c.corner,3)
            self.assertEqual(self.c.post_turn_dir,1)
            self.assertGreater(out.motor_pwm,0.)
            self.assertAlmostEqual(self.c.requested,self.c.p.vehicle.max_steering_rad*.65)
            self.assertGreater(out.steering_rad,self.c.p.vehicle.max_steering_rad*.20)
        self.assertEqual(self.c.post_turn_count,0)

    def test_uniform_straight_alignment_needs_stable_distinct_pairs(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        self.assertEqual(self.c.phase,"STRAIGHT")
        for _ in range(5):
            self.tick(l=.225,r=.075,kind="OPENING")
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.post_turn_count,0)
        for _ in range(9):
            out=self.tick(l=.15,r=.15,kind="OPENING")
            if not self.c.post_turn_dir:
                break
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertEqual(self.c.post_turn_dir,0)
        self.assertGreater(out.motor_pwm,0.)

    def test_uniform_alignment_residual_bend_cannot_double_count_corner(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        for _ in range(6):
            out=self.tick(l=.21,r=.09,path=self.bend,kind="BEND",curvature=2.)
        self.assertIn(self.c.phase,("STRAIGHT","PREPARE"))
        self.assertEqual(self.c.corner,3)
        self.assertIsNone(self.c.turn_at)
        self.assertEqual(self.c.post_turn_dir,1)
        self.assertGreaterEqual(self.c.path_entry_count,2)
        self.assertGreater(out.steering_rad,self.c.p.vehicle.max_steering_rad*.20)

    def test_uniform_straight_alignment_predictive_floor_and_hard_guard_preserved(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        self.assertEqual(self.c.phase,"STRAIGHT")
        out=self.tick(l=.24,r=.055,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,3)
        out=self.tick(l=.26,r=.035,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.active)
        out=self.tick(l=.27,r=.025,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.contact)

    def test_uniform_alignment_releases_on_sonar_despite_camera_flicker(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        # 043823_race1 had two successive stable sonar pairs near
        # L=.182/R=.112, followed by camera BEND/OPENING flicker.
        # Use recorded clearance and alternating camera labels; this is
        # a controller regression, not a closed-loop replay.
        for _ in range(5):
            out=self.tick(l=.182,r=.112,kind="OPENING")
            if not self.c.post_turn_dir:
                break
        self.assertEqual(self.c.post_turn_dir,0)
        self.assertEqual(self.c.corner,3)
        self.assertIsNone(self.c.turn_at)
        for i in range(6):
            out=self.tick(l=.165,r=.142,kind="BEND" if i%2 else "OPENING",
                          path=((.49,.04),(.62,.045)),curvature=1.7)
            self.assertGreater(out.motor_pwm,0.)
            self.assertEqual(self.c.corner,3)
            self.assertEqual(self.c.phase,"STRAIGHT")

    def test_uniform_alignment_next_corner_entry_after_release(self):
        self.uniform_exam_setup()
        self.tick(l=.24,r=.09,kind="OPENING")
        for _ in range(8):
            self.tick(l=.15,r=.15,kind="OPENING")
            if not self.c.post_turn_dir:
                break
        self.assertEqual(self.c.post_turn_dir,0)
        self.assertEqual(self.c.corner,3)
        for _ in range(2):
            out=self.tick(path=self.bend,kind="BEND",curvature=2.)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.source,"camera_path")
        self.assertGreater(out.motor_pwm,0.)

    def test_c4_far_entry_recorded_neutral_cue(self):
        self.exam_s_entry_setup(corner=4)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
        for _ in range(3):
            self.tick(l=.195,r=.105)
        # 0523 race, 19.030663..19.156906 s; real path points and
        # asynchronous measurements. No classified left-turn cue.
        # This is input regression, not closed-loop replay.
        origin=self.now+.10
        trace=(
            (0.,.194993,.789832,.104953,-.037469,-.005402,-.069539,-.029132,
             ((.456532,-.336491),(.613373,.101449),(.613180,.123617))),
            (.029952,.194993,.789832,.114846,-.037469,-.005402,.026667,.003299,
             ((.517978,-.126914),(.615858,.114263),(.638186,.086807))),
            (.062491,.202402,.789832,.114846,.058735,-.005402,.026667,.033901,
             ((.543375,.019345),(.572730,-.023414),(.637082,.248466))),
            (.096933,.202402,.914279,.114846,.058735,.090805,.026667,.065826,
             ((.489419,.083073),(.416181,-.340055),(.542698,.005804),
              (.600242,.133285),(.602446,.194502))),
            (.126242,.202402,.914279,.125054,.058735,.090805,.122878,.100181,
             ((.443323,.021537),(.584809,.056900),(.601619,.195142))))
        for i,(at,l,f,r,lt,ft,rt,ct,path) in enumerate(trace):
            self.now=origin+at
            samples=SensorData(RangeSample(origin+lt,RangeStatus.OK,l),
                               RangeSample(origin+ft,RangeStatus.OK,f),
                               RangeSample(origin+rt,RangeStatus.OK,r))
            track=with_image_cue(TrackState(origin+ct,True,centerline=path,
                                           confidence=.6),ImageCue(),"BEND")
            out=self.c.step(samples,track,self.now)
            self.c.last_moving=out.motor_pwm>0.
            if i<4:
                self.assertIsNone(self.c.turn_at)
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera")
        self.assertFalse(self.c.opening_seen)
        self.assertGreater(out.motor_pwm,0.)

    def test_c4_far_entry_rejects_offset_and_wrong_direction(self):
        for path in (((.25,.15),(.42,.15),(.53,.15),(.65,.15)),
                     ((.25,-.03),(.42,-.08),(.53,-.15),(.65,-.22))):
            self.exam_s_entry_setup(corner=4)
            self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
            for _ in range(5):
                self.far_entry_tick(path=path,kind="BEND")
            self.assertIsNone(self.c.turn_at)
            self.assertEqual(self.c.corner,4)

    def test_c4_far_entry_preserves_front_stop(self):
        self.far_entry_setup()
        self.c.corner=4
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04).validate()
        for path in self.far_paths:
            out=self.far_entry_tick(f=.10,path=path,kind="BEND")
            self.assertEqual(out.motor_pwm,0.)
            self.assertIsNone(self.c.turn_at)

    def test_c4_far_entry_does_not_replace_legacy_without_uniform(self):
        self.far_entry_setup()
        self.c.corner=4
        for path in self.far_paths:
            self.far_entry_tick(path=path,kind="BEND")
        self.assertIsNone(self.c.turn_at)

    def test_c3_timeout_close_exit_enables_alignment(self):
        self.uniform_exam_setup()
        self.c.corner=3
        # Seed the witnessed close but stable right-wall echoes before
        # timeout; a sudden synthetic jump would rightly trigger safety.
        for l,r in ((.239255,.074922),(.221118,.071534),(.233456,.074300)):
            self.tick(l=l,r=r,path=self.bend,kind="BEND",curvature=2.)
        self.c.turn_at=self.now-4.
        out=self.tick(l=.230864,r=.074300,f=.790398,kind="OPENING")
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.exit_evidence,"assumed_corridor_timeout")
        self.assertEqual(self.c.post_turn_dir,1)
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT_ALIGN")
        self.assertGreater(out.steering_rad,0.)
        self.assertGreater(out.motor_pwm,0.)
        for _ in range(10):
            self.tick(l=.15,r=.15,kind="OPENING")
            if not self.c.post_turn_dir:
                break
        self.assertEqual(self.c.post_turn_dir,0)
        self.assertEqual(self.c.corner,4)
        self.assertIsNone(self.c.turn_at)

    def test_c3_timeout_close_exit_keeps_front_stop(self):
        self.uniform_exam_setup()
        self.c.corner=3
        self.c.turn_at=self.now-4.
        out=self.tick(l=.230864,r=.074300,f=.10,kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,3)
        self.assertEqual(self.c.post_turn_dir,0)

    def s_camera_reverse_setup(self,cap=30,uniform=.04):
        self.exam_s_entry_setup(corner=4,cap=cap)
        self.c.tune=replace(self.c.tune,priority_side_near_m=uniform,
                            turn_max_s=4.).validate()
        self.c._begin(1,"camera",self.now-.5)
        self.c.turn_yaw=math.radians(60.)
        self.c._steer=.20

    def test_c4_camera_feedforward_recorded_understeer(self):
        self.s_camera_reverse_setup()
        # Recorded 19.133071 s in 0515 race: measured path, sonar,
        # sample timing and estimated rotation; not a closed-loop replay.
        self.c.turn_yaw=.038139224
        self.c.turn_progress_peak=0.
        now=self.now+.10
        path=((.284612827,.042484997),(.346482047,.121941132),
              (.396063973,.156118651),(.379993593,-.038033727),
              (.431007990,-.141239793))
        samples=SensorData(RangeSample(now-.038578946,RangeStatus.OK,.247121382),
                           RangeSample(now-.006509693,RangeStatus.OK,.967848073),
                           RangeSample(now-.070676921,RangeStatus.OK,.118822232))
        track=with_image_cue(TrackState(now-.044955957,True,centerline=path,
                                       confidence=.6),ImageCue(),"BEND")
        out=self.c.step(samples,track,now)
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.phase,"TURN")
        self.assertAlmostEqual(math.degrees(self.c.turn_feedforward),17.180219,places=4)
        self.assertGreater(self.c.requested,math.radians(15.))
        self.assertGreater(out.motor_pwm,0.)

    def test_c4_camera_feedforward_can_reduce_steer(self):
        self.s_camera_reverse_setup()
        self.c.turn_yaw=math.radians(40.)
        path=((.20,.012),(.35,.025),(.50,.04))
        self.tick(path=path,kind="BEND")
        self.assertGreater(self.c.turn_feedforward,0.)
        self.assertLess(self.c.turn_feedforward,.5*self.c.p.vehicle.max_steering_rad)
        self.assertEqual(self.c.corner,4)

    def test_c4_camera_feedforward_fallback_rejects_invalid_paths(self):
        for path,kind,d in (
                (((.20,.03),(.35,.12)), "BEND",0),
                (((.55,.01),(.58,.03),(.65,.12)), "BEND",0),
                (((.20,.03),(.35,.12),(.50,.20)), "OPENING",0),
                (((.20,-.03),(.35,-.12),(.50,-.20)), "BEND",0),
                (((.20,.03),(.35,.12),(.50,.20)), "BEND",-1)):
            self.s_camera_reverse_setup()
            self.c.turn_yaw=math.radians(10.)
            self.tick(path=path,kind=kind,d=d)
            t=self.c.tune
            expected=progressive_fraction(self.c.turn_yaw,t.turn_initial_frac,
                     t.turn_full_frac,t.turn_rise_deg,t.turn_release_deg,t.turn_target_deg)
            self.assertAlmostEqual(self.c.turn_feedforward,
                                   self.c.p.vehicle.max_steering_rad*expected)
            self.assertEqual(self.c.corner,4)

    def test_c4_camera_feedforward_respects_front_and_side_guard(self):
        self.s_camera_reverse_setup()
        path=((.20,.03),(.35,.12),(.50,.20))
        out=self.tick(path=path,kind="BEND",f=.10)
        self.assertEqual(out.motor_pwm,0.)
        out=self.tick(path=path,kind="BEND",l=.025)
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_left.contact)
        self.assertLessEqual(out.steering_rad,0.)

    def test_c4_camera_feedforward_high_cap_unchanged(self):
        self.s_camera_reverse_setup(cap=100,uniform=0.)
        self.c.turn_yaw=math.radians(40.)
        self.tick(path=((.20,.012),(.35,.025),(.50,.04)),kind="BEND")
        self.assertAlmostEqual(self.c.turn_feedforward,self.c.p.vehicle.max_steering_rad)

    def test_c5_camera_feedforward_unchanged(self):
        self.s_camera_reverse_setup()
        self.c.corner=5
        self.c._begin(-1,"camera",self.now-.5)
        self.c.turn_yaw=math.radians(40.)
        self.tick(path=((.20,-.012),(.35,-.025),(.50,-.04)),kind="BEND")
        self.assertAlmostEqual(self.c.turn_feedforward,-self.c.p.vehicle.max_steering_rad)

    def integrated_s_setup(self):
        from racing.field.s_curve import SPlanner
        self.s_camera_reverse_setup()
        self.c.tune=replace(self.c.tune,s_curve_path=True).validate()
        self.c._begin(1,"camera",self.now-.5)
        self.c._steer=0.
        self.c.turn_yaw=0.
        self.c.last_moving=True
        planner=SPlanner(self.c.p.vehicle.wheelbase_m,
                         self.c.p.vehicle.max_steering_rad,self.c.tune.lookahead_m)
        self.s_left=planner.candidates[7*9+1][2][3::2]
        self.s_right=planner.candidates[1*9+1][2][3::2]
        self.s_straight=planner.candidates[4*9+4][2][3::2]
        return planner

    def test_s_lattice_can_fit_opposite_curvatures_on_one_path(self):
        planner=self.integrated_s_setup()
        plan=planner.plan(self.s_left,0.,1)
        self.assertIsNotNone(plan)
        self.assertGreater(plan.near_curvature,0.)
        self.assertLess(plan.far_curvature,0.)
        self.assertLessEqual(abs(plan.steering),planner.maximum)
        self.assertLessEqual(max(abs(plan.near_curvature),abs(plan.far_curvature)),planner.limit)
        self.assertLess(plan.error_m,.01)
        self.assertIsNone(planner.plan(((.2,.05),(.4,.2))))
        self.assertIsNone(planner.plan(((.65,.05),(.7,.15),(.75,.25))))

    def test_s_integrated_reverses_without_yaw_gate_and_finishes_at_c6(self):
        self.integrated_s_setup()
        started=self.c.turn_at
        for _ in range(3):
            out=self.tick(path=self.s_left,kind="BEND",d=1)
            self.assertGreater(self.c.requested,.08)
            self.assertGreater(out.motor_pwm,0.)
        self.assertTrue(self.c.s_left_seen)
        for _ in range(3):
            out=self.tick(path=self.s_right,kind="BEND",d=-1)
            self.assertLess(self.c.requested,-.08)
            self.assertGreater(out.motor_pwm,0.)
            self.assertEqual(self.c.corner,4)
            self.assertEqual(self.c.turn_at,started)
        self.assertTrue(self.c.s_right_seen)
        self.assertEqual(self.c.turn_yaw,0.)
        # One fresh straight scene is enough; the straight controller
        # handles residual alignment without a completion phase.
        out=self.tick(path=self.s_straight,kind="STRAIGHT",curvature=0.,heading=0.,bilateral=True)
        self.assertEqual(self.c.corner,6)
        self.assertEqual(self.c.exit_evidence,"s_curve_observed_exit")
        self.assertIsNone(self.c.turn_at)
        self.assertGreater(out.motor_pwm,0.)

    def s_exit_setup(self):
        self.integrated_s_setup()
        for _ in range(3):
            self.tick(path=self.s_left,kind="BEND",d=1)
        for _ in range(3):
            self.tick(path=self.s_right,kind="BEND",d=-1)
        self.assertTrue(self.c.s_right_seen)
        self.assertEqual(self.c.corner,4)

    def test_s_exit_first_straight_scene_hands_off_without_metric_fit(self):
        self.s_exit_setup()
        self.c.last_moving=False
        # A valid straight scene but too few points for SPlanner.
        # Residual heading/curvature does not block centering.
        out=self.tick(path=((.2,0.),),kind="STRAIGHT",heading=.25,curvature=.3)
        self.assertEqual(self.c.corner,6)
        self.assertEqual(self.c.phase,"STRAIGHT")
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT_ALIGN")
        self.assertEqual(self.c.exit_evidence,"s_curve_observed_exit")
        self.assertGreater(out.motor_pwm,0.)
        self.assertIsNone(self.c.turn_at)
        # A following OPENING label cannot re-enter the finished S.
        out=self.tick(kind="OPENING")
        self.assertEqual(self.c.corner,6)
        self.assertIsNone(self.c.turn_at)
        self.assertGreater(out.motor_pwm,0.)

    def test_s_exit_scene_change_even_if_label_opening(self):
        self.s_exit_setup()
        self.tick(path=self.s_right,kind="BEND",d=-1,ls=10,rs=2,row=70.)
        self.assertTrue(self.c.scene_wall_seen)
        out=self.tick(kind="OPENING",ls=9,rs=9,row=61.,bilateral=True)
        self.assertEqual(self.c.corner,6)
        self.assertEqual(self.c.exit_evidence,"s_curve_scene_change")
        self.assertEqual(self.c.debug.mode,"PRIORITY_STRAIGHT_ALIGN")
        self.assertGreater(out.motor_pwm,0.)

    def test_s_exit_opening_without_scene_history_does_not_advance(self):
        self.s_exit_setup()
        self.tick(kind="OPENING",ls=9,rs=9,row=61.,bilateral=True)
        self.assertEqual(self.c.corner,4)
        self.assertIsNotNone(self.c.turn_at)

    def test_s_exit_scene_change_without_right_leg_does_not_advance(self):
        self.integrated_s_setup()
        self.tick(path=self.s_left,kind="BEND",d=1,ls=2,rs=10,row=70.)
        self.tick(kind="OPENING",ls=9,rs=9,row=61.,bilateral=True)
        self.assertEqual(self.c.corner,4)

    def test_s_exit_straight_scene_requires_safe_current_ranges(self):
        for l,r,f in ((.15,.15,.10),(.025,.15,.9),(.15,.15,None),
                      (.30,.15,.9),(.15,None,.9)):
            with self.subTest(l=l,r=r,f=f):
                self.s_exit_setup()
                out=self.tick(l=l,r=r,f=f,path=self.s_straight,kind="STRAIGHT")
                self.assertEqual(self.c.corner,4)
                self.assertIsNotNone(self.c.turn_at)
                if f is None or (f is not None and f<=.10) or l==.025 or r is None:
                    self.assertEqual(out.motor_pwm,0.)

    def test_s_exit_straight_scene_with_active_turn_cue_stays_in_s(self):
        self.s_exit_setup()
        self.tick(path=self.s_straight,kind="STRAIGHT",d=-1)
        self.assertEqual(self.c.corner,4)
        self.assertIsNotNone(self.c.turn_at)

    def test_s_integrated_never_finishes_on_straight_before_right_leg(self):
        self.integrated_s_setup()
        for _ in range(3):
            self.tick(path=self.s_left,kind="BEND",d=1)
        for _ in range(7):
            self.tick(path=self.s_straight,kind="STRAIGHT",curvature=0.,heading=0.)
        self.assertTrue(self.c.s_left_seen)
        self.assertFalse(self.c.s_right_seen)
        self.assertEqual(self.c.corner,4)

    def test_s_integrated_recorded_right_path_overrides_old_left_command(self):
        self.integrated_s_setup()
        self.c.s_left_seen=True
        # 050015_race1, 22.215218932 s: the original requested
        # steering was +21.25 degrees despite the observed right path.
        path=((.426842,-.065123),(.467766,-.082181),(.511037,-.094701),
              (.559710,-.120969),(.605358,-.153013),(.654659,-.183295))
        self.c._steer=.30
        out=self.tick(l=.117595,r=.189214,f=.762354,path=path,kind="BEND",d=-1)
        self.assertLess(self.c.requested,0.)
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.debug.mode,"PRIORITY_S_CURVE")
        self.assertGreater(out.motor_pwm,0.)

    def test_s_integrated_duplicate_camera_frame_cannot_prove_right_leg(self):
        self.integrated_s_setup()
        self.c.s_left_seen=True
        self.now+=.10
        track=with_image_cue(TrackState(self.now,True,centerline=self.s_right,
                                        confidence=.8),ImageCue(-1,False),"BEND")
        for _ in range(5):
            sample=RangeSample(self.now,RangeStatus.OK,.15)
            out=self.c.step(SensorData(sample,RangeSample(self.now,RangeStatus.OK,.9),sample),
                            track,self.now)
            self.c.last_moving=out.motor_pwm>0.
            self.now+=.02
        self.assertEqual(self.c.s_right_frames,1)
        self.assertFalse(self.c.s_right_seen)

    def test_s_integrated_unknown_path_has_bounded_hold(self):
        self.integrated_s_setup()
        self.tick(path=self.s_left,kind="BEND",d=1)
        original_stamp=self.c.s_plan_stamp
        out=self.tick(kind="OPENING")
        self.assertEqual(self.c.debug.mode,"PRIORITY_S_PATH_HOLD")
        self.assertGreater(out.motor_pwm,0.)
        for _ in range(5):
            out=self.tick(kind="OPENING")
        self.assertEqual(self.c.debug.mode,"PRIORITY_S_PATH_UNKNOWN")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.s_plan_stamp,original_stamp)
        self.assertEqual(self.c.corner,4)

    def test_s_integrated_front_and_contact_override_path(self):
        self.integrated_s_setup()
        self.tick(path=self.s_left,kind="BEND",d=1)
        out=self.tick(f=.10,path=self.s_left,kind="BEND",d=1)
        self.assertEqual(out.motor_pwm,0.)
        out=self.tick(r=.025,path=self.s_left,kind="BEND",d=1)
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.contact)
        self.assertEqual(self.c.corner,4)

    def test_s_planner_clearance_scores_toward_close_wall(self):
        from racing.field.s_curve import SPlanner
        planner=self.integrated_s_setup()
        # Negative y approaches right wall. Use measured-horizon
        # kinematic candidates, not a swept-body collision certificate.
        right_path=planner.candidates[1*9+1][2]
        left_path=planner.candidates[7*9+7][2]
        self.assertGreater(SPlanner._side_cost(right_path,.20,.075),
                           SPlanner._side_cost(left_path,.20,.075))
        self.assertTrue(math.isinf(SPlanner._side_cost(right_path,.20,.04)))
        self.assertIsNone(planner.opening_probe(-1,.20,.08))
        self.assertLess(planner.opening_probe(-1,.27,.18),0.)

    def test_s_opening_probe_recorded_reacquisition_after_right_clearance(self):
        self.integrated_s_setup()
        self.c.s_left_seen=True
        # Actual 0550 race stationary OPENING snapshots after C4:
        # 29.585 / 29.745 / 29.842 s. Seed clear median history; use
        # distinct raw pairs and fresh directional frames, not synthetic
        # OPENING points. This is a snapshot regression, not closed loop.
        for _ in range(3):
            self.tick(l=.271861,r=.171916,f=.659022,kind="OPENING")
        self.c.last_moving=False
        for i,(l,r,f) in enumerate(((.271861,.171916,.659022),
                                    (.269555,.188390,.611312),
                                    (.268374,.189050,.606851))):
            out=self.tick(l=l,r=r,f=f,d=-1,kind="OPENING",row=60.)
            if i<2:
                self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_S_OPENING_PROBE")
        self.assertLess(self.c.requested,0.)
        self.assertGreater(out.motor_pwm,0.)
        self.assertFalse(self.c.s_right_seen)
        self.assertEqual(self.c.corner,4)
        started=self.c.s_probe_at
        for _ in range(9):
            out=self.tick(l=.268374,r=.189050,f=.606851,d=-1,kind="OPENING",row=60.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.s_probe_at,started)
        self.assertEqual(self.c.corner,4)

    def test_s_opening_probe_needs_widening_and_clearance(self):
        for l,r,d in ((.15,.15,-1),(.27,.075,-1),(.27,.18,0),(.27,.18,1)):
            self.integrated_s_setup()
            self.c.s_left_seen=True
            for _ in range(5):
                out=self.tick(l=l,r=r,d=d,kind="OPENING",row=60.)
            self.assertIsNone(self.c.s_probe_at)
            self.assertEqual(out.motor_pwm,0.)

    def test_s_opening_probe_requires_left_leg_and_never_marks_right_leg(self):
        self.integrated_s_setup()
        for _ in range(5):
            out=self.tick(l=.27,r=.18,d=-1,kind="OPENING",row=60.)
        self.assertIsNone(self.c.s_probe_at)
        self.assertFalse(self.c.s_right_seen)
        self.assertEqual(out.motor_pwm,0.)

    def test_s_opening_probe_cannot_override_front_or_side_contact(self):
        self.integrated_s_setup()
        self.c.s_left_seen=True
        for _ in range(5):
            self.tick(l=.27,r=.18,d=-1,kind="OPENING",row=60.)
        self.assertIsNotNone(self.c.s_probe_at)
        out=self.tick(l=.27,r=.18,f=.10,d=-1,kind="OPENING",row=60.)
        self.assertEqual(out.motor_pwm,0.)
        out=self.tick(l=.27,r=.025,d=-1,kind="OPENING",row=60.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.contact)

    def test_s_opening_probe_yields_to_real_path(self):
        self.integrated_s_setup()
        self.c.s_left_seen=True
        for _ in range(5):
            self.tick(l=.27,r=.18,d=-1,kind="OPENING",row=60.)
        self.assertIsNotNone(self.c.s_probe_at)
        out=self.tick(l=.27,r=.18,d=-1,path=self.s_right,kind="BEND")
        self.assertEqual(self.c.debug.mode,"PRIORITY_S_CURVE")
        self.assertLess(self.c.requested,0.)
        self.assertGreater(out.motor_pwm,0.)

    def single_side_tick(self,l=None,r=.15,f=.9,d=1,kind="BEND",path=None,
                         missing_status=RangeStatus.TIMEOUT):
        self.now+=.1
        def sample(x):
            return (RangeSample(self.now,missing_status) if x is None
                    else RangeSample(self.now,RangeStatus.OK,x))
        track=with_image_cue(TrackState(self.now,True,centerline=path or self.s_left,
                             confidence=.8,curvature_inv_m=2.*d),
                             ImageCue(d,False),kind)
        out=self.c.step(SensorData(sample(l),sample(f),sample(r)),track,self.now)
        self.c.last_moving=out.motor_pwm>0.
        return out

    def single_side_setup(self):
        self.integrated_s_setup()
        # Synthetic wide-left corridor and a real kinematic bend fixture.
        # No assumption that the recorded failure was this clear.
        for _ in range(3):
            self.single_side_tick(l=.55)
        self.c._steer=0.
        self.assertEqual(self.c.corner,4)

    def test_s_single_side_timeout_bounded_recovery(self):
        self.single_side_setup()
        first=self.single_side_tick()
        self.assertEqual(first.motor_pwm,0.)
        out=self.single_side_tick()
        self.assertEqual(self.c.debug.mode,"PRIORITY_S_SINGLE_SIDE")
        self.assertGreater(out.motor_pwm,0.)
        self.assertLessEqual(out.motor_pwm,.25+1e-9)
        self.assertGreater(out.steering_rad,0.)
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.exit_count,0)
        self.assertFalse(self.c.s_right_seen)
        for _ in range(10):
            out=self.single_side_tick()
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,4)

    def test_s_single_side_rejects_front_loss_and_both_side_loss(self):
        self.single_side_setup()
        for _ in range(3):
            out=self.single_side_tick(f=None)
        self.assertEqual(out.motor_pwm,0.)
        out=self.single_side_tick(r=None)
        self.assertEqual(out.motor_pwm,0.)

    def test_s_single_side_rejects_invalid_and_fake_opening_path(self):
        self.single_side_setup()
        for _ in range(2):
            out=self.single_side_tick(missing_status=RangeStatus.INVALID)
        self.assertEqual(out.motor_pwm,0.)
        for _ in range(2):
            out=self.single_side_tick(kind="OPENING")
        self.assertEqual(out.motor_pwm,0.)

    def test_s_single_side_requires_recent_actual_opening(self):
        self.integrated_s_setup()
        for _ in range(3):
            self.single_side_tick(l=.18)
        for _ in range(3):
            out=self.single_side_tick()
        self.assertEqual(out.motor_pwm,0.)

    def test_s_single_side_rejects_close_remaining_wall(self):
        self.single_side_setup()
        for _ in range(3):
            out=self.single_side_tick(r=.085)
        self.assertEqual(out.motor_pwm,0.)
        out=self.single_side_tick(r=.025)
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.guard_right.contact)

    def test_s_single_side_recorded_front_timeout_never_authorizes_motion(self):
        self.integrated_s_setup()
        # Snapshot values from priority_c3_s_recovery, not a closed-loop
        # replay. Prior wide left then last good 17.79 cm, front TIMEOUT.
        self.single_side_tick(l=.735012,r=.111429,f=.921982)
        self.single_side_tick(l=.177909,r=.112153,f=.860269)
        path=((.230317,.011606),(.276156,.074681),(.309527,.102529),
              (.347112,.163060),(.427008,.236629),(.455637,.238688),
              (.518696,.258652),(.549138,.275007),(.592291,.307962))
        for _ in range(3):
            out=self.single_side_tick(l=None,r=.104880,f=None,path=path)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,4)

    def test_s_preview_tightening_curvature_respects_observed_horizon(self):
        planner=self.integrated_s_setup()
        k0,k1=planner.limit*.5,planner.limit
        old=math.atan(planner.wheelbase*k0)
        full=planner.preview_steering(k0,k1,old,.65,.22,.12)
        short=planner.preview_steering(k0,k1,old,.37,.22,.12)
        self.assertGreater(full,short)
        self.assertGreater(short,old)
        self.assertLessEqual(full,planner.maximum)
        self.assertAlmostEqual(full,math.atan(planner.wheelbase*(.4*k0+.6*k1)))
        self.assertEqual(planner.preview_steering(k0,k1,old,.20,.22,.12),old)
        self.assertEqual(planner.preview_steering(k0,k1,old,.65,.08,.22),old)
        self.assertEqual(planner.preview_steering(k0,-k1,old,.65,.22,.22),old)

    def test_s_recorded_transient_opposite_fit_does_not_reverse(self):
        self.integrated_s_setup()
        # Real centreline snapshots: 0609 race, 9.183 and 9.415 s.
        # The latter fit previously requested -22 degrees with cue=0.
        left_path=((.409204,-.054143),(.443825,.088569),(.514082,.113170),
                   (.540502,.203033),(.562012,.264103))
        wrong_path=((.262197,.021092),(.317239,.089797),(.343674,.135651),
                    (.352300,-.056637),(.391020,-.311356),(.398699,-.310898))
        for _ in range(3):
            self.tick(l=.218174,r=.125691,f=.897406,path=left_path,kind="BEND")
        self.assertTrue(self.c.s_left_seen)
        out=self.tick(l=.242247,r=.112060,f=.921543,path=wrong_path,kind="BEND")
        self.assertGreaterEqual(out.steering_rad,0.)
        self.assertGreaterEqual(self.c.requested,0.)
        self.assertEqual(self.c.s_path_direction,1)
        self.assertFalse(self.c.s_right_seen)
        self.assertEqual(self.c.corner,4)

    def test_s_unconfirmed_reversal_needs_distinct_compatible_frames(self):
        self.integrated_s_setup()
        for _ in range(3):
            self.tick(path=self.s_left,kind="BEND",d=1)
        self.assertTrue(self.c.s_left_seen)
        for i in range(3):
            out=self.tick(path=self.s_right,kind="BEND")
            if i<2:
                self.assertGreaterEqual(out.steering_rad,0.)
                self.assertEqual(self.c.s_path_direction,1)
        self.assertEqual(self.c.s_path_direction,-1)
        self.assertLess(self.c.requested,0.)
        self.assertEqual(self.c.corner,4)

    def test_s_preview_command_side_cost_does_not_ignore_close_wall(self):
        planner=self.integrated_s_setup()
        self.assertTrue(math.isinf(planner._command_side_cost(planner.maximum,.05,.20)))
        self.assertEqual(planner._command_side_cost(-planner.maximum,.05,.20),0.)

    def test_s_fast_slew_is_only_normal_integrated_path(self):
        from racing.fusion.controller import StepDebug
        self.integrated_s_setup()
        maximum=self.c.p.vehicle.max_steering_rad
        self.c._steer=0.
        out=self.c._emit(StepDebug(),maximum,30,"PRIORITY_S_CURVE",.02)
        self.assertAlmostEqual(out.steering_rad,min(maximum,.24))
        self.c._steer=0.
        out=self.c._emit(StepDebug(),maximum,30,"PRIORITY_PATH_TURN",.02)
        self.assertAlmostEqual(out.steering_rad,min(maximum,self.c.tune.steer_rate*.02))

    def test_s_integrated_timeout_is_stop_not_c6(self):
        self.integrated_s_setup()
        self.c.turn_at=self.now-2*self.c.tune.turn_max_s
        out=self.tick(path=self.s_left,kind="BEND",d=1)
        self.assertEqual(out.motor_pwm,0.)
        self.assertTrue(self.c.failed)
        self.assertEqual(self.c.corner,4)

    def s_near_entry_setup(self,cap=30,integrated=True):
        self.exam_s_entry_setup(corner=4,cap=cap)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,
                            s_curve_path=integrated).validate()
        # Short observed bends from the failed 063021 / 063111 runs.
        # These are snapshot regressions, not a closed-loop replay.
        self.near_paths=(
            ((.244409,.025369),(.287498,.069560),(.306488,.087673),
             (.410347,.139719),(.414731,.196778),(.446693,.248169)),
            ((.274750,.073766),(.298341,.090882),(.347851,.126176),
             (.407194,.122811),(.414722,.212991),(.438461,.275269)),
            ((.283259,-.069180),(.333246,.027997),(.379028,.099028),
             (.394807,.132530),(.403947,.255200),(.423123,.276285)),
            ((.298183,-.002541),(.322411,.002355),(.369901,.093420),
             (.385938,.153705),(.392397,.261727)))

    def test_s_near_entry_recorded_short_bends_both_failed_runs(self):
        for j,l,r,f in ((0,.190212,.105042,.819311),(2,.254108,.088099,.846268)):
            self.s_near_entry_setup()
            for _ in range(3):
                self.tick(l=l,r=r,f=f)
            self.far_entry_tick(l=l,r=r,f=f,path=self.near_paths[j],
                                kind="BEND",curvature=1.87 if j==0 else 2.24)
            self.assertIsNone(self.c.turn_at)
            self.far_entry_tick(l=.801015 if j==0 else .286794,r=r,f=f,
                                path=self.near_paths[j+1],kind="BEND",
                                curvature=1.96 if j==0 else 2.35)
            self.assertEqual(self.c.corner,4)
            self.assertEqual(self.c.phase,"TURN")
            self.assertEqual(self.c.source,"camera")
            self.assertFalse(self.c.gate_failure)

    def test_s_near_entry_rejects_duplicate_and_expired_frames(self):
        self.s_near_entry_setup()
        self.now+=.10
        sample=RangeSample(self.now,RangeStatus.OK,.15)
        samples=SensorData(sample,RangeSample(self.now,RangeStatus.OK,.9),sample)
        track=with_image_cue(TrackState(self.now,True,centerline=self.near_paths[0],
                                        confidence=.6,curvature_inv_m=1.87),
                             ImageCue(),"BEND")
        for _ in range(4):
            self.c.step(samples,track,self.now)
            self.now+=.02
        self.assertEqual(self.c.path_entry_count,1)
        self.assertIsNone(self.c.turn_at)
        self.now+=.20
        self.far_entry_tick(path=self.near_paths[1],kind="BEND",curvature=1.96)
        self.assertIsNone(self.c.turn_at)

    def test_s_near_entry_requires_geometry_and_matching_direction(self):
        for path_sign,kind,curvature,d in ((1,"STRAIGHT",2.,0),
                                           (1,"BEND",-.7,0),
                                           (1,"BEND",2.,-1),
                                           (-1,"BEND",-2.,0),
                                           (0,"BEND",2.,0)):
            self.s_near_entry_setup()
            path=(tuple((x,path_sign*y) for x,y in self.near_paths[0])
                  if path_sign else tuple((x,.14) for x,y in self.near_paths[0]))
            for _ in range(3):
                self.far_entry_tick(path=path,kind=kind,curvature=curvature,d=d)
            self.assertIsNone(self.c.turn_at)

    def test_s_near_entry_never_overrides_current_safety(self):
        for l,r,f in ((.15,.15,.10),(.15,.025,.9),(.15,.15,None),
                      (.15,None,.9)):
            with self.subTest(l=l,r=r,f=f):
                self.s_near_entry_setup()
                for _ in range(3):
                    out=self.far_entry_tick(l=l,r=r,f=f,path=self.near_paths[0],
                                            kind="BEND",curvature=1.87)
                    self.assertIsNone(self.c.turn_at)
                    # Invalid/missing ranges prevent new camera entry,
                    # but the existing straight fallback may still drive.
                    # Hard front/side obstacles must stop regardless.
                    if f==.10 or r==.025:
                        self.assertEqual(out.motor_pwm,0.)
                    else:
                        self.assertLessEqual(out.motor_pwm,.30)
                        self.assertNotIn(self.c.debug.mode,("PRIORITY_S_CURVE",
                                                           "PRIORITY_S_SINGLE_SIDE"))

    def test_s_near_entry_is_scoped_to_integrated_low_cap(self):
        for cap,integrated in ((100,True),(30,False)):
            self.s_near_entry_setup(cap=cap,integrated=integrated)
            for _ in range(3):
                self.far_entry_tick(path=self.near_paths[0],kind="BEND",curvature=1.87)
            self.assertIsNone(self.c.turn_at)

    def test_s_near_entry_can_take_over_safe_prior_alignment(self):
        self.s_near_entry_setup()
        self.c.post_turn_dir=1
        for path in self.near_paths[:2]:
            self.c.last_moving=False
            self.far_entry_tick(path=path,kind="BEND",curvature=1.87)
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera")
        self.assertEqual(self.c.post_turn_dir,0)

    def unified_setup(self,corner=3):
        self.exam_s_entry_setup(corner=corner)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,
                            s_curve_path=True,unified_path=True).validate()
        k=1.5
        self.unified_bend=tuple((math.sin(k*s)/k,(1.-math.cos(k*s))/k)
                                for s in (.22,.30,.38,.46,.54,.62))
        self.unified_straight=((.20,0.),(.30,0.),(.45,0.),(.60,0.))

    def assert_unified_command(self,out,source):
        plan=self.c.unified_plan
        self.assertIsNotNone(plan)
        self.assertEqual(self.c.unified_source,source)
        self.assertAlmostEqual(plan.steering,
                               math.atan(self.c.p.vehicle.wheelbase_m*plan.near_curvature))
        self.assertAlmostEqual(out.steering_rad,plan.steering)
        self.assertEqual(self.c.approach_weight,0.)
        self.assertGreater(out.motor_pwm,0.)

    def test_unified_plan_reachable_and_matches_initial_curvature(self):
        from racing.field.s_curve import SPlanner
        self.unified_setup()
        p=SPlanner(.18,.384,.35)
        plan=p.continuous_plan(self.unified_bend,.10,1,left=.17,right=.15,
                               max_delta=.03,allowed_sign=1,turn_only=True)
        self.assertIsNotNone(plan)
        self.assertLessEqual(abs(plan.steering-.10),.03+1e-9)
        self.assertAlmostEqual(plan.steering,math.atan(.18*plan.near_curvature))
        self.assertAlmostEqual(plan.points[0][0],.05*math.cos(.025*plan.near_curvature))
        self.assertAlmostEqual(plan.points[0][1],.05*math.sin(.025*plan.near_curvature))
        self.assertGreaterEqual(plan.far_curvature,0.)
        self.assertIsNone(p.continuous_plan(self.unified_bend,.10,1,
                          left=.04,right=.15,max_delta=.03,allowed_sign=1))
        self.assertIsNone(p.continuous_plan(self.unified_bend,-.20,1,
                          left=.15,right=.15,max_delta=.03,allowed_sign=1))

    def test_unified_approach_turn_share_initial_curvature_command(self):
        for corner in (1,2,3,4,6):
            with self.subTest(corner=corner):
                self.unified_setup(corner)
                out=self.tick(path=self.unified_bend,kind="BEND",curvature=1.5)
                self.assertIsNone(self.c.turn_at)
                self.assert_unified_command(out,"camera_approach")
                self.assertGreater(out.steering_rad,0.)
                out=self.tick(path=self.unified_bend,kind="BEND",curvature=1.5)
                self.assertIsNotNone(self.c.turn_at)
                self.assert_unified_command(out,"camera_s" if corner==4 else "camera_turn")
                self.assertEqual(self.c.corner,corner)

    def test_unified_straight_and_alignment_use_one_fit(self):
        self.unified_setup()
        out=self.tick(path=self.unified_straight,kind="STRAIGHT",curvature=0.)
        self.assert_unified_command(out,"camera_approach")
        self.c.post_turn_dir=1
        out=self.tick(path=self.unified_straight,kind="STRAIGHT",curvature=0.)
        self.assert_unified_command(out,"camera_align")
        self.assertIsNone(self.c.turn_at)

    def test_unified_invalid_or_opposed_approach_is_explicit_fallback(self):
        for path,kind,curv,d in (
            (self._unified_test_path(-1),"BEND",-1.5,0),
            (self._unified_test_path(1),"BEND",1.5,-1),
            (self._unified_test_path(1),"OPENING",1.5,0),
            (((.20,.0),(.30,.0)),"STRAIGHT",0.,0)):
            with self.subTest(kind=kind,curv=curv,d=d):
                self.unified_setup()
                self.tick(path=path,kind=kind,curvature=curv,d=d)
                self.assertIsNone(self.c.unified_plan)
                self.assertEqual(self.c.unified_source,"fallback")
                self.assertIsNone(self.c.turn_at)

    @staticmethod
    def _unified_test_path(d):
        return tuple((math.sin(1.5*s)/1.5,d*(1.-math.cos(1.5*s))/1.5)
                     for s in (.22,.30,.38,.46,.54,.62))

    def test_unified_turn_without_supported_fit_stops(self):
        self.unified_setup()
        self.c._begin(1,"camera_path",self.now-.05)
        out=self.tick(path=((.65,.10),(.70,.15),(.75,.23)),kind="BEND",curvature=1.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_UNKNOWN")
        self.assertIsNone(self.c.unified_plan)
        self.assertEqual(self.c.corner,3)

    def test_unified_safety_override_cannot_be_cancelled(self):
        self.unified_setup()
        maximum=self.c.p.vehicle.max_steering_rad
        self.assertAlmostEqual(self.c._unified_turn_safety(.20,-.08,maximum),-.08)
        self.assertAlmostEqual(self.c._unified_turn_safety(-.20,-.08,maximum),-.20)
        for l,r,f in ((.15,.15,.10),(.025,.15,.9),(.15,.025,.9)):
            self.unified_setup()
            out=self.tick(l=l,r=r,f=f,path=self.unified_bend,kind="BEND",curvature=1.5)
            self.assertEqual(out.motor_pwm,0.)
            self.assertIsNone(self.c.unified_plan)

    def test_unified_and_approach_preview_mutually_exclusive(self):
        self.assertFalse(Tuning().unified_path)
        self.unified_setup()
        with self.assertRaises(ValueError):
            replace(self.c.tune,approach_preview=True).validate()
        with self.assertRaises(ValueError):
            replace(self.c.tune,s_curve_path=False).validate()

    def continuity_setup(self,corner=3):
        self.exam_s_entry_setup(corner=corner)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,
                            s_curve_path=True,bend_continuity=True).validate()
        # 172206_race1, 3.188 / 3.221 s, before the committed turn.
        self.early_paths=(
            ((.448275,-.095743),(.498801,.040375),(.562900,.108487),
             (.596701,.113477),(.664395,.156077)),
            ((.445638,.055894),(.475311,.069332),(.527683,.098396),
             (.570332,.103409),(.625588,.163761),(.644938,.176158)))

    def test_continuity_early_observed_branch_before_turn(self):
        self.continuity_setup()
        for _ in range(3):
            self.tick(l=.20,r=.10)
        self.tick(l=.20,r=.10,path=self.early_paths[0],kind="BEND",curvature=-.911)
        self.assertIsNone(self.c.turn_at)
        self.assertEqual(self.c.early_bend_count,1)
        self.assertEqual(self.c.approach_weight,0.)
        out=self.tick(l=.20,r=.10,path=self.early_paths[1],kind="BEND",curvature=.554)
        self.assertIsNone(self.c.turn_at)
        self.assertEqual(self.c.approach_weight,1.)
        self.assertGreater(self.c.requested,.06)
        self.assertLessEqual(self.c.requested,self.c.p.vehicle.max_steering_rad*.45)
        self.assertGreater(out.motor_pwm,0.)

    def test_continuity_straight_and_wrong_cue_keep_pd(self):
        self.continuity_setup()
        for _ in range(3):
            self.tick(l=.20,r=.10)
        for _ in range(2):
            self.tick(l=.20,r=.10,path=self.early_paths[1],kind="BEND",d=-1,curvature=.554)
        self.assertEqual(self.c.approach_weight,0.)
        self.assertEqual(self.c.early_bend_count,0)
        self.tick(path=self.early_paths[1],kind="STRAIGHT")
        self.assertEqual(self.c.approach_weight,0.)
        self.assertIsNone(self.c.turn_at)

    def test_continuity_early_branch_vetoed_by_clearance(self):
        self.continuity_setup()
        for _ in range(3):
            self.tick(l=.10,r=.20)
        for path in self.early_paths:
            self.tick(l=.10,r=.20,path=path,kind="BEND",curvature=.554)
        self.assertEqual(self.c.approach_weight,0.)
        self.assertIsNone(self.c.turn_at)

    def test_continuity_recorded_s_zero_fit_rejected(self):
        from racing.field.s_curve import SPlanner
        self.integrated_s_setup()
        self.c.tune=replace(self.c.tune,bend_continuity=True).validate()
        # 172206_race1, 8.865 -> 8.898 s: witnessed strong left bend
        # followed by a mixed, short and poorly ordered centerline.
        strong=((.359446,.001135),(.381744,.122672),
                (.399138,.246230),(.417669,.292546))
        weak=((.315924,-.082608),(.345282,.098503),
              (.363268,.023651),(.376963,.260400))
        out=self.tick(l=.26,r=.12,path=strong,kind="BEND",curvature=2.239)
        self.assertGreater(self.c.s_plan.steering,.20)
        before=self.c.s_plan_stamp
        self.c.s_left_seen=True
        out=self.tick(l=.26,r=.12,path=weak,kind="BEND",curvature=2.481)
        self.assertTrue(self.c.s_continuity_rejected)
        self.assertGreater(self.c.requested,.10)
        self.assertGreater(out.motor_pwm,0.)
        self.assertIn(self.c.debug.mode,("PRIORITY_S_CURVE","PRIORITY_S_PATH_HOLD"))
        self.assertGreaterEqual(self.c.s_plan_stamp,before)

    def test_continuity_keeps_real_s_reversal_and_exit(self):
        self.integrated_s_setup()
        self.c.tune=replace(self.c.tune,bend_continuity=True).validate()
        for _ in range(3):
            self.tick(path=self.s_left,kind="BEND",d=1,curvature=1.5)
        self.assertTrue(self.c.s_left_seen)
        for _ in range(3):
            out=self.tick(path=self.s_right,kind="BEND",d=-1,curvature=-1.5)
            self.assertLess(self.c.requested,-.08)
            self.assertGreater(out.motor_pwm,0.)
        self.assertTrue(self.c.s_right_seen)
        self.tick(path=self.s_straight,kind="STRAIGHT",curvature=0.,heading=0.,bilateral=True)
        self.assertEqual(self.c.corner,6)

    def test_continuity_does_not_override_hard_stop(self):
        self.continuity_setup()
        for _ in range(2):
            out=self.tick(l=.20,r=.10,f=.10,path=self.early_paths[1],kind="BEND",curvature=2.)
            self.assertEqual(out.motor_pwm,0.)
        self.integrated_s_setup()
        self.c.tune=replace(self.c.tune,bend_continuity=True).validate()
        self.tick(path=self.s_left,kind="BEND",d=1,curvature=2.)
        out=self.tick(l=.15,r=.025,path=self.s_left,kind="BEND",d=1,curvature=2.)
        self.assertEqual(out.motor_pwm,0.)

    def test_continuity_flag_conflicts(self):
        self.continuity_setup()
        self.assertFalse(Tuning().bend_continuity)
        for changes in (dict(unified_path=True),dict(approach_preview=True),dict(s_curve_path=False)):
            with self.assertRaises(ValueError):
                replace(self.c.tune,**changes).validate()

    def approach_preview_setup(self,corner=3,enabled=True):
        self.exam_s_entry_setup(corner=corner)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,
                            s_curve_path=True,approach_preview=enabled).validate()
        self.preview_path=((.28,.025),(.34,.05),(.40,.10),(.47,.15))
        self._preview_kwargs=dict(path=self.preview_path,kind="BEND",curvature=1.2)

    def test_approach_preview_first_frame_all_ordinary_and_s_entry(self):
        for corner in (1,2,3,4,6):
            with self.subTest(corner=corner):
                self.approach_preview_setup(corner,False)
                self.tick(**self._preview_kwargs)
                baseline=self.c.requested
                self.assertIsNone(self.c.turn_at)
                self.approach_preview_setup(corner,True)
                out=self.tick(**self._preview_kwargs)
                self.assertIsNone(self.c.turn_at)
                self.assertGreater(self.c.approach_weight,0.)
                self.assertGreater(self.c.requested,baseline)
                self.assertLessEqual(abs(self.c.requested),self.c.p.vehicle.max_steering_rad*.45)
                self.assertGreater(out.motor_pwm,0.)
                self.assertEqual(self.c.corner,corner)

    def test_approach_preview_preserves_turn_entry_and_clears_diagnostics(self):
        for corner in (3,4):
            self.approach_preview_setup(corner)
            self.tick(**self._preview_kwargs)
            self.assertGreater(self.c.approach_weight,0.)
            self.assertIsNone(self.c.turn_at)
            self.tick(**self._preview_kwargs)
            self.assertIsNotNone(self.c.turn_at)
            self.assertEqual(self.c.approach_weight,0.)
            self.assertIsNone(self.c.approach_target)

    def test_approach_preview_c4_current_direction_cue(self):
        self.approach_preview_setup(4)
        self.tick(d=1,**self._preview_kwargs)
        self.assertIsNone(self.c.turn_at)
        self.assertGreater(self.c.approach_weight,0.)

    def test_approach_preview_rejects_incompatible_or_unobserved_paths(self):
        for path,kind,curvature,d in (
            (((.28,.14),(.34,.14),(.40,.14),(.47,.14)),"BEND",2.,0),
            (((.28,-.025),(.34,-.05),(.40,-.10),(.47,-.15)),"BEND",-2.,0),
            (((.28,.025),(.34,.05),(.40,.10),(.47,.15)),"BEND",-2.,0),
            (((.28,.025),(.34,.05),(.40,.10),(.47,.15)),"BEND",2.,-1),
            (((.28,.025),(.34,.05),(.40,.10),(.47,.15)),"OPENING",2.,0),
            (((.28,.025),(.34,.05),(.40,.10),(.47,.15)),"STRAIGHT",2.,0)):
            with self.subTest(kind=kind,curvature=curvature,d=d):
                self.approach_preview_setup()
                self.tick(path=path,kind=kind,curvature=curvature,d=d)
                self.assertEqual(self.c.approach_weight,0.)
                self.assertIsNone(self.c.turn_at)

    def test_approach_preview_respects_front_stop_and_missing_ranges(self):
        for l,r,f in ((.15,.15,.10),(.15,.15,None),(.15,None,.9),
                      (.025,.15,.9),(.10,.20,.9),(.23,.07,.9)):
            with self.subTest(l=l,r=r,f=f):
                self.approach_preview_setup()
                out=self.tick(l=l,r=r,f=f,**self._preview_kwargs)
                self.assertEqual(self.c.approach_weight,0.)
                self.assertIsNone(self.c.turn_at)
                if f==.10 or l==.025:
                    self.assertEqual(out.motor_pwm,0.)

    def test_approach_preview_rejects_old_frame_and_alignment(self):
        self.approach_preview_setup()
        self.c.cue_stamp=self.now+.1
        self.tick(**self._preview_kwargs)
        self.assertEqual(self.c.approach_weight,0.)
        self.approach_preview_setup()
        self.c.post_turn_dir=1
        self.tick(**self._preview_kwargs)
        self.assertEqual(self.c.approach_weight,0.)

    def test_approach_preview_tapers_for_predicted_inner_clearance(self):
        self.approach_preview_setup()
        for _ in range(3):
            self.tick(l=.15,r=.15)
        self.tick(l=.15,r=.15,**self._preview_kwargs)
        weight=self.c.approach_weight
        self.assertGreater(weight,0.)
        self.approach_preview_setup()
        for _ in range(3):
            self.tick(l=.13,r=.17)
        self.tick(l=.13,r=.17,**self._preview_kwargs)
        self.assertLess(self.c.approach_weight,weight)
        self.approach_preview_setup()
        self.c.cap_pct=100
        self.tick(**self._preview_kwargs)
        self.assertEqual(self.c.approach_weight,0.)

    def c6_preview_setup(self):
        self.exam_s_entry_setup(corner=6)
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,
                            s_curve_path=True).validate()
        for _ in range(3):
            self.tick(l=.202159,r=.109555)
        self.c._begin(1,"camera_path",self.now-.05)
        # 163247_race1: 17.238 and 17.304 s, real observed centerlines.
        self.c6_path=((.423835,.064393),(.521016,.065203),
                      (.563258,.095284),(.589705,.155806),
                      (.618362,.255828))
        self.c6_mixed=((.408455,-.124433),(.434030,-.139569),
                       (.528446,.075766),(.553727,.042910),
                       (.591675,.207066),(.613860,.220748))

    def test_c6_preview_recorded_tightening_bend(self):
        self.c6_preview_setup()
        out=self.tick(l=.202159,r=.109555,f=.816,path=self.c6_path,
                      kind="BEND",curvature=1.0)
        self.assertEqual(self.c.debug.mode,"PRIORITY_PATH_TURN")
        self.assertAlmostEqual(self.c.path_steer_rad,.12547,places=4)
        self.assertGreater(self.c.turn_feedforward,.20)
        self.assertLessEqual(self.c.turn_feedforward,self.c.p.vehicle.max_steering_rad)
        self.assertGreater(out.steering_rad,0.)
        self.assertGreater(out.motor_pwm,0.)
        self.assertEqual(self.c.corner,6)

    def test_c6_preview_ignores_minority_opposite_points(self):
        self.c6_preview_setup()
        out=self.tick(l=.202159,r=.109555,path=self.c6_mixed,
                      kind="BEND",curvature=1.0)
        self.assertGreater(self.c.turn_feedforward,.19)
        self.assertGreater(self.c.turn_feedforward,self.c.path_steer_rad)
        self.assertGreater(out.motor_pwm,0.)

    def test_c6_preview_not_used_on_other_corners_or_high_cap(self):
        for corner,cap in ((1,30),(2,30),(3,30),(6,100)):
            with self.subTest(corner=corner,cap=cap):
                self.c6_preview_setup()
                self.c.corner=corner
                self.c.cap_pct=cap
                self.tick(l=.202159,r=.109555,path=self.c6_path,
                          kind="BEND",curvature=1.0)
                self.assertAlmostEqual(self.c.turn_feedforward,
                                       self.c.path_steer_rad)

    def test_c6_preview_requires_real_compatible_geometry_and_clearance(self):
        self.c6_preview_setup()
        now=self.now
        maximum=self.c.p.vehicle.max_steering_rad
        raw_l=RangeSample(now,RangeStatus.OK,.202159)
        raw_r=RangeSample(now,RangeStatus.OK,.109555)
        def preview(path,kind="BEND",left=raw_l,right=raw_r,
                    front=.816,d=0,age=0.):
            self.c.cue_direction=d
            track=with_image_cue(TrackState(now-age,True,centerline=path,
                                           confidence=.8),ImageCue(d,False),kind)
            return self.c._c6_preview_steer(track,.12,now,left,right,
                                            front,.20,maximum)
        self.assertGreater(preview(self.c6_path),.20)
        for result in (preview(self.c6_path,kind="STRAIGHT"),
                       preview(self.c6_path,kind="OPENING"),
                       preview(self.c6_path,d=-1),
                       preview(self.c6_path,age=.20),
                       preview(self.c6_path,left=RangeSample(now,RangeStatus.OK,.10)),
                       preview(self.c6_path,right=RangeSample(now,RangeStatus.OK,.05)),
                       preview(self.c6_path,front=.22),
                       preview(tuple((x,.14) for x,y in self.c6_path)),
                       preview(tuple((x,-y) for x,y in self.c6_path))):
            self.assertAlmostEqual(result,.12)

    def test_c6_preview_preserves_hard_stop_and_path_loss(self):
        for l,r,f,path in ((.202159,.109555,.10,None),
                           (.025,.109555,.9,None),
                           (.202159,.109555,.9,((.4,.03),(.5,.08)))):
            with self.subTest(l=l,r=r,f=f,path=path):
                self.c6_preview_setup()
                out=self.tick(l=l,r=r,f=f,path=path or self.c6_path,
                              kind="BEND",curvature=1.0)
                self.assertEqual(out.motor_pwm,0.)
                self.assertEqual(self.c.corner,6)

    def test_c6_single_direction_lattice_keeps_both_curvature_knots_left(self):
        from racing.field.s_curve import SPlanner
        self.c6_preview_setup()
        planner=SPlanner(self.c.p.vehicle.wheelbase_m,
                         self.c.p.vehicle.max_steering_rad,self.c.tune.lookahead_m)
        plan=planner.plan(self.c6_path,0.,1,left=.20,right=.11,
                          preview=True,allowed_sign=1,turn_only=True)
        self.assertIsNotNone(plan)
        self.assertGreaterEqual(plan.near_curvature,0.)
        self.assertGreaterEqual(plan.far_curvature,0.)
        self.assertGreater(plan.steering,.20)

    def test_s_integrated_far_entry_can_take_over_safe_alignment(self):
        self.far_entry_setup()
        self.c.corner=4
        self.c.tune=replace(self.c.tune,priority_side_near_m=.04,s_curve_path=True).validate()
        # Keep the prior alignment pending to isolate the priority gate,
        # not to claim a dynamic replay of vehicle motion.
        self.c.post_turn_dir=1
        for i,path in enumerate(self.far_paths):
            self.c.last_moving=False
            out=self.far_entry_tick(l=.20,r=.11,path=path,kind="BEND",curvature=.4)
            if i<2:
                self.assertIsNone(self.c.turn_at)
                self.assertEqual(self.c.post_turn_dir,1)
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.post_turn_dir,0)
        self.assertEqual(self.c.source,"camera")
        self.assertGreater(out.motor_pwm,0.)

    def test_s_reverse_recorded_c4_c5_handoff(self):
        self.s_camera_reverse_setup()
        self.c.turn_at=self.now-1.9
        origin=self.now+.20
        # 050015_race1, 21.956605..22.119421 s: distinct camera
        # frames, raw asynchronous sonar samples and command-derived yaw.
        # Initialize the witnessed C4 turn; not a closed-loop replay.
        trace=(
            (0.,.158697,.867338,.169244,-.067881,-.035791,-.003695,-.036983,.847710),
            (.031882,.142021,.867338,.169244,.028391,-.035791,-.003695,-.005783,.868934),
            (.064272,.142021,.501826,.169244,.028391,.060470,-.003695,.025752,.891661),
            (.096403,.142021,.501826,.204557,.028391,.060470,.092554,.058261,.914833),
            (.128137,.125278,.501826,.204557,.124738,.060470,.092554,.088492,.937609),
            (.162816,.125278,.879397,.204557,.124738,.156829,.092554,.119944,.960212))
        for i,(at,l,f,r,lt,ft,rt,ct,yaw) in enumerate(trace):
            self.now=origin+at
            self.c.turn_yaw=yaw
            samples=SensorData(RangeSample(origin+lt,RangeStatus.OK,l),
                               RangeSample(origin+ft,RangeStatus.OK,f),
                               RangeSample(origin+rt,RangeStatus.OK,r))
            # The neutral centerline satisfies TrackState's validity contract.
            # The gate uses the direction cue, not this synthetic path point.
            track=with_image_cue(TrackState(origin+ct,True,centerline=((.2,0.),),
                                            confidence=.6),ImageCue(-1,False),"BEND")
            out=self.c.step(samples,track,self.now)
            self.c.last_moving=out.motor_pwm>0
            self.assertGreater(out.motor_pwm,0.)
            self.assertEqual(self.c.corner,4 if i<5 else 5)
            self.assertFalse(self.c.opening_seen)
        self.assertEqual(self.c.phase,"TURN")
        self.assertEqual(self.c.source,"camera")
        self.assertEqual(self.c._turn_dir,-1)
        self.assertEqual(self.c.turn_yaw,0.)
        self.assertLess(self.c.requested,0.)

    def test_s_reverse_requires_distinct_camera_frames(self):
        self.s_camera_reverse_setup()
        self.now+=.10
        sample=RangeSample(self.now,RangeStatus.OK,.15)
        samples=SensorData(sample,RangeSample(self.now,RangeStatus.OK,.9),sample)
        track=with_image_cue(TrackState(self.now,True,centerline=((.2,0.),),confidence=.6),
                             ImageCue(-1,False),"BEND")
        for _ in range(4):
            self.c.step(samples,track,self.now)
            self.now+=.02
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.s_reverse_frames,1)
        self.tick(d=-1,kind="BEND")
        self.assertEqual(self.c.corner,4)

    def test_s_reverse_requires_consecutive_right_cues(self):
        self.s_camera_reverse_setup()
        for d in (-1,-1,0,-1,-1):
            self.tick(d=d,kind="BEND")
            self.assertEqual(self.c.corner,4)
        self.tick(d=-1,kind="BEND")
        self.assertEqual(self.c.corner,5)

    def test_s_reverse_expires_old_frames(self):
        self.s_camera_reverse_setup()
        self.tick(d=-1,kind="BEND")
        self.tick(d=-1,kind="BEND")
        self.now+=.20
        self.tick(d=-1,kind="BEND")
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c.s_reverse_frames,1)

    def test_s_reverse_keeps_front_and_wall_safety(self):
        self.s_camera_reverse_setup()
        for _ in range(3):
            out=self.tick(d=-1,kind="BEND",f=.10)
            self.assertEqual(out.motor_pwm,0.)
            self.assertEqual(self.c.corner,4)
        for _ in range(4):
            out=self.tick(d=-1,kind="BEND",l=.035,r=.27)
            self.assertEqual(out.motor_pwm,0.)
            self.assertEqual(self.c.corner,4)
        self.assertTrue(self.c.guard_left.active)

    def test_s_reverse_retains_original_sonar_handoff(self):
        self.s_camera_reverse_setup()
        self.c.opening_seen=True
        for _ in range(4):
            out=self.tick(l=.12,r=.735,d=0)
            if self.c.corner==5:
                break
        self.assertEqual(self.c.corner,5)
        self.assertEqual(self.c.source,"ultrasonic")
        self.assertTrue(self.c.opening_seen)
        self.assertLess(self.c.requested,0.)

    def test_s_camera_reverse_not_enabled_at_high_cap(self):
        self.s_camera_reverse_setup(cap=100,uniform=0.)
        for _ in range(5):
            self.tick(d=-1,kind="BEND")
        self.assertEqual(self.c.corner,4)
        self.assertEqual(self.c._turn_dir,1)

    def test_default_legacy(self):
        self.assertFalse(Tuning().validate().priority_control)
        with self.assertRaises(ValueError):
            replace(self.t,turn_initial_frac=.7,turn_full_frac=.5).validate()


if __name__=="__main__":
    unittest.main()
