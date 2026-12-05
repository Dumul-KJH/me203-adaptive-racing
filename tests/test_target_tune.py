import tempfile
import unittest
import json
from pathlib import Path
from dataclasses import replace
from racing.field.target_tune import Tuning, TunedTargetRace, prepare, load_tuning, corner_flow_limit, ExitRecovery, SideEchoCheck, transition_allowed, post_s_preview, recenter_geometry, direct_straight_geometry, DirectStraightEvidence, preview_turn_direction, open_path_geometry
from racing.fusion.params import FusionParams
from racing.field.supervisor import SupervisedController, SupervisorParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState

ROWS=[dict(duty_pct=80,speed_mps=1.1,coast_stop_m=.20),
      dict(duty_pct=100,speed_mps=1.45,coast_stop_m=.25)]


class TuneTests(unittest.TestCase):
    def test_camera_lead_command(self):
        from racing.field.camera_fusion import camera_lead_command
        v=TrackState(1.,True,centerline=((.2,0.),(.35,.04),(.5,.1)),
                     curvature_inv_m=1.4,corner_distance_m=.4,confidence=.8)
        args=dict(track=v,left=.16,right=.15,front=.8,angle=.16,steer=.03,
                  us_steer=.03,normal=True,stop=.335,entry=.9,max_steer=.384)
        mode,angle=camera_lead_command(**args)
        self.assertEqual(mode,"left")
        self.assertGreater(angle,.03)
        for change in (dict(front=.4),dict(right=.07),dict(normal=False),
                       dict(track=replace(v,confidence=.4)),dict(steer=-.15),
                       dict(track=replace(v,curvature_inv_m=-1.4))):
            self.assertIsNone(camera_lead_command(**dict(args,**change)))
        w=replace(v,left_boundary=((.2,.18),(.6,.18)),
                  right_boundary=((.2,-.12),(.6,-.12)),
                  centerline=((.2,.03),(.4,.03),(.6,.03)),
                  heading_error_rad=0.,lateral_error_m=.03,
                  curvature_inv_m=0.,corner_distance_m=None)
        self.assertEqual(camera_lead_command(**dict(args,track=w,left=.18,right=.12))[0],"straight")
        self.assertIsNone(camera_lead_command(**dict(args,track=replace(w,lateral_error_m=-.2))))
        with self.assertRaises(ValueError):
            replace(Tuning(),camera_sonar_fusion=1).validate()

    def test_predictive_turn_and_open_path(self):
        v=TrackState(1.,True,centerline=((.2,0),(.35,.04),(.5,.10)),
                     curvature_inv_m=1.4,corner_distance_m=.4,confidence=.8)
        args=dict(track=v,left=.16,right=.15,front=.8,angle=.16,steer=.03,
                  normal=True,stop=.335,entry=.9)
        self.assertEqual(preview_turn_direction(**args),1)
        self.assertEqual(preview_turn_direction(**dict(args,track=replace(v,curvature_inv_m=-1.4),
                         angle=-.16,steer=-.03,left=.15,right=.16)),-1)
        for change in (dict(front=.40),dict(right=.09),dict(normal=False),
                       dict(left=.13,right=.17),dict(steer=-.12),
                       dict(track=replace(v,corner_distance_m=.8)),
                       dict(track=replace(v,curvature_inv_m=-1.4))):
            self.assertEqual(preview_turn_direction(**dict(args,**change)),0)
        w=replace(v,centerline=((.2,.03),(.35,.03),(.5,.04)),
                  curvature_inv_m=.3,corner_distance_m=.7)
        g=dict(track=w,left=.18,right=.12,angle=.09,steer=.12,
               previous_steer=.10,normal=True)
        self.assertTrue(open_path_geometry(**g))
        for change in (dict(right=.08),dict(previous_steer=.3),
                       dict(track=replace(w,corner_distance_m=.35)),
                       dict(track=replace(w,curvature_inv_m=1.2)),
                       dict(track=replace(w,centerline=((.2,0),(.35,.1),(.5,.2))))):
            self.assertFalse(open_path_geometry(**dict(g,**change)))
        with self.assertRaises(ValueError):
            replace(Tuning(),predictive_corner=1).validate()

    def test_direct_straight_geometry_and_fresh_frames(self):
        v=TrackState(1.,True,left_boundary=((.3,.18),(.6,.18)),
                     right_boundary=((.3,-.12),(.6,-.12)),
                     centerline=((.3,.03),(.6,.03)),heading_error_rad=0.,
                     curvature_inv_m=0.,confidence=.8)
        args=dict(track=v,left=.185,right=.115,angle=.10,steer=.12,
                  previous_steer=.10,normal=True)
        self.assertTrue(direct_straight_geometry(**args))
        for change in (dict(track=replace(v,left_boundary=())),
                       dict(track=replace(v,curvature_inv_m=None)),
                       dict(track=replace(v,corner_distance_m=.35)),
                       dict(track=replace(v,heading_error_rad=.25)),
                       dict(right=.08),dict(previous_steer=.25),
                       dict(normal=False),dict(left=None)):
            self.assertFalse(direct_straight_geometry(**dict(args,**change)))
        e=DirectStraightEvidence()
        self.assertFalse(e.observe(True,1.))
        self.assertFalse(e.observe(True,1.))
        self.assertTrue(e.observe(True,1.04))
        self.assertFalse(e.observe(False,1.04))
        self.assertFalse(e.observe(True,1.04))
        self.assertFalse(e.observe(True,1.01))
        with self.assertRaises(ValueError):
            replace(Tuning(),direct_straight=1).validate()

    def test_direct_straight_ignores_old_cooldown_not_stop(self):
        c=TunedTargetRace(FusionParams(),ROWS,100,
                          replace(Tuning(),straight_pct=100,direct_straight=True))
        sup=SupervisedController(c,SupervisorParams(.20,1.5,1.0))
        def tick(now,front=.9,valid=True,left=.185,right=.115):
            def s(x):return RangeSample(now,RangeStatus.OK,x)
            v=TrackState(now,True,left_boundary=((.3,.18),(.6,.18)),
                         right_boundary=((.3,-.12),(.6,-.12)),
                         centerline=((.3,.03),(.6,.03)),heading_error_rad=0.,
                         curvature_inv_m=0.,confidence=.8) if valid else TrackState(now)
            return sup.step(SensorData(s(left),s(front),s(right)),v,now)
        for i in range(10):tick(1+i*.1)
        c._slow_until=3.
        tick(2.)
        self.assertEqual(c.debug.mode,"TARGET_DIRECT_STRAIGHT")
        self.assertAlmostEqual(c.debug.target_pwm,1.)
        tick(2.1,valid=False)
        self.assertLessEqual(c.debug.target_pwm,.30)
        self.assertEqual(tick(2.2,front=.1).motor_pwm,0.)
        self.assertEqual(tick(2.3,right=.02).motor_pwm,0.)

    def test_c6_recenter_pace(self):
        self.assertEqual(Tuning().c6_recenter_pct,30)
        tune=replace(Tuning(),exit_pct=60,c6_recenter_pct=45)
        self.assertEqual(tune.validate(),tune)
        for change in (dict(c6_recenter_pct=51),dict(c6_recenter_pct=25),
                       dict(exit_pct=40),dict(approach_pct=40)):
            with self.assertRaises(ValueError):
                replace(tune,**change).validate()
        self.assertLess(corner_flow_limit(.105,45,.08),45)
        self.assertEqual(corner_flow_limit(.13,45,.08),45)

    def test_post_s_preview_geometry(self):
        args=dict(left=.176,right=.128,front=.81,stop=.616,entry=.90,
                  angle=.18,distance=.45,confidence=.8,left_frames=2,
                  normal=True,in_scope=True,candidate=0,turn=0,c6_active=False)
        self.assertTrue(post_s_preview(**args))
        for change in (dict(front=.64),dict(left_frames=1),dict(in_scope=False),
                       dict(right=.08),dict(angle=-.18),dict(candidate=-1),
                       dict(turn=1),dict(c6_active=True),dict(distance=None),
                       dict(confidence=.3),dict(normal=False)):
            self.assertFalse(post_s_preview(**dict(args,**change)))

    def test_recenter_geometry(self):
        args=dict(left=.195,right=.115,angle=.10,steer=.20,curvature=.5,
                  distance=.6,heading=.1,normal=True,confidence=.8)
        self.assertTrue(recenter_geometry(**args))
        for change in (dict(right=.075),dict(angle=.3),dict(steer=.3),
                       dict(distance=.25),dict(curvature=2.0),dict(normal=False),
                       dict(confidence=.3),dict(heading=.3),dict(left=None)):
            self.assertFalse(recenter_geometry(**dict(args,**change)))
        with self.assertRaises(ValueError):
            replace(Tuning(),preview_recenter=1).validate()

    def test_front_pace_margin_validation(self):
        self.assertEqual(Tuning().front_pace_margin_m,.15)
        self.assertEqual(Tuning().front_flow_margin_m,.10)
        tuned=replace(Tuning(),front_pace_margin_m=.10,front_flow_margin_m=.075)
        self.assertEqual(tuned.validate(),tuned)
        for change in (dict(front_pace_margin_m=.05),
                       dict(front_flow_margin_m=.04),
                       dict(front_pace_margin_m=.10,front_flow_margin_m=.12)):
            with self.assertRaises(ValueError):
                replace(Tuning(),**change).validate()

    def test_transition_geometry(self):
        args=dict(direction=1,left=.21,right=.11,angle=.13,steer=.18,
                  curvature=1.1,distance=.45,normal=True,max_sum=.33,
                  near_wall=0,front_clear=True,confidence=.8)
        self.assertTrue(transition_allowed(**args))
        self.assertTrue(transition_allowed(**dict(args,direction=-1,left=.11,
                                                   right=.21,angle=-.13,steer=-.18)))
        for change in (dict(right=.08),dict(near_wall=-1),dict(front_clear=False),
                       dict(angle=-.15),dict(steer=-.15),dict(distance=.20),
                       dict(curvature=None),dict(confidence=.3),dict(left=None),
                       dict(direction=0),dict(normal=False,max_sum=.25)):
            self.assertFalse(transition_allowed(**dict(args,**change)))
        with self.assertRaises(ValueError):
            replace(Tuning(),transition_pct=56).validate()

    def test_side_echo_confirmation(self):
        f=SideEchoCheck()
        def sample(t,d):
            return RangeSample(t,RangeStatus.OK,d)
        normal=sample(1.,.142)
        short=sample(1.096,.0747)
        self.assertEqual(f.update(normal,1.003),(normal,False))
        self.assertEqual(f.update(short,1.1),(normal,True))
        self.assertEqual(f.update(short,1.13),(normal,True))
        recovered=sample(1.192,.1423)
        self.assertEqual(f.update(recovered,1.196),(recovered,False))
        short2=sample(1.288,.075)
        self.assertEqual(f.update(short2,1.292),(recovered,True))
        confirmed=sample(1.384,.070)
        self.assertEqual(f.update(confirmed,1.388),(confirmed,False))
        f=SideEchoCheck()
        f.update(normal,1.003)
        contact=sample(1.096,.02)
        self.assertEqual(f.update(contact,1.1),(contact,False))

    def test_exit_recovery_requires_new_improving_pairs(self):
        e=ExitRecovery()
        self.assertFalse(e.observe(1.,1,.27,.08,(1.,1.),False,1.8))
        self.assertFalse(e.observe(1.1,0,.20,.10,(1.1,1.1),True,1.8))
        self.assertFalse(e.observe(1.12,0,.20,.10,(1.1,1.1),True,1.8))
        self.assertTrue(e.observe(1.2,0,.18,.12,(1.2,1.2),True,1.8))
        self.assertFalse(e.observe(1.3,0,.20,.10,(1.3,1.3),True,1.8))
        self.assertFalse(e.observe(1.4,0,.18,.12,(1.4,1.4),False,1.8))
        self.assertFalse(e.observe(1.5,0,.18,.12,(1.5,1.5),True,1.8))
        self.assertFalse(e.observe(3.,0,.16,.14,(3.,3.),True,1.8))

    def test_exit_mirror_and_stale_pair(self):
        e=ExitRecovery()
        e.observe(1.,-1,.08,.27,(1.,1.),False,1.8)
        e.observe(1.1,0,.10,.20,(1.1,1.1),True,1.8)
        self.assertTrue(e.observe(1.2,0,.12,.18,(1.2,1.2),True,1.8))
        self.assertFalse(e.observe(1.3,0,.13,.17,(1.1,1.3),True,1.8))
        self.assertFalse(e.observe(1.4,0,.14,.16,(1.4,1.4),True,1.8))

    def test_corner_flow_clearance(self):
        self.assertAlmostEqual(corner_flow_limit(.08,60,.08),30)
        self.assertGreater(corner_flow_limit(.11,60,.08),30)
        self.assertLess(corner_flow_limit(.11,60,.08),60)
        self.assertEqual(corner_flow_limit(.13,60,.08),60)
        self.assertEqual(corner_flow_limit(.2,45,.08),45)
        with self.assertRaises(ValueError):
            replace(Tuning(),corner_flow_pct=56).validate()

    def test_invalid(self):
        for t in (replace(Tuning(),straight_pct=101),
                  replace(Tuning(),straight_pairs=1),replace(Tuning(),entry_diff_m=float("nan")),
                  replace(Tuning(),approach_pct=60)):
            with self.assertRaises(ValueError):t.validate()

    def test_prepare_keeps_original_and_does_not_claim_measured(self):
        with tempfile.TemporaryDirectory() as d:
            b,p,t=[Path(d)/n for n in ("base.json","pilot.json","tune.json")]
            b.write_text(json.dumps({"schema":"me203-field-measurements/1",
                "motor":{"speed_table":[{"duty_pct":30}]},
                "checks":{"stop_distance_measured":True}}))
            old=b.read_bytes()
            prepare(b,p,t)
            data=json.loads(p.read_text())
            self.assertEqual(b.read_bytes(),old)
            self.assertFalse(data["checks"]["stop_distance_measured"])
            self.assertEqual(data["target_pilot"]["previous_speed_table"],[{"duty_pct":30}])
            self.assertEqual(load_tuning(t),Tuning())
            p.write_text("keep")
            prepare(b,p,t)
            self.assertEqual(p.read_text(),"keep")

    def test_straight_and_loss(self):
        c=TunedTargetRace(FusionParams(),ROWS,80,Tuning())
        sup=SupervisedController(c,SupervisorParams(.20,1.5,1.0))
        def tick(now,front=.9,valid=True,left=.15,right=.15,distance=.9):
            def s(x):return RangeSample(now,RangeStatus.OK,x)
            track=TrackState(now,True,centerline=((.3,0),(.55,0)),confidence=.8,
                             curvature_inv_m=0.,corner_distance_m=distance) if valid else TrackState(now)
            return sup.step(SensorData(s(left),s(front),s(right)),track,now)
        for i in range(10):tick(1+i*.1)
        self.assertEqual(c.debug.mode,"TARGET_STRAIGHT")
        self.assertAlmostEqual(c.debug.target_pwm,.8)
        # A small camera distance fluctuation does not immediately drop
        # from 80 to 25; persistence expires without fresh strong evidence.
        tick(2.,distance=.50)
        self.assertEqual(c.debug.mode,"TARGET_STRAIGHT")
        tick(2.1,distance=.50)
        self.assertEqual(c.debug.mode,"TARGET_CRUISE")
        self.assertAlmostEqual(c.debug.target_pwm,.40)
        tick(2.2,valid=False)
        self.assertLessEqual(c.debug.target_pwm,.30)
        self.assertEqual(tick(2.3,front=.1).motor_pwm,0)
        self.assertEqual(tick(2.4,left=.02).motor_pwm,0)


if __name__=="__main__":
    unittest.main()
