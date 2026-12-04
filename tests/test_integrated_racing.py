import json
import unittest

from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, TrackState
from racing.fusion.controller import StepDebug
from racing.simulation.integrated_racing import IntegratedFusion, StrategyConfig
from racing.simulation.integrated_benchmark import benchmark, field_hypothesis


class Stub:
    """Explicit synthetic base outputs for policy tests, not actual perception."""
    def reset(self):
        self.debug=StepDebug(camera_ok=True)
        self.angle=.18
        self.motor=.25
        self.near=0
        self.camera=True

    def step(self,sensors,track,now):
        self.debug=StepDebug(camera_ok=self.camera,camera_steer=self.angle,near_wall=self.near)
        return ControlCommand(self.motor,self.angle)


class IntegratedTests(unittest.TestCase):
    def setUp(self):
        self.c=IntegratedFusion(field_hypothesis(),StrategyConfig(scope="all_corners"))
        self.c.base=Stub()
        self.c.reset()

    def tick(self,t,angle=.18,front=.5,left=.16,right=.15,near=0,motor=.25,camera=True,stamp=None):
        stamp=t if stamp is None else stamp
        def reading(v):
            return RangeSample(stamp,RangeStatus.OK,v)
        s=SensorData(reading(left),reading(front),reading(right))
        track=TrackState(t,True,centerline=((.1,0.),(.3,.05)),confidence=.9)
        self.c.base.angle=angle;self.c.base.motor=motor
        self.c.base.near=near;self.c.base.camera=camera
        self.c.observe_raw(s,t)
        cmd=self.c.step(s,track,t)
        self.c.record_applied(t,cmd.motor_pwm*100,cmd.steering_rad)
        return cmd

    def commit(self):
        self.tick(0.)
        self.tick(.1)
        self.assertEqual(self.c.direction,1)

    def test_no_motor_added_and_camera_loss(self):
        self.commit()
        self.assertEqual(self.tick(.2,motor=0).motor_pwm,0)
        self.assertEqual(self.tick(.3,camera=False).motor_pwm,0)

    def test_commit_holds_then_stops_on_conflict(self):
        self.commit()
        self.assertGreater(self.tick(.2,angle=-.2).steering_rad,0)
        self.assertGreater(self.tick(.3,angle=-.2).steering_rad,0)
        self.assertEqual(self.tick(.4,angle=-.2).motor_pwm,0)

    def test_inside_wall_takes_priority(self):
        self.commit()
        self.assertEqual(self.tick(.2,near=1).motor_pwm,0)

    def test_exit_distinct_samples(self):
        self.commit()
        self.c.turn_yaw=.6
        self.tick(.2,angle=0.,front=.8)
        self.tick(.25,angle=0.,front=.8,stamp=.2)
        self.assertEqual(self.c.direction,1)
        self.tick(.3,angle=0.,front=.8)
        self.assertEqual(self.c.direction,0)

    def test_hold_expires(self):
        self.commit()
        self.tick(4.2)
        self.assertEqual(self.c.state,"hold_expired")
        self.assertEqual(self.tick(4.3).motor_pwm,0)

    def test_invalid_parameters_and_offline_only(self):
        with self.assertRaises(ValueError):
            StrategyConfig(right_bias_m=.20)
        with self.assertRaises(ValueError):
            IntegratedFusion(field_hypothesis(),execution="live")

    def test_default_preserves_normal_and_s_turns(self):
        self.c.cfg=StrategyConfig()
        for i,angle in enumerate((.20,.20,.20,-.20,-.20,-.20,0.)):
            cmd=self.tick(i*.1,angle=angle)
            self.assertEqual(cmd,ControlCommand(.25,angle))
            self.assertEqual(self.c.direction,0)

    def test_default_intervenes_only_after_landmark(self):
        self.c.cfg=StrategyConfig()
        # Inject a hypothesis for policy-only test; no physical S confirmation.
        self.c.landmark.state="post_s_candidate"
        self.c.landmark.candidate_at=0.
        for i in range(6):
            self.tick(i*.1,front=.8,angle=0.)
        for i in range(6,10):
            self.tick(i*.1,front=.5,angle=.18)
        self.assertEqual(self.c.direction,1)
        self.assertEqual(self.c.used_landmark,0.)

    def test_stops_reset_pending_confirmation(self):
        self.tick(0.)
        self.tick(.1,camera=False)
        self.tick(.2)
        self.assertEqual(self.c.direction,0)
        self.tick(.3)
        self.assertEqual(self.c.direction,1)

    def test_invalid_scope(self):
        with self.assertRaises(ValueError):
            StrategyConfig(scope="unknown")

    def test_simulation_comparison_reports_outcomes(self):
        # No false assertion of completion: print the actual measured result.
        for case in ("nominal","reassembled","delayed","dropout"):
            for mode in ("baseline","integrated"):
                r=benchmark(case,mode,duration=12.)
                print("INTEGRATED_BENCHMARK "+json.dumps(r,allow_nan=False),flush=True)
                self.assertFalse(r["usable_for_control"])
                self.assertTrue(r["geometry_camera_surrogate"])
                self.assertGreaterEqual(r["minimum_model_wall_clearance_m"],0.)
                self.assertLessEqual(r["laps_completed"],3)


if __name__=="__main__":unittest.main()
