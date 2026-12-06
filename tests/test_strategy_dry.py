import json
import unittest
from types import SimpleNamespace
from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
from racing.field.strategy_dry import DryEvaluator,collect,dry_pass
from racing.field.supervisor import SupervisorParams
from racing.simulation.integrated_benchmark import field_hypothesis


def inputs(t,front=.8):
    return SensorData(RangeSample(t,RangeStatus.OK,.15),RangeSample(t,RangeStatus.OK,front),
                      RangeSample(t,RangeStatus.OK,.15)),TrackState(t,True,centerline=((.1,0.),(.3,0.),(.55,0.)),confidence=.9)


class ShadowTests(unittest.TestCase):
    def test_stationary_never_credits_proposals_as_motion(self):
        ev=DryEvaluator(field_hypothesis(),SupervisorParams(.2,.3962))
        for i in range(1,30):
            t=i*.04;s,p=inputs(t)
            r=ev.step(s,p,t)
            self.assertFalse(r["actuator_opened"])
            self.assertEqual(r["actual_motor_duty_pct"],0.)
            self.assertFalse(r["strategy"]["post_s_candidate"])
        self.assertGreater(r["integrated"]["motor_pwm"],0.)
        self.assertEqual(ev.inner.applied[1:],(0.,0.))

    def test_existing_supervisor_stop_kept(self):
        ev=DryEvaluator(field_hypothesis(),SupervisorParams(.2,.3962))
        s,p=inputs(1.,.1)
        r=ev.step(s,p,1.)
        self.assertEqual(r["integrated"]["motor_pwm"],0.)
        self.assertEqual(r["baseline"]["motor_pwm"],0.)

    def test_dry_result_checks_quality_and_never_implies_drive(self):
        end=dict(reason="completed",terminals={},camera=dict(thread_finished=True,error=None),
                 diagnostics=dict(steps=100,camera_usable_rate=.98,compute_ms_p95=3.,
                                  loop_ms_p95=35.,rows_dropped=0,steering_difference_ticks=0))
        self.assertTrue(dry_pass(end))
        for key,value in (("camera_usable_rate",.5),("compute_ms_p95",51),("loop_ms_p95",251),
                          ("rows_dropped",1),("steering_difference_ticks",1),("steps",0)):
            d=dict(end["diagnostics"]);d[key]=value
            self.assertFalse(dry_pass(dict(end,diagnostics=d)))

    def test_reject_any_motor_object(self):
        with self.assertRaises(ValueError):
            collect(SimpleNamespace(car=object()),None,None,None,1.)

    def test_collect_logs_comparison_without_motor(self):
        class Clock:
            t=10.
            def __call__(self):return self.t
        clock=Clock()
        class Sonar:
            def read(self,name):
                clock.t+=.04
                return RangeSample(clock.t,RangeStatus.OK,.8 if name=="front" else .15)
        class Rec:
            rows=[]
            def log(self,stream,**row):self.rows.append((stream,row))
        rec=Rec()
        ev=DryEvaluator(field_hypothesis(),SupervisorParams(.2,.3962))
        n=collect(SimpleNamespace(car=None,clock=clock,sonar=Sonar()),rec,ev,
                  lambda t,s:inputs(t)[1],.4)
        self.assertGreater(n,0)
        self.assertEqual(len(rec.rows),n)
        for stream,row in rec.rows:
            self.assertEqual(stream,"control")
            r=json.loads(row["detail"])
            self.assertEqual(r["actual_motor_duty_pct"],0)
            self.assertIn("baseline",r)


if __name__=="__main__":unittest.main()
