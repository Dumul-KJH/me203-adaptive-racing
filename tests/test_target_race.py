import json
import unittest
from pathlib import Path
from racing.field.target_race import DutyCurve, TargetRace, planned_speed
from racing.field.supervisor import SupervisedController, SupervisorParams
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState
from racing.field.profiles import resolve

ROWS=[dict(duty_pct=30,speed_mps=.317,coast_stop_m=.037),
      dict(duty_pct=80,speed_mps=1.7,coast_stop_m=.15)]


def tick(c,t,l=.16,f=.85,r=.15,cam=0.,k=0.,distance=1.2,confidence=.4):
    def s(v):
        return RangeSample(t,RangeStatus.OK,v) if v is not None else RangeSample(t,RangeStatus.TIMEOUT)
    track=TrackState(t) if cam is None else TrackState(t,True,centerline=((.3,cam/2),(.45,cam)),
        confidence=confidence,curvature_inv_m=k,corner_distance_m=distance)
    out=c.step(SensorData(s(l),s(f),s(r)),track,t)
    c.inner.mapped(t,out.motor_pwm*100,out.steering_rad)
    return out


class TargetTest(unittest.TestCase):
    def setUp(self):
        self.inner=TargetRace(FusionParams(),ROWS,80)
        self.c=SupervisedController(self.inner,SupervisorParams(.20,2.125,1.0))
        for t in (1.,1.1,1.2):tick(self.c,t)

    def test_curve(self):
        c=DutyCurve(ROWS,80)
        self.assertAlmostEqual(c.speed(80),1.7)
        self.assertAlmostEqual(c.command(1.7),.8)
        self.assertAlmostEqual(c.command(c.speed(55)),.55)
        self.assertEqual(c.command(10),.8)
        with self.assertRaises(ValueError):DutyCurve(ROWS,90)
        with self.assertRaises(ValueError):DutyCurve([ROWS[0],dict(duty_pct=80,speed_mps=.2,coast_stop_m=.1)],80)
        self.assertLess(planned_speed(3,None),planned_speed(0,1.2))

    def test_high_output_only_with_fresh_corridor(self):
        for t in (1.3,1.4,1.5,1.6,1.7):tick(self.c,t)
        self.assertEqual(self.inner.debug.mode,'TARGET_STRAIGHT')
        self.assertGreater(self.inner.debug.target_pwm,.40)
        tick(self.c,1.8,cam=None)
        self.assertLessEqual(self.inner.debug.target_pwm,.30)
        self.assertEqual(tick(self.c,1.9,f=.18).motor_pwm,0.)
        self.assertEqual(tick(self.c,2.,l=.025).motor_pwm,0.)

    def test_no_high_output_on_side_opening(self):
        for t in (1.3,1.4,1.5):tick(self.c,t,l=.72,cam=0.)
        self.assertLessEqual(self.inner.debug.target_pwm,.30)

    def test_c6_not_released_by_three_parallel_samples(self):
        tick(self.c,1.3,.16,.85,.72,cam=None)
        tick(self.c,1.4,.16,.85,.72,cam=None)
        tick(self.c,1.5,cam=None)
        tick(self.c,1.6,.72,.85,.10,cam=None)
        self.assertIsNotNone(self.inner._c6_since)
        for t in (1.7,1.8,1.9):tick(self.c,t,cam=None)
        self.assertIsNotNone(self.inner._c6_since)
        self.assertLess(self.inner._yaw,.9)

    def test_profile_blocks_missing_high_measurement(self):
        data=json.loads(Path('tests/fixtures/field_measurements_fake.json').read_text())
        bad=resolve(data,'target-80')
        self.assertTrue(any('exact cap' in b for b in bad.blockers))
        data['motor']['speed_table']=[dict(ROWS[0]),dict(ROWS[1])]
        good=resolve(data,'target-80')
        self.assertEqual(good.hw.max_duty,80.)
        self.assertGreater(good.supervisor.front_stop_m,.20)
        self.assertEqual(resolve(data,'slow-08').hw.max_duty,30.)
