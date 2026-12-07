"""D1 changes are opt-in; tests never open hardware."""
import unittest
from dataclasses import replace
from types import SimpleNamespace as S
from racing.field.angled_pace import SegmentFastPacePlan, PacedSupervisor
from racing.interfaces import RangeSample,RangeStatus,SensorData,ControlCommand
from racing.field.segment_hybrid import limit_hybrid_pace

class D1Tests(unittest.TestCase):
    def test_sequential_front_age_reduces_cap_without_new_echo(self):
        def run(enabled):
            p=SegmentFastPacePlan(straight_pct=100,corner_pct=80,age_prediction=enabled)
            sup=S(pace=p,_segment_front_sample=None,_segment_front_slope=0.)
            def z(t,d):
                a=RangeSample(t,RangeStatus.OK,.17)
                return SensorData(a,RangeSample(t,RangeStatus.OK,d),a)
            PacedSupervisor._segment_front_approach(sup,z(1.,.95),1.)
            fresh=PacedSupervisor._segment_front_approach(sup,z(1.096,.80),1.096)
            held=PacedSupervisor._segment_front_approach(sup,z(1.096,.80),1.160)
            return fresh,held
        self.assertEqual(*run(0))
        fresh,held=run(1)
        self.assertLess(held,fresh)
    def test_no_age_prediction_from_timeout(self):
        p=SegmentFastPacePlan(age_prediction=1)
        sup=S(pace=p,_segment_front_sample=None,_segment_front_slope=-2.)
        q=RangeSample(1.,RangeStatus.TIMEOUT)
        self.assertIsNone(PacedSupervisor._segment_front_approach(sup,SensorData(q,q,q),1.))
    def test_stop_and_braking_bypass_acceleration_ramp(self):
        for target in (0.,.25):
            c,_,_=limit_hybrid_pace(ControlCommand(target,.2),100.,.032,1.,{},None,None,150.)
            self.assertEqual(c.motor_pwm,target)
        c,_,_=limit_hybrid_pace(ControlCommand(1.,.2),50.,.032,1.,{},None,None,150.)
        self.assertAlmostEqual(c.motor_pwm,.548)
    def test_invalid_parameters(self):
        p=SegmentFastPacePlan()
        for kwargs in ({'arc_relief':.3},{'approach_horizon_s':float('nan')},{'age_prediction':2}):
            with self.assertRaises(ValueError): replace(p,**kwargs)
