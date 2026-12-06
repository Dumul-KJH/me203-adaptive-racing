"""Hardware-free field entry contract tests."""
import unittest
from racing.field.segment_trial import FieldController
from racing.field.angled_race import AngledSupervisorParams
from racing.field.angled_pace import FastPacePlan
from racing.field.supervisor import SupervisorStop
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData

def echo(t,l=.035,r=.042,f=.8):
    def s(v):
        return RangeSample(t,RangeStatus.OK,v) if v is not None else RangeSample(t,RangeStatus.TIMEOUT)
    return SensorData(s(l),s(f),s(r))

class TrialTests(unittest.TestCase):
    def controller(self,entry_only=True):
        return FieldController(FusionParams(),AngledSupervisorParams(
            front_stop_m=.15,v_max_mps=.60,front_reliable_range_m=1.,front_age_credit_s=.08),
            FastPacePlan(straight_pct=30,corner_pct=25),entry_only)

    def test_narrow_entry_stop_on_open(self):
        c=self.controller()
        self.assertEqual(c.step(echo(1.),1.)[0].motor_pwm,0.)
        self.assertGreater(c.step(echo(1.1),1.1)[0].motor_pwm,0.)
        c.step(echo(1.2,l=None),1.2)
        with self.assertRaisesRegex(SupervisorStop,"entry_open_confirmed"):
            c.step(echo(1.3,l=None),1.3)

    def test_missing_front_never_drives_narrow(self):
        c=self.controller()
        c.step(echo(1.,f=None),1.)
        self.assertEqual(c.step(echo(1.1,f=None),1.1)[0].motor_pwm,0.)

    def test_baseline_switch_is_one_shot(self):
        c=self.controller(False)
        c.step(echo(1.),1.)
        c.step(echo(1.1),1.1)
        c.step(echo(1.2,l=None,r=.17),1.2)
        _,state,_=c.step(echo(1.3,l=None,r=.17),1.3)
        self.assertEqual(state,"BASELINE_RACE")
        self.assertTrue(c.entered)
        self.assertEqual(c.step(echo(1.4,l=.16,r=.17),1.4)[1],"BASELINE_RACE")
