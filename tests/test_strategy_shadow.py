import unittest

from racing.interfaces import ControlCommand,RangeSample,RangeStatus,SensorData,TrackState
from racing.field.strategy_shadow import StrategyShadow
from racing.field.supervisor import SupervisorParams
from racing.simulation.integrated_benchmark import field_hypothesis
from racing.simulation.integrated_racing import StrategyConfig


class Recorder:
    def __init__(self):self.rows=[]
    def event(self,name,detail):self.rows.append((name,detail));return True


def observation(t):
    s=SensorData(RangeSample(t,RangeStatus.OK,.15),
                 RangeSample(t,RangeStatus.OK,.8),
                 RangeSample(t,RangeStatus.OK,.15))
    p=TrackState(t,True,centerline=((.1,0.),(.35,0.),(.55,0.)),confidence=.9)
    return s,p


class StrategyShadowTests(unittest.TestCase):
    def build(self,dry=False):
        self.rec=Recorder()
        return StrategyShadow(field_hypothesis(),SupervisorParams(.2,.3962),self.rec,dry)

    def tick(self,shadow,t):
        s,p=observation(t)
        baseline=ControlCommand(.25,.01)
        self.assertIsNone(shadow.compare(s,p,t,baseline))
        self.assertEqual(baseline,ControlCommand(.25,.01))

    def test_causal_mapping_and_no_returned_command(self):
        shadow=self.build()
        self.tick(shadow,1.)
        shadow.mapped(1.001,25.,.1)
        self.tick(shadow,1.04)
        self.assertEqual(shadow.inner.applied,(1.001,25.,.1))
        self.assertEqual(shadow.summary()["evaluated"],2)
        self.assertEqual(shadow.summary()["actual_policy"],"baseline")
        self.assertFalse(shadow.summary()["usable_for_control"])
        self.assertEqual(self.rec.rows[-1][1]["actual_policy"],"baseline")

    def test_dry_never_integrates_mapped_motion(self):
        shadow=self.build(True)
        self.tick(shadow,1.)
        shadow.mapped(1.001,30.,.3)
        self.tick(shadow,1.04)
        self.assertEqual(shadow.inner.applied,(1.001,0.,0.))

    def test_missing_or_invalid_mapping_disables_only_shadow(self):
        for mapping in (None,(1.001,31.,.1),(1.001,25.,None),(1.1,25.,.1)):
            shadow=self.build()
            self.tick(shadow,1.)
            if mapping:shadow.mapped(*mapping)
            self.tick(shadow,1.04)
            self.assertIsNotNone(shadow.disabled)
            self.assertEqual(shadow.summary()["evaluated"],1)

    def test_all_corners_scope_rejected(self):
        with self.assertRaises(ValueError):
            StrategyShadow(field_hypothesis(),SupervisorParams(.2,.3962),Recorder(),False,
                           StrategyConfig(scope="all_corners"))

    def test_diagnostic_error_does_not_escape(self):
        shadow=self.build()
        def fail(*a,**k):raise RuntimeError("mock logger failure")
        shadow.rec.event=fail
        self.tick(shadow,1.)
        self.assertIsNotNone(shadow.disabled)


if __name__=="__main__":unittest.main()
