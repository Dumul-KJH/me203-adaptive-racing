"""Motor-free registration and veto-only safety audit contracts."""
import unittest
from types import SimpleNamespace

from racing.field.segment_start import collect,summarize
from racing.field.hardware import open_fake
from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData
from racing.simulation.segment_safety_audit import veto


def rows(left,right,front=.80):
    out=[]
    for i in range(12):
        for name,value in (("left",left),("front",front),("right",right)):
            out.append(dict(channel=name,status="ok" if value is not None else "timeout",
                            distance_m=value,captured_at_s=1+i*.1))
    return out


class SegmentFieldTests(unittest.TestCase):
    def test_motor_free_fake_collect(self):
        hw=open_fake(dry=True,sensors=("left","front","right"),camera=False,motor=False,max_range_m=1.)
        try:
            self.assertIsNone(hw.car)
            self.assertIsNone(hw.camera)
            data=collect(hw.sonar,hw.clock,6)
            self.assertEqual(len(data),18)
            self.assertEqual(hw.world.duty,0.)
            self.assertFalse(summarize(data,"paired-anchor")["start_authorized"])
        finally:
            hw.close()

    def test_open_wall_not_registered(self):
        report=summarize(rows(None,.16),"exam-open")
        self.assertEqual(report["status"],"open_start_capture_only")
        self.assertFalse(report["map_registered"])
        self.assertFalse(report["actuation_enabled"])

    def test_paired_anchor_requires_two_stable_sides(self):
        self.assertEqual(summarize(rows(.16,.17),"paired-anchor")["status"],"paired_echoes_stable")
        self.assertEqual(summarize(rows(None,.17),"paired-anchor")["status"],"paired_echoes_unstable")
        self.assertEqual(summarize(rows(.04,.17),"exam-open")["status"],"close_return_reposition")

    def setUp(self):
        self.supervisor=SimpleNamespace(
            debug=SimpleNamespace(latched="",stop_reason="",near_wall=0,opening_side=0,
                                  turn_dir=0,b_mode="ANGLED_PAIR",
                                  front_bound_source="ok",front_bound_m=.80),
            sp=SimpleNamespace(front_stop_m=.27),
            p=SimpleNamespace(vehicle=SimpleNamespace(max_steering_rad=.384)),
            _eligible_front=lambda *a: True)
        def s(v):return RangeSample(10.,RangeStatus.OK,v)
        self.sensors=SensorData(s(.16),s(.80),s(.17))
        self.base=ControlCommand(.30,0.)
        self.proposal=ControlCommand(.30,.05)

    def audit(self,base=None,proposal=None,now=10.):
        return veto(self.supervisor,base or self.base,self.sensors,now,proposal or self.proposal)

    def test_supervisor_stop_has_priority(self):
        self.assertEqual(self.audit(base=ControlCommand(0.,0.)),"supervisor_stop")
        self.supervisor.debug.latched="SENSOR_FAULT"
        self.assertEqual(self.audit(),"supervisor_stop")

    def test_reject_speed_increase_and_steering_disagreement(self):
        self.assertEqual(self.audit(proposal=ControlCommand(.31,0.)),"new_speed_not_authorized")
        self.assertEqual(self.audit(proposal=ControlCommand(.30,.12)),"steering_difference")

    def test_range_and_geometry_veto(self):
        self.assertEqual(self.audit(now=10.3),"stale_or_missing")
        self.supervisor.debug.front_bound_m=.30
        self.assertEqual(self.audit(),"front_budget")
        self.supervisor.debug.turn_dir=1
        self.assertEqual(self.audit(),"baseline_geometry")

    def test_pass_is_not_actuation(self):
        self.assertEqual(self.audit(),"shadow_pass_not_motion_authorization")
        self.assertEqual(self.base,ControlCommand(.30,0.))


if __name__=="__main__":
    unittest.main()
