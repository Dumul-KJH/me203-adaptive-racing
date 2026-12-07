"""Offline tests for actual local repository, no hardware imports beyond contracts."""
import unittest
from dataclasses import replace
from types import SimpleNamespace as S
from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData
from racing.field.segment_hybrid import HybridControl
from racing.field.supervisor import SupervisorStop

class Inner:
    _steer=0.
class Normal:
    def __init__(self):
        self.inner=Inner();self.sp=S(side_contact_m=.03);self._last_ok={};self.debug=S(b_mode='ANGLED_CORNER',turn_dir=1)
        self.calls=0;self.cmd=ControlCommand(.3,.32)
    def step(self,*args):
        self.calls+=1
        return self.cmd

def sensors(t):
    return SensorData(RangeSample(t-.02,RangeStatus.OK,.21),RangeSample(t-.01,RangeStatus.OK,.85),RangeSample(t,RangeStatus.OK,.13))

class TestIntegration(unittest.TestCase):
    def build(self,reason='localization_recovery_expired'):
        n=Normal(); field=S(normal=n)
        sh=S(field_entry_open=True,field_corner_ready=True,entry_pace=S(last_front=None),filter=S(lost=False),guard=S(latched=''),
             terminal=reason,recovery_since=0.,localization_debug={'localized':False})
        sh.step=lambda *a:S(state='STOP',reason=reason,guarded=ControlCommand(0.,0.))
        return HybridControl(field,sh,S(history_s=.5),.384),n,sh
    def test_first_pair_after_open_does_not_enable_corner_controller(self):
        from racing.field.segment_entry import EntrySync
        h,n,sh=self.build()
        entry=EntrySync(retain_candidate=True)
        sh.field_corner_ready=False
        # Actual EntrySync logic: two initial pairs, two opening observations,
        # then three DISTINCT post-opening pairs. Repeated samples are not votes.
        def z(t,l=.16,r=.17):
            return SensorData(RangeSample(t,RangeStatus.OK,l),
                              RangeSample(t,RangeStatus.OK,.85),
                              RangeSample(t,RangeStatus.OK,r))
        entry.feed(z(1.),1.)
        entry.feed(z(1.1),1.1)
        entry.feed(z(1.2,.44),1.2)
        self.assertEqual(entry.feed(z(1.3,.44),1.3).state,'ENTRY_OPEN')
        def shadow_step(sample,now,*args):
            e=entry.feed(sample,now)
            if e.anchor_candidate:
                sh.field_corner_ready=True
            return S(state=e.state,reason=e.reason,guarded=ControlCommand(.30,.05))
        sh.step=shadow_step
        for sample,t in [(z(1.4),1.4),(z(1.4),1.43),(z(1.5,.44),1.5),
                         (z(1.6),1.6),(z(1.7),1.7),(z(1.8),1.8)]:
            cmd,state,_,_=h.step(sample,t,30.,.05)
            self.assertEqual(cmd.steering_rad,.05)
            self.assertEqual(n.calls,0)
            self.assertFalse(h.normal_started)
        self.assertTrue(sh.field_corner_ready)
        cmd,state,_,_=h.step(z(1.9),1.9,30.,.05)
        self.assertTrue(h.normal_started)
        self.assertEqual(n.calls,1)
        self.assertEqual(cmd,n.cmd)

    def test_localization_expiry_continues_and_retries_map(self):
        h,n,sh=self.build();cmd,state,why,_=h.step(sensors(1.),1.,50.,.15)
        self.assertEqual(cmd,n.cmd);self.assertEqual(state,'SONAR_RACE')
        self.assertIsNone(sh.terminal);self.assertFalse(h.shadow_disabled)
        self.assertEqual(n.sp.side_contact_m,.05);self.assertEqual(n._history,[(1.,50.)])
        h.step(sensors(1.03),1.03,30.,.32);self.assertEqual(n.calls,2)
    def test_hard_contact_is_not_bypassed(self):
        h,n,sh=self.build('side_contact_right')
        with self.assertRaises(SupervisorStop):h.step(sensors(1.),1.,50.,.15)
    def test_map_lost_disables_only_map_and_keeps_sonar(self):
        h,n,sh=self.build('localization_lost');sh.filter.lost=True
        self.assertEqual(h.step(sensors(1.),1.,50.,.15)[0],n.cmd)
        self.assertTrue(h.shadow_disabled)
        self.assertEqual(h.step(sensors(1.03),1.03,30.,.32)[0],n.cmd)
    def test_baseline_zero_remains_zero(self):
        h,n,sh=self.build();n.cmd=ControlCommand(0.,.3)
        self.assertEqual(h.step(sensors(1.),1.,50.,.15)[0].motor_pwm,0.)

if __name__=='__main__':unittest.main()
