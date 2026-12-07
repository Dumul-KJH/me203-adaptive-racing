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

    def test_recorded_false_right_cue_before_c1(self):
        from racing.field.angled_race import AngledController,AngledCalibration
        from racing.fusion.params import FusionParams
        from racing.interfaces import TrackState
        inner=AngledController(FusionParams(),calibration=AngledCalibration(first_left_only=True))
        for at,l,r,f in [(1.,.194561,.686511,.879888),
                         (1.096,.159557,.692850,.858638)]:
            z=SensorData(RangeSample(at,RangeStatus.OK,l),
                         RangeSample(at,RangeStatus.OK,f),
                         RangeSample(at,RangeStatus.OK,r))
            cmd=inner.step(z,TrackState(at),at)
        self.assertEqual(inner.debug.turn_dir,0)
        # A close wall still commands avoidance rather than ignoring it.
        at=1.192
        z=SensorData(RangeSample(at,RangeStatus.OK,.07),RangeSample(at,RangeStatus.OK,.85),RangeSample(at,RangeStatus.OK,.62))
        inner.step(z,TrackState(at),at)
        self.assertEqual(inner.debug.near_wall,1)
        self.assertEqual(inner.debug.turn_dir,0)

    def test_recorded_c6_near_inner_return_is_not_opposite_turn(self):
        from racing.field.angled_race import AngledController,AngledCalibration
        from racing.fusion.params import FusionParams
        from racing.interfaces import TrackState
        inner=AngledController(FusionParams(),calibration=AngledCalibration(first_left_only=True))
        inner._first_left_complete=True
        inner._turn_dir=1
        inner._turn_started=.1
        inner._turn_seen=.95
        inner._steer=.38
        inner._open_count['right']=3
        inner._stamps['right']=.95
        z=SensorData(RangeSample(1.,RangeStatus.OK,.050408),
                     RangeSample(1.,RangeStatus.OK,.963630),
                     RangeSample(1.,RangeStatus.OK,.336990))
        inner.step(z,TrackState(1.),1.)
        self.assertNotEqual(inner.debug.turn_dir,-1)
        self.assertEqual(inner.debug.near_wall,1)

    def test_recorded_front_timeout_waits_for_real_clearance(self):
        h,n,sh=self.build('localization_lost')
        n._last_ok['front']=RangeSample(.65,RangeStatus.OK,.529350)
        def sensor(at,f):
            return SensorData(RangeSample(at,RangeStatus.OK,.161187),
                RangeSample(at,RangeStatus.TIMEOUT) if f is None else RangeSample(at,RangeStatus.OK,f),
                RangeSample(at,RangeStatus.OK,.170784))
        def normal_step(z,*args):
            if z.front.status==RangeStatus.TIMEOUT:
                raise SupervisorStop('FRONT_CLEARANCE')
            return ControlCommand(.3,0.)
        n.step=normal_step
        n._eligible_front=lambda *args:True
        cmd,*_=h.step(sensor(1.,None),1.,30.,0.)
        self.assertEqual(cmd.motor_pwm,0.)
        for at,f in [(1.1,None),(1.2,.85),(1.3,.84),(1.4,.84)]:
            cmd,*_=h.step(sensor(at,f),at,0.,0.)
            self.assertEqual(cmd.motor_pwm,0.)
        cmd,*_=h.step(sensor(1.51,.84),1.51,0.,0.)
        self.assertEqual(cmd.motor_pwm,.25)

    def test_h_fast_04_intermittent_real_front_recovery(self):
        h,n,sh=self.build('localization_lost')
        n._last_ok['front']=RangeSample(.65,RangeStatus.OK,.856)
        n._eligible_front=lambda *args: True
        def z(t,f):
            return SensorData(RangeSample(t,RangeStatus.OK,.172),
                RangeSample(t,RangeStatus.TIMEOUT) if f is None else RangeSample(t,RangeStatus.OK,f),
                RangeSample(t,RangeStatus.OK,.160))
        def step(sample,*args):
            if sample.front.status==RangeStatus.TIMEOUT:
                raise SupervisorStop('FRONT_CLEARANCE')
            return ControlCommand(.3,0.)
        n.step=step
        for t,f in [(1.,None),(1.1,.980),(1.2,.755),(1.3,None),(1.4,None)]:
            cmd,*_=h.step(z(t,f),t,0.,0.)
            self.assertEqual(cmd.motor_pwm,0.)
        cmd,*_=h.step(z(1.51,.906),1.51,0.,0.)
        self.assertEqual(cmd.motor_pwm,.25)
        self.assertIsNone(h.front_wait)

    def test_h_fast_04_timeout_alone_never_restarts(self):
        h,n,sh=self.build('localization_lost')
        n._last_ok['front']=RangeSample(.65,RangeStatus.OK,.856)
        n._eligible_front=lambda *args: True
        def step(sample,*args):
            if sample.front.status==RangeStatus.TIMEOUT:
                raise SupervisorStop('FRONT_CLEARANCE')
            return ControlCommand(.3,0.)
        n.step=step
        for t in (1.,1.1,1.2,1.3,1.4,1.5,1.6):
            z=SensorData(RangeSample(t,RangeStatus.OK,.172),
                         RangeSample(t,RangeStatus.TIMEOUT),
                         RangeSample(t,RangeStatus.OK,.160))
            cmd,*_=h.step(z,t,0.,0.)
            self.assertEqual(cmd.motor_pwm,0.)

    def test_h_fast_04_map_lost_boost_cap_preserves_stop_and_steer(self):
        from racing.field.segment_hybrid import limit_without_map
        b=ControlCommand(.8,.04)
        out=limit_without_map(b,sensors(1.),1.,S(),False,80.)
        self.assertEqual(out.motor_pwm,.60)
        self.assertEqual(out.steering_rad,b.steering_rad)
        self.assertEqual(limit_without_map(b,sensors(1.),1.,S(),True,80.),b)
        z=SensorData(RangeSample(1.,RangeStatus.TIMEOUT),
                     RangeSample(1.,RangeStatus.OK,.9),
                     RangeSample(1.,RangeStatus.OK,.132))
        self.assertEqual(limit_without_map(b,z,1.,S(),False,80.).motor_pwm,.35)
        stop=ControlCommand(0.,.2)
        self.assertEqual(limit_without_map(stop,z,1.,S(),False,80.),stop)

    def test_segment_first_opening_steers_before_latched_turn(self):
        from racing.field.angled_race import AngledController,AngledCalibration
        from racing.fusion.params import FusionParams
        from racing.interfaces import TrackState
        p=FusionParams()
        p.vehicle=replace(p.vehicle,max_steering_rad=.384375)
        for opened in (.7829,None):
            c=AngledCalibration(first_left_only=True,early_turn_enabled=True,
                                segment_fast_approach=True)
            inner=AngledController(p,calibration=c)
            inner._segment_recent_duty=100.
            def z(t,l,r,f=.9314):
                def sample(v):
                    return RangeSample(t,RangeStatus.TIMEOUT) if v is None else RangeSample(t,RangeStatus.OK,v)
                return SensorData(sample(l),sample(f),sample(r))
            for t,l,r in [(1.,.1548,.1792),(1.096,.1623,.1759),(1.192,.1623,.1614)]:
                inner.step(z(t,l,r),TrackState(t),t)
            cmd=inner.step(z(1.288,opened,.1626),TrackState(1.288),1.288)
            self.assertEqual(inner._lead_source,'segment_first_opening')
            self.assertEqual(inner.debug.turn_dir,0)
            self.assertGreater(cmd.steering_rad,.20)
            # Returning corridor cancels the preparatory steering.
            inner.step(z(1.384,.1655,.1726),TrackState(1.384),1.384)
            self.assertEqual(inner._segment_preview_dir,0)
    def test_segment_opening_preview_not_from_unconfirmed_corridor(self):
        from racing.field.angled_race import AngledController,AngledCalibration
        from racing.fusion.params import FusionParams
        from racing.interfaces import TrackState
        c=AngledCalibration(first_left_only=True,early_turn_enabled=True,
                            segment_fast_approach=True)
        inner=AngledController(FusionParams(),calibration=c)
        inner._segment_recent_duty=100.
        t=1.
        z=SensorData(RangeSample(t,RangeStatus.OK,.78),RangeSample(t,RangeStatus.OK,.93),
                     RangeSample(t,RangeStatus.OK,.16))
        inner.step(z,TrackState(t),t)
        self.assertNotEqual(inner._lead_source,'segment_first_opening')
        self.assertEqual(inner.debug.turn_dir,0)

    def test_segment_only_handoff_never_calls_pf(self):
        h,n,sh=self.build()
        h.segment_only=True
        sh.step=lambda *a:self.fail("map step after entrance handoff")
        cmd,state,_,proposal=h.step(sensors(1.),1.,30.,0.)
        self.assertEqual(cmd,n.cmd)
        self.assertIsNone(proposal)
        self.assertTrue(h.shadow_disabled)
        self.assertEqual(h.last_map_reason,'segment_only_no_map')

    def test_segment_s_exit_recorded_outer_front_relief(self):
        from racing.field.angled_race import AngledController,AngledCalibration
        from racing.fusion.params import FusionParams
        from racing.interfaces import TrackState
        p=FusionParams()
        p.vehicle=replace(p.vehicle,max_steering_rad=.384375)
        inner=AngledController(p,calibration=AngledCalibration(first_left_only=True,segment_s_exit=True))
        inner._first_left_complete=True
        inner._last_right_completed_at=0.0
        # Confirm the C6 turn with raw left-open/outer-near readings.
        def step(at,l,f,r):
            z=SensorData(RangeSample(at,RangeStatus.TIMEOUT) if l is None else RangeSample(at,RangeStatus.OK,l),
                         RangeSample(at,RangeStatus.OK,f),
                         RangeSample(at,RangeStatus.OK,r))
            return inner.step(z,TrackState(at),at)
        for i in range(8):
            step(1.+i*.10,.65,.45,.12+i*.015)
        self.assertTrue(inner._segment_c6)
        step(1.8,.59,.914,.293)
        step(1.9,.59,.979,.289)
        cmd=step(2.,None,.892,.274)
        self.assertTrue(inner._segment_c6_relaxed)
        self.assertLessEqual(cmd.steering_rad,.66*.384375+1e-9)
        # S-fast-04: outer range fell below .23 m with clear front.
        # Confirmed exit must retain the smaller steering angle.
        cmd=step(2.1,None,.85,.2134)
        self.assertLessEqual(cmd.steering_rad,.66*.384375+1e-9)
        # A close outer return must not retain relaxed steering.
        cmd=step(2.2,.61,.94,.08)
        self.assertGreater(cmd.steering_rad,.66*.384375)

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
