"""Selected V2 regressions only; no real GPIO or vehicle output."""
import json,math,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace as S
from dataclasses import replace
from unittest.mock import patch
from racing.interfaces import RangeSample,RangeStatus,SensorData,ControlCommand
from racing.field.v2_control import V2Control,V2Safety,Nominal,PROFILES,LeftExitTaper,CornerSpeedAssist,max_approach_cap
from racing.field.v2_trial import preflight,run,resolve,record_completion,make_on_green,OutputWatchdog
from racing.field.angled_race import resolve_m1,AngledTuning,AngledCalibration
from racing.field.angled_pace import corrected_copy,SegmentFastPacePlan,V23PacePlan
from racing.field.hardware import open_hardware
from racing.field.supervisor import SupervisorStop

MEAS=Path('tests/fixtures/v2_synthetic.json')
def settings():
    data=corrected_copy(json.loads(MEAS.read_text()));p,hw,sp,smap=resolve_m1(data,AngledTuning());pace=SegmentFastPacePlan(straight_pct=60,corner_pct=50,early_turn_enabled=1,age_prediction=1)
    return p,replace(hw,max_duty=60),sp,smap,pace

def sample(t,d):return RangeSample(t,RangeStatus.OK,d) if d is not None else RangeSample(t,RangeStatus.TIMEOUT)
def z(t,l=.1655,f=.9,r=.1726):return SensorData(sample(t,l),sample(t,f),sample(t,r))
class Recorder:
    def __init__(self,clock):self.clock=clock;self.events=[]
    def log(self,*a,**k):pass
    def event(self,*a,**k):self.events.append((a,k))
    def set_phase(self,*a):pass

class V2Tests(unittest.TestCase):
    def setUp(self):self.p,self.hw,self.sp,self.smap,self.pace=settings()
    def test_profiles_and_high_upgrade_block(self):
        self.assertEqual(PROFILES['V2-FIRST'],(30,60,50));self.assertEqual(PROFILES['V2-MAX'],(50,100,80))
        a=S(profile='V2-FAST',entry=None,straight=None,corner=None,measurements=MEAS,drive=True,pc_fake=True,accept_estimated=True,evidence=None)
        with self.assertRaisesRegex(ValueError,'evidence'):resolve(a)
    def test_guard_preserves_contact_front_and_recent_timeout_budget(self):
        for data,expected in ((z(1,l=.04),'SIDE_CONTACT_LEFT'),(z(1,f=.05),'FRONT_CLEARANCE')):
            g=V2Safety(Nominal(self.p),replace(self.sp,side_contact_m=.05),self.pace)
            with self.assertRaisesRegex(SupervisorStop,expected):g.apply(ControlCommand(.5,.2),data,1.,60.)
        g=V2Safety(Nominal(self.p),replace(self.sp,side_contact_m=.05),self.pace)
        g.apply(ControlCommand(.3,0),z(1),1,60)
        old=g._bound
        for i in range(1,4):g.apply(ControlCommand(.3,0),z(1+i*.032,f=None),1+i*.032,60)
        self.assertEqual(g._bound,old)
    def test_seed_uses_actual_pwm_and_mapped_wheel_soft_prior(self):
        c=V2Control(self.p,self.sp,self.pace,30);c._seed(100.,50.,.12)
        self.assertEqual(c.est.window,.5);self.assertEqual(c.est.prior,'prior')
        self.assertGreater(c.est.cells[:,8].mean(),.317)
        self.assertAlmostEqual(c.est.cells[:,7].mean(),.12)
        self.assertLessEqual(c.est.snapshots[0][0],99.9)
    def test_timestamp_regression_and_future_rejected(self):
        c=V2Control(self.p,self.sp,self.pace,30)
        with self.assertRaisesRegex(SupervisorStop,'ECHO_CLOCK'):c.step(z(2),1)
    def test_local_c6_wide_echo_does_not_require_sonar_turn_latch(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        e=S(observed=10,latest_valid=1.,veto='',weights=__import__('numpy').array([.8,.2]),cells=__import__('numpy').array([[0,0,0,0,0,0,0,0,0,1],[0,0,0,0,0,0,0,0,0,-1]]),active=__import__('numpy').array([True,False]),propagate=lambda *a:None,update=lambda *a:None,representative=lambda:__import__('numpy').array([.1,.2,.8,.38,.45]))
        c.est=e;c.corner_started=.5
        with patch.object(c,'_fallback',side_effect=SupervisorStop('ANGLED_TURN_EVIDENCE_LOST')):
            cmd=c.step(z(1,l=.576,f=.948,r=.302),1,30,.25)
        self.assertGreater(cmd.motor_pwm,0);self.assertTrue(c.debug['local_active'])
    def test_no_fit_preserves_logical_c6_stop_and_raw_near_override(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        with patch.object(c,'_fallback',side_effect=SupervisorStop('ANGLED_TURN_EVIDENCE_LOST')):
            with self.assertRaisesRegex(SupervisorStop,'TURN_EVIDENCE'):c.step(z(1,l=.576,f=None,r=.302),1,30,.3)
    def test_real_entry_gate_reused_without_map(self):
        c=V2Control(self.p,self.sp,self.pace,30)
        self.assertIsNone(c.shadow.model);self.assertIsNone(c.shadow.reference)
        for i in range(5):c.step(z(10+i*.096),10+i*.096)
        self.assertEqual(c.shadow.entry.state,'ENTRY_PAIR');self.assertFalse(c.entry.normal_started)
    def test_motor_off_preflight_and_mapping_roundtrip(self):
        hw=open_hardware(True,dry=True,motor=False,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.)
        hw.world.front_m=.95
        try:r=preflight(hw,self.p,self.sp,self.smap,self.pace,30,.4)
        finally:hw.close()
        self.assertTrue(r['passed']);self.assertFalse(r['motor_opened'])
    def test_preflight_isolated_invalid_rechecks_full_window(self):
        hw=open_hardware(True,dry=True,motor=False,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.)
        hw.world.front_m=.95;original=hw.sonar.read;calls=[]
        def read(name):
            q=original(name);calls.append(name)
            return RangeSample(q.captured_at_s,RangeStatus.INVALID) if len(calls)==1 else q
        try:
            with patch.object(hw.sonar,'read',side_effect=read):r=preflight(hw,self.p,self.sp,self.smap,self.pace,30,.4)
            self.assertEqual(r['attempts'],2);self.assertFalse(r['motor_opened']);self.assertEqual(len(r['previous_sensor_failures']),1)
            self.assertTrue(all(v>=2 for v in r['echo_counts'].values()))
        finally:hw.close()

    def test_preflight_persistent_invalid_or_bad_pose_blocks(self):
        for bad in ('invalid','wide','near','front'):
            hw=open_hardware(True,dry=True,motor=False,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.)
            hw.world.front_m=.95;original=hw.sonar.read
            def read(name):
                q=original(name)
                if bad=='front' and name=='front':return RangeSample(q.captured_at_s,RangeStatus.OK,.05)
                if name!='left':return q
                if bad=='invalid':return RangeSample(q.captured_at_s,RangeStatus.INVALID)
                if bad=='wide':return RangeSample(q.captured_at_s,RangeStatus.OK,.5)
                if bad=='near':return RangeSample(q.captured_at_s,RangeStatus.OK,.02)
                return q
            try:
                with patch.object(hw.sonar,'read',side_effect=read):
                    with self.assertRaisesRegex(ValueError,'failed after 3 attempts'):preflight(hw,self.p,self.sp,self.smap,self.pace,30,.4)
                self.assertIsNone(hw.car)
            finally:hw.close()

    def test_exception_ctrl_c_and_compute_overrun_zero_output(self):
        for exc in (KeyboardInterrupt(),RuntimeError('test'),SupervisorStop('test')):
            hw=open_hardware(True,dry=False,motor=True,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.);rec=Recorder(hw.clock)
            with patch('racing.field.v2_trial.V2Control') as cls:
                cls.return_value.step.side_effect=exc
                if isinstance(exc,RuntimeError):
                    with self.assertRaises(RuntimeError):run(hw,rec,self.p,self.hw,self.sp,self.smap,self.pace,30,1)
                else:run(hw,rec,self.p,self.hw,self.sp,self.smap,self.pace,30,1)
            self.assertEqual(hw.world.duty,0);hw.close()
    def test_compute_budget_cuts_motor_before_apply(self):
        hw=open_hardware(True,dry=False,motor=True,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.);rec=Recorder(hw.clock)
        def slow(*a):hw.clock.sleep(.06);return ControlCommand(.5,0.)
        with patch('racing.field.v2_trial.V2Control') as cls:
            cls.return_value.step.side_effect=slow
            result=run(hw,rec,self.p,self.hw,self.sp,self.smap,self.pace,30,1)
        self.assertEqual(result['end_reason'],'V2_COMPUTE_OVERRUN');self.assertEqual(hw.world.duty,0);hw.close()
    def test_green_callback_reuses_car_without_second_go(self):
        a=S(drive=True);car=S(drive=lambda *a:None)
        with patch('racing.field.v2_trial.session',return_value={'end_reason':'time_limit'}) as run_session:
            make_on_green(a,'settings')(car,False)
            run_session.assert_called_once_with(a,'settings',car=car)
    def test_watchdog_latches_zero(self):
        calls=[];car=S(drive=lambda d:calls.append(d),steer=lambda s:None);w=OutputWatchdog(car,.02);w.start()
        self.assertTrue(w.thread.is_alive());w.thread.join(.2)
        self.assertTrue(w.tripped)
        with self.assertRaises(SupervisorStop):w.apply(0,50)
        w.close();self.assertEqual(calls[-1],0)

    def test_completion_record_is_operator_report_and_failure_is_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            d=Path(root);(d/'config.json').write_text(json.dumps(dict(tool='v2_trial',dry=False,profile='V2-FIRST',measurements_sha256='abc')))
            (d/'summary.json').write_text(json.dumps(dict(end_reason='FRONT_CLEARANCE')))
            with self.assertRaises(ValueError):record_completion(d,3)
            (d/'summary.json').write_text(json.dumps(dict(end_reason='ctrl-c')))
            out=record_completion(d,3);data=json.loads(out.read_text())
            self.assertTrue(data['operator_reported']);self.assertFalse(data['automatically_verified'])
    def test_raw_near_and_stale_cannot_be_hidden_by_local_path(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        with patch.object(c,'_fallback',return_value=ControlCommand(.5,.3)):
            with self.assertRaisesRegex(SupervisorStop,'BOTH_NEAR'):c.step(z(1,l=.08,r=.08),1,30,.2)
        g=V2Safety(Nominal(self.p),replace(self.sp,side_contact_m=.05),self.pace)
        g.apply(ControlCommand(.3,0),z(1),1,30)
        out=g.apply(ControlCommand(.3,0),z(1),1.5,30)
        self.assertEqual(out.motor_pwm,0.)
    def test_observed_right_turn_uses_sonar_and_clears_local(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        with patch.object(c,'_fallback',return_value=ControlCommand(.25,-.2)):
            c.step(z(1,l=.18,r=.60),1,30,0.)
            c.step(z(1.096,l=.18,r=.62),1.096,30,-.1)
        self.assertTrue(c.special);self.assertIsNone(c.est);self.assertFalse(c.debug['local_active'])

    def test_local_exit_reset_preserves_right_turn_availability(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.completed_local=True;c.local_last=True
        c.fallback.inner._last_right_completed_at=.4
        c._fallback(z(1),1.,30.,.1)
        self.assertTrue(c.fallback.inner._first_left_complete)
        self.assertEqual(c.fallback.inner._last_right_completed_at,.4)
    def test_line_preflight_does_not_require_racing_wall_pose(self):
        hw=open_hardware(True,dry=True,motor=False,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.)
        hw.world.front_m=3.
        try:r=preflight(hw,self.p,self.sp,self.smap,self.pace,30,.4,require_start_pair=False)
        finally:hw.close()
        self.assertTrue(r['passed']);self.assertFalse(r['race_start_checked'])

    def test_s_topology_hint_suppresses_unverified_local_s_path(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True;c.corner_index=3
        with patch.object(c,'_fallback',return_value=ControlCommand(.25,.2)):
            for i in range(4):c.step(z(1+i*.096,l=.6,f=.8-.05*i,r=.17),1+i*.096,30,.2)
        self.assertIsNone(c.est);self.assertFalse(c.debug['local_active'])

    def test_c6_opposite_opening_releases_s_fallback_on_distinct_evidence(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True;c.special=True;c.corner_index=4
        with patch.object(c,'_fallback',return_value=ControlCommand(.25,.2)):
            for i in range(5):c.step(z(1+i*.096,l=.6,f=.8-.05*i,r=.17),1+i*.096,30,.2)
        self.assertFalse(c.special);self.assertEqual(c.corner_index,5)


    def test_invalid_pose_never_declares_corner_exit(self):
        import numpy as np
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        c.pair_count=3;c.opening_seen=True
        c.est=S(observed=10,latest_valid=1.,veto='model_inconsistent',
                weights=np.array([.8,.2]),cells=np.array([[0]*9+[1],[0]*9+[-1]]),
                active=np.array([True,True]),propagate=lambda *a:None,
                update=lambda *a:None,representative=lambda:np.array([.3,.7,1.6,.38,.45]))
        c.corner_started=.5
        with patch.object(c,'_fallback',return_value=ControlCommand(.25,0.)):
            c.step(z(1),1,30,0.)
        self.assertIsNotNone(c.est);self.assertEqual(c.corner_index,0)
        self.assertFalse(c.debug['fit_valid'])
        self.assertNotEqual(c.debug['fallback_reason'],'local_corner_exit')

    def test_seed_tick_only_updates_latest_distinct_echo(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        c._seed(1.,30,0.)
        obs=SensorData(sample(.93,.17),sample(.96,.8),sample(.99,.17))
        with patch.object(c.est,'update',wraps=c.est.update) as update,patch.object(c,'_fallback',return_value=ControlCommand(.25,0.)):
            c.step(obs,1.,30,0.)
            self.assertEqual(update.call_count,1);self.assertEqual(update.call_args.args[0],2)
            c.step(obs,1.02,30,0.)
            self.assertEqual(update.call_count,1)

    def test_opening_preview_requires_genuine_echo_and_cannot_override_stop(self):
        for distance,base_pwm,expected in ((.65,.30,True),(None,.30,False),(.65,0.,False)):
            c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
            with patch.object(c,'_fallback',return_value=ControlCommand(base_pwm,0.)):
                c.step(z(1.,l=.18,r=.17),1.,30,0.)
                cmd=c.step(z(1.096,l=distance,r=.17),1.096,30,0.)
            self.assertEqual(bool(c.debug.get('opening_preview')),expected)
            self.assertLessEqual(cmd.motor_pwm,base_pwm+1e-9)
            if expected:self.assertGreater(cmd.steering_rad,0)

    def test_opposite_avoidance_does_not_count_as_s_exit(self):
        c=V2Control(self.p,self.sp,self.pace,30);c.entry.normal_started=True
        c.pending_sonar_turn=1;c.fallback.inner._turn_dir=-1
        with patch.object(c.fallback,'step',return_value=ControlCommand(.25,-.2)):
            c._fallback(z(1),1,30,-.2)
        self.assertEqual(c.pending_sonar_turn,1)
        self.assertFalse(c.turn_progress)
        c.fallback.inner._turn_dir=0;c.pair_count=3
        with patch.object(c.fallback,'step',return_value=ControlCommand(.25,0.)):
            c._fallback(z(1.1),1.1,30,0.)
        self.assertEqual(c.corner_index,1);self.assertTrue(c.debug['sonar_exit_confirmed'])

    def test_seed_templates_are_independent(self):
        from racing.simulation.local_m3_estimator import initial_cells
        a=initial_cells();before=a[0,0];a[0,0]=123.
        self.assertEqual(initial_cells()[0,0],before)


    def test_exit_taper_requires_distinct_clear_echoes_and_only_reduces_curvature(self):
        taper=LeftExitTaper();base=ControlCommand(.5,.31);cal=AngledCalibration()
        results=[]
        for i in range(8):
            now=1.+i*.096
            result,relief=taper.apply(base,z(now,l=.60,f=.88,r=.21),now,.5,cal,True)
            results.append(relief)
            self.assertEqual(result.motor_pwm,base.motor_pwm)
            self.assertGreaterEqual(result.steering_rad,0.)
            self.assertLessEqual(result.steering_rad,base.steering_rad)
        self.assertEqual(results[:2],[0.,0.])
        self.assertGreater(results[-1],.3)
        self.assertLessEqual(results[-1],.4)

    def test_exit_taper_rejects_no_opening_or_repeated_echo(self):
        base=ControlCommand(.5,.31);cal=AngledCalibration()
        for left in (None,.17):
            taper=LeftExitTaper()
            for i in range(8):
                now=1.+i*.096
                cmd,relief=taper.apply(base,z(now,l=left,f=.88,r=.21),now,.5,cal,True)
                self.assertEqual((cmd,relief),(base,0.))
        taper=LeftExitTaper()
        taper.apply(base,z(1.,l=.60,r=.21),1.,.5,cal,True)
        obs=z(1.096,l=.60,r=.21)
        for i in range(4):
            self.assertEqual(taper.apply(base,obs,1.096+i*.01,.5,cal,True),(base,0.))

    def test_exit_taper_revokes_on_near_stale_front_or_outer_closing_and_s_handoff(self):
        base=ControlCommand(.5,.31);cal=AngledCalibration()
        for kind in ('near','front','outer','stale','disabled','stop','reverse','new_turn'):
            taper=LeftExitTaper()
            for i in range(6):
                now=1.+i*.096
                taper.apply(base,z(now,l=.60,r=.21),now,.5,cal,True)
            now+=.096;cmd=base;obs=z(now,l=.60,r=.21);ok=True;enabled=True;started=.5
            if kind=='near':obs=z(now,l=.08,r=.21)
            elif kind=='front':ok=False
            elif kind=='outer':obs=z(now,l=.60,r=.18)
            elif kind=='stale':obs=SensorData(sample(now,.60),sample(now-.19,.9),sample(now,.21))
            elif kind=='disabled':enabled=False
            elif kind=='stop':cmd=ControlCommand(0.,.31)
            elif kind=='reverse':cmd=ControlCommand(.25,-.25)
            elif kind=='new_turn':started=now-.1
            self.assertEqual(taper.apply(cmd,obs,now,started,cal,ok,enabled),(cmd,0.))


class CornerSpeedAssistTests(unittest.TestCase):
    def setUp(self):
        self.p,self.hw,self.sp,self.smap,pace=settings()
        self.pace=replace(pace,straight_pct=80,corner_pct=60)
        self.sup=S(pace=self.pace,inner=S(p=self.p,c=AngledCalibration(),
            debug=S(turn_dir=1,near_wall=0,mode='ANGLED_CORNER',opening_side=1),
            _lead_active=0,_turn_started=.2,_exit_count=1,_segment_c6_relaxed=True),
            debug=S(stop_reason='',pace_reason='segment_c6_exit_align'),
            _preview_until=-math.inf,_front_recovery_until=-math.inf,
            _side_recovery_until=-math.inf,_side_recheck=None,_front_recheck=None,
            _segment_front_slope=0.,_pace_recent_pct=50.,_eligible_front=lambda *a:True)
        self.assist=CornerSpeedAssist();self.now=1.;self.base=ControlCommand(.25,.25)

    def feed(self,l=.6,f=.9,r=.21,enabled=True,cmd=None):
        self.now+=.096
        return self.assist.apply(self.base if cmd is None else cmd,z(self.now,l,f,r),
                                 self.now,self.sup,50.,enabled)

    def establish(self):
        for _ in range(5):out=self.feed()
        return out

    def test_c6_exit_and_ordinary_turn_can_accelerate_but_not_steer(self):
        for reason in ('segment_c6_exit_align','corner_uncertain','corner_entry_limit'):
            self.assist=CornerSpeedAssist();self.sup.debug.pace_reason=reason
            cmd,why=self.establish();self.assertTrue(why)
            self.assertGreater(cmd.motor_pwm,.25);self.assertLessEqual(cmd.motor_pwm,.50)
            self.assertEqual(cmd.steering_rad,self.base.steering_rad)

    def test_distinct_evidence_required(self):
        obs=z(self.now,l=.6,r=.21)
        for i in range(6):
            self.assertEqual(self.assist.apply(self.base,obs,self.now+i*.01,self.sup,50.,True),(self.base,''))

    def test_veto_on_invalid_stale_closing_or_near_side(self):
        for kwargs in ({'l':None},{'f':None},{'r':None},{'l':.08},{'r':.12},{'r':.15},{'f':.60}):
            self.establish();self.assertEqual(self.feed(**kwargs),(self.base,''))
        self.establish();obs=SensorData(sample(self.now-.2,.6),sample(self.now,.9),sample(self.now,.21))
        self.assertEqual(self.assist.apply(self.base,obs,self.now,self.sup,50.,True),(self.base,''))

    def test_no_stop_or_other_pace_override(self):
        self.establish();stop=ControlCommand(0.,.25)
        self.assertEqual(self.feed(cmd=stop),(stop,''))
        self.establish();self.sup.debug.pace_reason='segment_front_approach'
        self.assertEqual(self.feed(),(self.base,''))
        self.sup.debug.pace_reason='corner_uncertain';self.establish();self.sup.inner.debug.near_wall=1
        self.assertEqual(self.feed(),(self.base,''))
        self.sup.inner.debug.near_wall=0;self.establish();self.sup._side_recheck={}
        self.assertEqual(self.feed(),(self.base,''))

    def test_first_disabled_s_and_front_budget(self):
        self.establish();self.assertEqual(self.feed(enabled=False),(self.base,''))
        self.establish();self.sup.pace=replace(self.pace,straight_pct=60,corner_pct=50)
        self.assertEqual(self.feed(),(self.base,''));self.sup.pace=self.pace
        self.establish();self.sup._eligible_front=lambda *a:False
        self.assertEqual(self.feed(),(self.base,''))
        self.sup._eligible_front=lambda *a:True;self.establish();self.sup._segment_front_slope=-2.
        self.assertEqual(self.feed(),(self.base,''))


class V23Tests(unittest.TestCase):
    def test_confirmed_0p37mm_is_runtime_copy_and_budget(self):
        raw=json.loads(MEAS.read_text());old=json.dumps(raw,sort_keys=True)
        data=corrected_copy(raw)
        self.assertEqual(json.dumps(raw,sort_keys=True),old)
        self.assertEqual(next(r for r in data['motor']['speed_table'] if r['duty_pct']==30)['coast_stop_m'],.00037)
        a=S(profile='V2-MAX',entry=None,straight=None,corner=None,measurements=MEAS,drive=False,pc_fake=True,accept_estimated=True,evidence=None)
        p,hw,sp,smap,pace,entry,returned=resolve(a)
        self.assertIsInstance(pace,V23PacePlan)
        self.assertEqual(pace.coast30_user_m,.00037)
        self.assertEqual(pace.coast100_user_m,.0037)
        self.assertEqual(pace.coast80_user_m,.0037) # provisional, not measured
        self.assertAlmostEqual(pace.budget(30)[1],.113555)
        self.assertAlmostEqual(pace.budget(100)[1],.33905)
        self.assertAlmostEqual(sp.front_stop_m,pace.budget(30)[1])
        self.assertEqual(json.dumps(returned,sort_keys=True),old)
        self.assertAlmostEqual(pace.front_recheck_confirm_m(100),.40)
        self.assertGreater(pace.front_recheck_confirm_m(100),pace.budget(100)[1])
        with self.assertRaises(ValueError):replace(pace,coast100_user_m=.0025)

    def test_profile_approach_horizon_and_unchanged_braking_budget(self):
        for profile,straight,corner,expected in (
                ('V2-DEBUG',None,None,.18),('V2-FIRST',None,None,.18),
                ('V2-FAST',None,None,.18),('V2-MAX',None,None,.30),
                ('V2-FAST',90,None,.30),('V2-FAST',None,70,.30)):
            with self.subTest(profile=profile,straight=straight,corner=corner):
                a=S(profile=profile,entry=None,straight=straight,corner=corner,
                    measurements=MEAS,drive=False,pc_fake=True,accept_estimated=True,evidence=None)
                _,_,_,_,pace,_,_=resolve(a)
                self.assertEqual(pace.approach_horizon_s,expected)
                for duty in (30,70,80,100):
                    self.assertEqual(pace.budget(duty),replace(pace,approach_horizon_s=.30).budget(duty))
                    self.assertEqual(pace.front_recheck_confirm_m(duty),.40)

    def test_max_approach_only_caps_and_uses_real_distinct_echoes(self):
        p=V23PacePlan(straight_pct=100,corner_pct=80)
        def cap(index,data=z(1),wheel=0.,**kw):
            flags=dict(left_open=False,special=False,opening_event=False,approach_closing=False);flags.update(kw)
            return max_approach_cap(p,index,data,1.,wheel,0.,**flags)[0]
        self.assertEqual(cap(2),70.)
        self.assertEqual(cap(1),100.)
        self.assertEqual(cap(1,z(1,l=None)),80.)
        self.assertEqual(cap(1,z(1,f=.75)),80.)
        self.assertEqual(cap(1,wheel=.2),80.)
        self.assertEqual(cap(1,opening_event=True),80.)
        self.assertEqual(cap(1,approach_closing=True),80.)
        self.assertEqual(cap(1,special=True),80.)
        self.assertEqual(max_approach_cap(replace(p,straight_pct=80,corner_pct=60),2,z(1),1.,0.,0.,False,False,False,False)[0],80.)

    def test_new_budget_cannot_bypass_raw_contact_or_front_gate(self):
        p,hw,sp,smap,_=settings()
        pace=V23PacePlan(straight_pct=100,corner_pct=80)
        for data,reason in ((z(1,f=.3114),'FRONT_CLEARANCE'),(z(1,l=.04),'SIDE_CONTACT_LEFT')):
            guard=V2Safety(Nominal(p),replace(sp,side_contact_m=.05),pace)
            with self.assertRaisesRegex(SupervisorStop,reason):guard.apply(ControlCommand(.25,.2),data,1.,100.)
