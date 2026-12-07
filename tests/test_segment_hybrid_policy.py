import unittest, csv, json, os, tarfile, io
from dataclasses import dataclass
from types import SimpleNamespace as S
from racing.field.segment_hybrid import pick_command, returned_pair

@dataclass(frozen=True)
class Cmd:
    motor_pwm: float
    steering_rad: float

def p(state='TRACKING',reason='shadow_guard_pass',d=.5,a=.14):
    return S(state=state,reason=reason,guarded=Cmd(d,a))

class TestHybrid(unittest.TestCase):
    def test_localization_stop_does_not_stop_valid_local_controller(self):
        b=Cmd(.30,.30)
        for reason in ('localization_uncertain','localization_recovery_expired','localization_lost'):
            self.assertEqual(pick_command(b,p('STOP',reason,d=0),S(),{'localized':False})[0],b)
    def test_no_override_baseline_stop(self):
        b=Cmd(0.,.22)
        self.assertEqual(pick_command(b,p(),S(),{'localized':True})[0],b)
    def test_map_correction_is_bounded(self):
        b=Cmd(.4,.10)
        c,why=pick_command(b,p(d=.8,a=.18),S(),{'localized':True})
        self.assertEqual(why,'hybrid_raceline');self.assertEqual(c.motor_pwm,.4)
        self.assertAlmostEqual(c.steering_rad,.128)
    def test_opposite_turn_and_near_wall_prefer_baseline(self):
        b=Cmd(.30,.20)
        self.assertEqual(pick_command(b,p(a=-.20),S(turn_dir=1),{'localized':True})[0],b)
        self.assertEqual(pick_command(b,p(a=.22),S(near_wall=1),{'localized':True})[0],b)
    def test_disagreement_or_missing_pose_does_not_modify_baseline(self):
        b=Cmd(.5,.15)
        self.assertEqual(pick_command(b,p(a=.35),S(),{'localized':True})[0],b)
        self.assertEqual(pick_command(b,p(a=.16),S(),{})[0],b)
    def test_speed_cap_survives_steering_disagreement_and_dropout(self):
        from racing.field.segment_hybrid import limit_hybrid_pace
        base=Cmd(.8,.25)
        cmd,reason=pick_command(base,p(a=-.20),S(turn_dir=1),{'localized':True})
        self.assertEqual(reason,'sonar_feedback_disagreement')
        cmd,cap,at=limit_hybrid_pace(cmd,50.,.032,1.,{'localized':True,'map_speed_cap_pct':42.},None,None)
        self.assertAlmostEqual(cmd.motor_pwm,.42)
        self.assertEqual(cmd.steering_rad,.25)
        cmd,cap,at=limit_hybrid_pace(base,42.,.032,1.1,{'localized':False},cap,at)
        self.assertAlmostEqual(cmd.motor_pwm,.42)
        cmd,cap,at=limit_hybrid_pace(base,42.,.032,1.4,{},cap,at)
        self.assertAlmostEqual(cmd.motor_pwm,.452)
        cmd,_,_=limit_hybrid_pace(Cmd(0.,0.),42.,.032,1.5,{},cap,at)
        self.assertEqual(cmd.motor_pwm,0.)
    def test_map_advisory_does_not_accelerate_or_override_local_stop(self):
        b=Cmd(.4,.10)
        c,why=pick_command(b,p(reason='map_advisory',d=.8,a=.18),S(),{'localized':True})
        self.assertEqual(why,'hybrid_raceline')
        self.assertEqual(c.motor_pwm,.4)
        stop=Cmd(0.,.1)
        self.assertEqual(pick_command(stop,p(reason='map_advisory'),S(),{'localized':True})[0],stop)
    def test_vectorized_turn_consensus_matches_original(self):
        import numpy as np
        from racing.field.segment_runtime import upcoming_turn_consensus
        model=S(total=2.,pieces=[(0.,None,.5,0.),(.5,None,.5,1.),
                                    (1.,None,.5,0.),(1.5,None,.5,-1.)])
        rng=np.random.default_rng(8)
        def old(states):
            votes=[]
            for q in states:
                dirs=set()
                for ds in np.linspace(0.,.35,8):
                    pos=(q[0]+ds)%model.total
                    for start,_,length,k in model.pieces:
                        if start<=pos<start+length and abs(k)>1e-9:
                            dirs.add(1 if k>0 else -1)
                votes.append(next(iter(dirs)) if len(dirs)==1 else 0)
            return next((d for d in (1,-1) if votes.count(d)>=.875*len(votes)),0)
        for center in np.linspace(-.1,2.1,40):
            states=np.column_stack([center+rng.normal(0,.035,16),np.zeros((16,3))])
            self.assertEqual(upcoming_turn_consensus(model,states),old(states))

    def test_segment_front_approach_only_limits_closing_real_echo(self):
        from racing.field.angled_pace import SegmentFastPacePlan,PacedSupervisor
        from racing.interfaces import RangeSample,RangeStatus,SensorData
        from types import SimpleNamespace
        p=SegmentFastPacePlan(straight_pct=100,corner_pct=80)
        sup=SimpleNamespace(pace=p,_segment_front_sample=None,_segment_front_slope=0.)
        def z(t,f):
            side=RangeSample(t,RangeStatus.OK,.16)
            front=RangeSample(t,RangeStatus.OK,f) if f is not None else RangeSample(t,RangeStatus.TIMEOUT)
            return SensorData(side,front,side)
        self.assertIsNone(PacedSupervisor._segment_front_approach(sup,z(1.,.91),1.))
        self.assertIsNone(PacedSupervisor._segment_front_approach(sup,z(1.1,.92),1.1))
        cap=PacedSupervisor._segment_front_approach(sup,z(1.2,.65),1.2)
        self.assertLess(cap,100.)
        self.assertIsNone(PacedSupervisor._segment_front_approach(sup,z(1.3,None),1.3))
        self.assertIsNone(PacedSupervisor._segment_front_approach(sup,z(1.4,.9),1.4))

    def test_segment_accelerates_while_recentering_but_not_into_closing_wall(self):
        from racing.field.angled_pace import SegmentFastPacePlan,PacedSupervisor
        from racing.field.angled_race import AngledCalibration
        from racing.interfaces import ControlCommand,RangeSample,RangeStatus,SensorData
        from types import SimpleNamespace as S
        p=SegmentFastPacePlan(straight_pct=100,corner_pct=80)
        b=S(mode='ANGLED_PAIR',turn_dir=0,opening_side=0,near_wall=0)
        inner=S(c=AngledCalibration(),debug=b,_lead_active=0,_lead_previous={})
        sup=S(pace=p,inner=inner,debug=S(stop_reason=''),_preview_until=-1.,
              _pace_recent_pct=50.,_eligible_front=lambda *a:True)
        def z(l=.225,r=.135,f=.90):
            def sample(d):
                return RangeSample(1.,RangeStatus.TIMEOUT) if d is None else RangeSample(1.,RangeStatus.OK,d)
            return SensorData(sample(l),sample(f),sample(r))
        def target(cmd,sample):
            return PacedSupervisor._segment_recenter_target(sup,cmd,sample,1.)
        # Outside the old .045 m centre window, but genuine clearance.
        out=target(ControlCommand(.30,.12),z())
        self.assertIsNotNone(out)
        self.assertGreaterEqual(out[0],50.)
        self.assertLess(out[0],100.)
        self.assertIsNone(target(ControlCommand(0.,.12),z()))
        self.assertIsNone(target(ControlCommand(.30,.12),z(r=.08)))
        self.assertIsNone(target(ControlCommand(.30,.12),z(f=None)))
        inner._lead_previous['right']=RangeSample(.90,RangeStatus.OK,.18)
        self.assertIsNone(target(ControlCommand(.30,.12),z()))
        inner._lead_previous.clear()
        b.turn_dir=1
        self.assertIsNone(target(ControlCommand(.30,.12),z()))

    def test_high_segment_profile_floor_only_on_supported_geometry(self):
        from racing.field.angled_pace import SegmentFastPacePlan, FastPacePlan, PacedSupervisor
        from racing.field.angled_race import AngledCalibration
        from racing.interfaces import RangeSample, RangeStatus, SensorData
        plan=SegmentFastPacePlan(straight_pct=100,corner_pct=80)
        with self.assertRaises(ValueError):
            FastPacePlan(straight_pct=100,corner_pct=80)
        def z(l=.1655,r=.1726,f=.90):
            def sample(d):
                return RangeSample(1.,RangeStatus.TIMEOUT) if d is None else RangeSample(1.,RangeStatus.OK,d)
            return SensorData(sample(l),sample(f),sample(r))
        b=S(mode='ANGLED_PAIR',turn_dir=0,opening_side=0,near_wall=0)
        inner=S(c=AngledCalibration(),debug=b,_lead_active=0,
                _turn_started=.5,_exit_count=0,p=S(vehicle=S(max_steering_rad=.384)))
        sup=S(pace=plan,inner=inner,debug=S(stop_reason=''),_preview_until=-1.,
              _eligible_front=lambda *a:True,_arc_key=(1,.5),_arc_count=2,
              _arc_pred=.17,_front_turn_clear=lambda *a:True)
        def floor(base,target,sensors):
            return PacedSupervisor._segment_cruise_floor(sup,base,target,'geometry_or_front_limit',sensors,1.,50.)[0]
        self.assertEqual(floor(Cmd(.30,.02),30.,z()),50.)
        self.assertEqual(floor(Cmd(0.,.02),0.,z()),0.)
        self.assertEqual(floor(Cmd(.30,.02),30.,z(f=None)),30.)
        self.assertEqual(floor(Cmd(.30,.02),30.,z(l=.08)),30.)
        b.mode='ANGLED_CORNER';b.turn_dir=1;b.opening_side=1
        self.assertEqual(floor(Cmd(.25,.35),40.,z(l=.6,r=.17)),50.)
        sup._arc_count=0
        self.assertEqual(floor(Cmd(.25,.35),25.,z(l=.6,r=.17)),25.)
        sup._arc_count=2;b.near_wall=1
        self.assertEqual(floor(Cmd(.25,.35),25.,z(l=.6,r=.17)),25.)

    def test_recorded_baseline_commands_are_preserved_on_map_failure(self):
        path=os.environ.get('ME203_V6_ARCHIVE')
        if not path: self.skipTest('optional actual V6 archive')
        with tarfile.open(path) as t:
            name=next(n for n in t.getnames() if n.endswith('/control.csv'))
            rows=list(csv.DictReader(io.TextIOWrapper(t.extractfile(name))))
        for row in rows:
            b=Cmd(float(row['motor_pwm']),float(row['steering_rad']))
            d=json.loads(row['detail'])
            out,_=pick_command(b,p('STOP','localization_uncertain',d=0),S(**d),{'localized':False})
            self.assertEqual(out,b)
        self.assertGreater(len(rows),2000)
        print('Recorded V6 commands preserved:',len(rows))

if __name__=='__main__': unittest.main()
