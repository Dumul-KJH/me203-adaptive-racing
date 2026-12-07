import unittest,math
from types import SimpleNamespace as S
from racing.field.corner_flow import CornerFlow,steering_goal
from racing.field.angled_race import AngledCalibration
from racing.field.angled_pace import SegmentFastPacePlan
from racing.interfaces import RangeSample,RangeStatus,SensorData,ControlCommand

def q(t,d):return RangeSample(t,RangeStatus.OK,d) if d is not None else RangeSample(t,RangeStatus.TIMEOUT)

class D2Tests(unittest.TestCase):
    def setUp(self):
        self.flow=CornerFlow();self.now=1.
        self.sup=S(inner=S(debug=S(turn_dir=1,near_wall=0,mode='ANGLED_CORNER',opening_side=1),
            c=AngledCalibration(),_turn_started=0.,_exit_count=0,_segment_c6_relaxed=False,
            p=S(vehicle=S(wheelbase_m=.18,max_steering_rad=.384))),
            pace=SegmentFastPacePlan(straight_pct=100,corner_pct=80,corner_flow=1),
            _pace_recent_pct=80.,_eligible_front=lambda *a:True)
    def feed(self,l=.6,f=.9,r=.20,steer=.25):
        self.now+=.096
        return self.flow.target(self.sup,ControlCommand(.25,steer),SensorData(q(self.now,l),q(self.now,f),q(self.now,r)),self.now)
    def establish(self):
        for _ in range(4):out=self.feed()
        return out
    def test_stable_arc_above_50_without_full_lock_or_recent60_gate(self):
        out=self.establish();self.assertGreater(out[0],50);self.assertLessEqual(out[0],80)
        self.assertEqual(out[1],'d2_corner_arc')
    def test_same_echo_does_not_confirm(self):
        self.feed();z=SensorData(q(self.now,.6),q(self.now,.9),q(self.now,.2))
        for dt in (.01,.02,.03):
            self.assertIsNone(self.flow.target(self.sup,ControlCommand(.25,.25),z,self.now+dt))
    def test_critical_vetoes(self):
        for kwargs in ({'f':None},{'r':.08},{'l':.07},{'steer':-.1}):
            self.establish();self.assertIsNone(self.feed(**kwargs))
        self.establish();self.sup._eligible_front=lambda *a:False
        self.assertIsNone(self.feed())
    def test_exit_is_capped_and_closing_outer_is_rejected(self):
        self.establish();self.sup.inner._exit_count=1
        self.assertLessEqual(self.feed()[0],50)
        self.assertIsNone(self.feed(r=.125))
    def test_zero_near_wall_and_stale_do_not_boost(self):
        self.establish();self.sup.inner.debug.near_wall=1
        self.assertIsNone(self.feed())
        self.sup.inner.debug.near_wall=0;z=SensorData(q(0,.6),q(0,.9),q(0,.2))
        self.assertIsNone(self.flow.target(self.sup,ControlCommand(.25,.25),z,1.))
        self.assertIsNone(self.flow.target(self.sup,ControlCommand(0,.25),z,1.))
    def test_steering_relief_is_phased_and_never_reverses(self):
        inside=q(1.,.14);outer=q(1.,.21);old=q(.904,.16)
        def goal(t,gap=.10):return steering_goal(.34,1,inside,outer,old,1.,t,gap)
        self.assertEqual(goal(.1),.34)
        self.assertLess(goal(.6),goal(.3));self.assertGreater(goal(.6),0)
        self.assertEqual(goal(.6,.06),.34)
        self.assertAlmostEqual(steering_goal(-.34,-1,inside,outer,old,1.,.6,.10),-goal(.6))

    def test_current_command_and_legacy_subthreshold_comparison(self):
        from racing.field.angled_race import AngledController,AngledSupervisorParams
        from racing.field.angled_pace import PacedSupervisor
        from racing.fusion.params import FusionParams
        from dataclasses import replace
        p=FusionParams();p.vehicle=replace(p.vehicle,max_steering_rad=.384)
        def make(enabled):
            plan=SegmentFastPacePlan(straight_pct=100,corner_pct=80,corner_flow=enabled)
            sup=PacedSupervisor(AngledController(p),AngledSupervisorParams(front_stop_m=.17,v_max_mps=.6),plan)
            sup.inner._turn_started=0.;sup.inner._exit_count=0
            sup.inner.debug=S(mode='ANGLED_CORNER',turn_dir=1,opening_side=1,near_wall=0)
            sup._pace_recent_pct=80.;return sup
        old,new=make(0),make(1)
        for i in range(6):
            now=1.+i*.096;z=SensorData(q(now,.6),q(now,.9),q(now,.2));cmd=ControlCommand(.25,.25)
            a=old._phased_corner(cmd,z,now);b=new._phased_corner(cmd,z,now)
        self.assertEqual(a[1],'corner_uncertain')
        self.assertGreater(b[0],50.)
        self.assertIn('steering_below_70pct',new._corner_limits)
        new.inner._segment_c6=True;new.inner._segment_c6_relaxed=True
        bad=SensorData(q(2.,.6),q(2.,None),q(2.,.2))
        held=new._phased_corner(cmd,bad,2.)
        self.assertEqual(held,(25.,'segment_c6_exit_align',False))

    def test_snapshot_preserves_dirty_untracked_config_and_detects_changes(self):
        import tempfile,json
        from pathlib import Path
        from unittest.mock import patch
        from scripts.preserve_pi_trial import preserve,hashes
        with tempfile.TemporaryDirectory() as root:
            src=Path(root)/'source';src.mkdir();(src/'.git').mkdir()
            (src/'local.py').write_text('dirty code')
            (src/'measurements.json').write_text('{"actual":true}')
            dest=Path(root)/'safe'
            with patch('scripts.preserve_pi_trial.subprocess.check_output',side_effect=[' M local.py\n?? measurements.json','abcdef']):
                self.assertEqual(preserve(src,dest),2)
            saved=json.loads((dest/'SNAPSHOT.json').read_text())
            self.assertEqual(hashes(dest),saved['files'])
            (dest/'local.py').write_text('changed')
            self.assertNotEqual(hashes(dest),saved['files'])
