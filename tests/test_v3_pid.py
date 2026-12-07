import unittest,math
from types import SimpleNamespace
from pathlib import Path
from dataclasses import replace
from racing.field.v3_pid_control import PIDTune,Feedback,CoursePID,V3EntryPace,FRONT_TERMINAL_CAP_M,STRAIGHT_FRONT_TERMINAL_CAP_M,race_front_terminal_m
from racing.field.v2_trial import run,resolve
from racing.field.supervisor import SupervisorStop
from racing.field.angled_pace import V23PacePlan
from racing.interfaces import ControlCommand
from test_v2_field import settings,z,Recorder
from racing.field.hardware import open_hardware

class PIDTests(unittest.TestCase):
    def setUp(self):
        self.p,self.hw,self.sp,self.smap,_=settings()
        self.pace=V23PacePlan(straight_pct=100,corner_pct=80)
    def controller(self,tune=None):
        c=CoursePID(self.p,self.sp,self.pace,50,tune);c.entry.normal_started=True;return c
    def test_tuning_validation_and_soft_memory(self):
        for kw in ({'kp':float('nan')},{'exit_frac':.9},{'steer_rate':10},{'corner_overrides':{'C7':{}}},{'corner_overrides':{'C1':{'turn_frac':.2}}}):
            with self.assertRaises(ValueError):PIDTune(**kw)
        t=PIDTune(corner_overrides={'C2':{'turn_frac':.65}})
        self.assertEqual(t.at(1,1).turn_frac,.65);self.assertEqual(t.at(1,-1).turn_frac,.8)
    def test_duplicate_pair_does_not_integrate_or_differentiate(self):
        f=Feedback();t=PIDTune(ki=.5);a=f.step('pair',.03,(1.,1.),t,.38)
        self.assertEqual(a,f.step('pair',.05,(1.,1.03),t,.38));self.assertEqual(f.i,0.)
        f.step('pair',.04,(1.1,1.13),t,.38);self.assertGreater(f.i,0.)
        f.step('arc',.02,(1.2,),t,.38);self.assertEqual(f.i,0.);self.assertEqual(f.d,0.)
    def test_straight_pid_sign_and_maximum_target(self):
        c=self.controller();cmd=c.step(z(1,l=.19,r=.15),1,80,0.)
        self.assertGreater(cmd.steering_rad,0);self.assertEqual(c.debug['target_pwm'],100.)
        self.assertGreater(cmd.motor_pwm,.8);self.assertLessEqual(cmd.motor_pwm,1.)
        c=self.controller();cmd=c.step(z(1,l=.15,r=.20),1,80,0.)
        self.assertLess(cmd.steering_rad,0)
    def test_front_timeout_uses_recent_real_only(self):
        c=self.controller();c.step(z(1),1,80,0.);cmd=c.step(z(1.1,f=None),1.1,80,0.)
        self.assertGreater(cmd.motor_pwm,.80)
        self.assertEqual(c.debug['front_limiter_reason'],'timeout_last_real')
        self.assertLessEqual(c._front_cap(z(1.3,f=None).front,1.3,100),30.)
        c=self.controller()
        self.assertLessEqual(c._front_cap(z(1,f=None).front,1,100),30.)
    def test_near_override_and_hard_front_stop(self):
        c=self.controller();cmd=c.step(z(1,l=.055,r=.20),1,60,0.)
        self.assertLess(cmd.steering_rad,0);self.assertLessEqual(cmd.motor_pwm,.70)
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'SIDE_CONTACT_LEFT|ANGLED_SIDE_STOP'):c.step(z(1,l=.029),1,60,0.)
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'FRONT_CLEARANCE|ANGLED_FRONT_STOP'):c.step(z(1,f=.14),1,100,0.)
    def test_side_thresholds_symmetric_and_detector_aligned(self):
        for side,sign in [('l',-1),('r',1)]:
            for gap in (.075,.045,.035):
                c=self.controller()
                cmd=c.step(z(1,**{side:gap}),1,60,0.)
                self.assertEqual(c.detector.c.near_m,.06)
                self.assertEqual(c.detector.c.contact_m,.03)
                self.assertEqual(c.detector.c.corner_outer_contact_m,.03)
                self.assertEqual(c.guard.sp.side_contact_m,.03)
                if gap<.06:
                    self.assertEqual(c.debug['state'],'NEAR')
                    self.assertGreater(sign*cmd.steering_rad,0.)
                    self.assertLessEqual(cmd.motor_pwm,.70)
                else:
                    self.assertNotEqual(c.debug['state'],'NEAR')
            c=self.controller()
            with self.assertRaisesRegex(SupervisorStop,'SIDE_CONTACT_|ANGLED_SIDE_STOP'):
                c.step(z(1,**{side:.029}),1,60,0.)
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'ANGLED_BOTH_NEAR'):
            c.step(z(1,l=.055,r=.055),1,60,0.)
        c=CoursePID(self.p,self.sp,self.pace,50)
        self.assertEqual(c.shadow.narrow.sp.side_contact_m,.024)
        self.assertEqual(c.detector.c.near_m,.09) # not changed before handoff
    def test_race_terminal_proportional_preserves_predictive_braking(self):
        c=self.controller()
        self.assertAlmostEqual(self.pace.budget(100)[1],.33905)
        c.guard._pace_budget(100)
        self.assertEqual(c.guard.sp.front_stop_m,FRONT_TERMINAL_CAP_M)
        self.assertAlmostEqual(c.guard.sp.v_max_mps,self.pace.budget(100)[0])
        self.assertAlmostEqual(c.guard.sp.front_age_credit_s,self.pace.budget(100)[2])
        for duty in range(25,101):
            c.guard._pace_budget(duty)
            self.assertAlmostEqual(c.guard.sp.front_stop_m, .15*self.pace.budget(max(30,duty))[1]/self.pace.budget(100)[1])
        self.assertAlmostEqual(race_front_terminal_m(self.pace,30),.0502381654623212)
        self.assertAlmostEqual(race_front_terminal_m(self.pace,80),.117482672172246)
        self.assertAlmostEqual(race_front_terminal_m(replace(self.pace,straight_pct=80,corner_pct=60),80),.117482672172246)
        c=self.controller()
        cmd=c.step(z(1,f=.3236),1,100,0.)
        self.assertLess(cmd.motor_pwm,.8)
        self.assertEqual(c.debug['stop_threshold_m'],.15)
        self.assertEqual(c.guard.sp.side_contact_m,.03)
        self.assertAlmostEqual(c.detector.p.speed.front_stop_m,race_front_terminal_m(self.pace,30))
        self.assertAlmostEqual(self.p.speed.front_stop_m,self.sp.front_stop_m)
        for duty in (30,50,80,100):
            threshold=race_front_terminal_m(self.pace,duty)
            c=self.controller()
            c.guard.apply(ControlCommand(.25,0),z(1,f=threshold+.001),1,duty)
            c=self.controller()
            with self.assertRaisesRegex(SupervisorStop,"FRONT_CLEARANCE"):
                c.guard.apply(ControlCommand(.25,0),z(1,f=threshold-.001),1,duty)
    def test_straight_only_terminal_curve_and_phase_switch(self):
        c=self.controller()
        c.step(z(1,f=.90),1,80,0.)
        self.assertEqual(c.debug['state'],'STRAIGHT')
        self.assertTrue(c.guard.straight_phase)
        self.assertTrue(c.debug['straight_terminal'])
        for duty in range(25,101):
            c.guard._pace_budget(duty)
            self.assertAlmostEqual(c.guard.sp.front_stop_m,.6*race_front_terminal_m(self.pace,duty))
            self.assertAlmostEqual(c.guard.sp.v_max_mps,self.pace.budget(max(30,duty))[0])
        self.assertEqual(c.guard.sp.front_stop_m,STRAIGHT_FRONT_TERMINAL_CAP_M)
        for duty in (30,50,80,100):
            threshold=race_front_terminal_m(self.pace,duty,straight=True)
            probe=self.controller();probe.guard.straight_phase=True
            probe.guard.apply(ControlCommand(.25,0),z(1,f=threshold+.001),1,duty)
            probe=self.controller();probe.guard.straight_phase=True
            with self.assertRaisesRegex(SupervisorStop,'FRONT_CLEARANCE'):
                probe.guard.apply(ControlCommand(.25,0),z(1,f=threshold-.001),1,duty)
        c.step(z(1.1,f=.60),1.1,80,0.)
        self.assertEqual(c.debug['state'],'APPROACH')
        self.assertFalse(c.guard.straight_phase)
        c.guard._pace_budget(100)
        self.assertEqual(c.guard.sp.front_stop_m,FRONT_TERMINAL_CAP_M)
        c=self.controller();c.step(z(1,f=.90),1,80,0.)
        c.step(z(1.1,f=None),1.1,80,0.)
        self.assertEqual(c.debug['front_limiter_reason'],'timeout_last_real')
        self.assertGreater(c.debug['front_cap_pct'],30.)
        c=self.controller();c.step(z(1,f=.90),1,80,0.)
        c.step(z(1.1,l=.055),1.1,80,0.)
        self.assertFalse(c.guard.straight_phase)
        self.assertEqual(c.debug['state'],'NEAR')
    def test_nominal_caps_and_rapid_side_closing(self):
        c=self.controller();c.step(z(1,l=.35,r=.18),1,80,0.)
        self.assertEqual(c.debug['state'],'WALL_UNCERTAIN')
        self.assertEqual(c.debug['target_pwm'],80.)
        for side in ('l','r'):
            c=self.controller();c.step(z(1,**{side:.055}),1,80,0.)
            self.assertEqual(c.debug['target_pwm'],70.)
            c=self.controller();c.step(z(1,**{side:.10}),1,80,0.)
            c.step(z(1.1,**{side:.04}),1.1,70,0.)
            self.assertTrue(c.debug['side_closing_limited'])
            self.assertLessEqual(c.debug['target_pwm'],25.)
    def test_clock_and_entry(self):
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'ECHO_CLOCK'):c.step(z(2),1)
        c=CoursePID(self.p,self.sp,self.pace,50)
        for i in range(5):c.step(z(10+i*.096),10+i*.096)
        self.assertFalse(c.entry.normal_started);self.assertEqual(c.shadow.entry.state,'ENTRY_PAIR')
    def test_opt_in_entry100_validation(self):
        a=SimpleNamespace(profile='V2-MAX',entry=100,straight=100,corner=80,measurements=Path('tests/fixtures/v2_synthetic.json'),pc_fake=True,drive=False,accept_estimated=True,evidence=None)
        with self.assertRaisesRegex(ValueError,'invalid duty caps'):resolve(a)
        self.assertEqual(resolve(a,allow_entry100=True)[5],100)
        a.straight=80
        with self.assertRaisesRegex(ValueError,'invalid duty caps'):resolve(a,allow_entry100=True)
        c=CoursePID(self.p,self.sp,self.pace,100)
        self.assertTrue(c.shadow.v3_entry_boost)
        self.assertEqual(c.shadow.entry_pace.cap,100)
        old=CoursePID(self.p,self.sp,self.pace,50)
        self.assertFalse(old.shadow.v3_entry_boost)
    def test_verified_launch_ramps_and_keeps_braking(self):
        e=V3EntryPace(self.pace);duty=0.
        for i in range(10):
            now=1.+.1*i
            cmd=e.command(ControlCommand(.30,0.),z(now,l=.085,r=.092,f=.95),now,duty,False,narrow=True)
            self.assertLessEqual(cmd.motor_pwm*100,max(30.,duty+15.00001))
            duty=cmd.motor_pwm*100
        self.assertAlmostEqual(duty,100.)
        self.assertEqual(e.reason,'verified_launch')
        e=V3EntryPace(self.pace)
        for i in range(5):
            now=1.+.1*i
            cmd=e.command(ControlCommand(.30,0.),z(now,l=.035,r=.092,f=.95),now,30,False,narrow=True)
            self.assertLessEqual(cmd.motor_pwm,.30)
        e=V3EntryPace(self.pace)
        self.assertEqual(e.command(ControlCommand(0.,0.),z(1),1,30,False,narrow=True).motor_pwm,0.)
        e=V3EntryPace(self.pace)
        self.assertEqual(e.command(ControlCommand(.3,0.),z(1,f=.10),1,100,False,narrow=True).motor_pwm,0.)
        self.assertEqual(e.stop_reason,'entry_high_speed_clearance')
        e=V3EntryPace(self.pace)
        self.assertLessEqual(e.command(ControlCommand(.3,0.),z(1,f=None),1,30,False,narrow=True).motor_pwm,.30)
    def test_launch_no_pair_distance_difference_gate(self):
        pace=replace(self.pace,straight_pct=80,corner_pct=60)
        for l,r in ((.094,.074),(.12,.07),(.07,.13)):
            e=V3EntryPace(pace,80);duty=30.
            for i in range(6):
                now=1.+i*.1
                cmd=e.command(ControlCommand(.30,0.),z(now,l=l,r=r,f=.95),now,duty,False,narrow=True)
                duty=cmd.motor_pwm*100
            self.assertAlmostEqual(duty,80.)
        e=V3EntryPace(pace,80)
        self.assertEqual(e.command(ControlCommand(.3,0.),z(1,l=.059,r=.12),1,30,False,narrow=True).motor_pwm,.30)
        e=V3EntryPace(pace,80)
        self.assertEqual(e.command(ControlCommand(.3,.13),z(1,l=.094,r=.074),1,30,False,narrow=True).motor_pwm,.30)
    def test_approach_dropout_never_reaccelerates(self):
        c=self.controller();c.approach_dir=1;c.approach_at=1.
        cmd=c.step(z(1.1,l=.33,r=.19,f=.92),1.1,60,0.)
        self.assertTrue(c.debug['approach_hold'])
        self.assertEqual(c.debug['state'],'APPROACH_HOLD')
        self.assertLessEqual(cmd.motor_pwm,.45)
        self.assertGreaterEqual(cmd.steering_rad,0.)
        self.assertFalse(c.guard.straight_phase)
    def test_approach_hold_release_with_distinct_stable_pairs(self):
        c=self.controller();c.approach_dir=1;c.approach_at=1.
        for i in range(8):
            now=1.1+i*.1
            cmd=c.step(z(now),now,45,0.)
            if now<1.7:self.assertTrue(c.debug['approach_hold'])
        self.assertFalse(c.debug['approach_hold'])
        self.assertEqual(c.debug['state'],'STRAIGHT')
    def test_approach_hold_unresolved_stops(self):
        c=self.controller();c.approach_dir=1;c.approach_at=1.
        with self.assertRaisesRegex(SupervisorStop,'V3_APPROACH_UNRESOLVED'):
            c.step(z(2.3,l=.33,r=.19,f=.92),2.3,45,0.)
    def test_entry100_integration_before_opening(self):
        c=CoursePID(self.p,self.sp,self.pace,100);duty=wheel=0.
        for i in range(15):
            now=10.+i*.096
            cmd=c.step(z(now,l=.085,r=.092,f=.95),now,duty,wheel)
            duty=cmd.motor_pwm*100;wheel=cmd.steering_rad
        self.assertEqual(c.shadow.entry.state,'ENTRY_PAIR')
        self.assertFalse(c.entry.normal_started)
        self.assertAlmostEqual(duty,100.)
        self.assertEqual(c.debug['entry_pwm_reason'],'verified_launch')
    def test_entry80_integration_before_opening(self):
        pace=replace(self.pace,straight_pct=80,corner_pct=60)
        c=CoursePID(self.p,self.sp,pace,80);duty=wheel=0.
        self.assertTrue(c.shadow.v3_entry_boost)
        for i in range(15):
            now=10.+i*.096
            cmd=c.step(z(now,l=.085,r=.092,f=.95),now,duty,wheel)
            duty=cmd.motor_pwm*100;wheel=cmd.steering_rad
            self.assertLessEqual(duty,80.)
        self.assertEqual(c.shadow.entry.state,'ENTRY_PAIR')
        self.assertFalse(c.entry.normal_started)
        self.assertAlmostEqual(duty,80.)
        self.assertEqual(c.debug['entry_pwm_reason'],'verified_launch')
        e=V3EntryPace(pace,80)
        self.assertEqual(e.command(ControlCommand(0.,0.),z(1),1,30,False,narrow=True).motor_pwm,0.)
        e=V3EntryPace(pace,80)
        self.assertEqual(e.command(ControlCommand(.3,0.),z(1,f=.10),1,80,False,narrow=True).motor_pwm,0.)
        e=V3EntryPace(pace,80)
        self.assertLessEqual(e.command(ControlCommand(.3,0.),z(1,f=None),1,30,False,narrow=True).motor_pwm,.30)
        with self.assertRaises(ValueError):V3EntryPace(pace,100)
    def test_c5_real_opening_preview_and_cap(self):
        c=self.controller();c.corner=4
        c.step(z(1,l=.20,r=.16,f=.94),1,65,0.)
        cmd=c.step(z(1.1,l=.19,r=.665,f=.94),1.1,69,0.)
        self.assertTrue(c.debug['c5_preview'])
        self.assertLess(cmd.steering_rad,0.)
        self.assertLessEqual(cmd.motor_pwm,.45)
        cmd=c.step(z(1.2,l=.163,r=None,f=.94),1.2,45,cmd.steering_rad)
        self.assertLessEqual(cmd.motor_pwm,.45)
        self.assertLess(cmd.steering_rad,0.)
        other=self.controller();other.corner=2
        other.step(z(1,l=.20,r=.16,f=.94),1,65,0.)
        other.step(z(1.1,l=.19,r=.665,f=.94),1.1,69,0.)
        self.assertFalse(other.debug['c5_preview'])
        no_pair=self.controller();no_pair.corner=4
        no_pair.step(z(1,l=.20,r=.665,f=.94),1,65,0.)
        self.assertFalse(no_pair.debug['c5_preview'])
    def test_no_turn_on_memory_alone(self):
        c=self.controller();c.corner=4;cmd=c.step(z(1,f=.85),1,40,0.)
        self.assertEqual(c.debug['observed_direction'],0);self.assertEqual(c.debug['lead'],0);self.assertAlmostEqual(cmd.steering_rad,0.,places=5)
    def test_fake_runner_never_leaves_motor_on(self):
        hw=open_hardware(True,dry=False,motor=True,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.);rec=Recorder(hw.clock)
        try:
            result=run(hw,rec,self.p,self.hw,self.sp,self.smap,replace(self.pace,straight_pct=60,corner_pct=50),30,1,controller_factory=CoursePID,controller_name='v3pid')
            self.assertEqual(result['end_reason'],'time_limit');self.assertEqual(hw.world.duty,0)
        finally:hw.close()
