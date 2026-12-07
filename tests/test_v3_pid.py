import unittest,math
from dataclasses import replace
from racing.field.v3_pid_control import PIDTune,Feedback,CoursePID,FRONT_TERMINAL_CAP_M
from racing.field.v2_trial import run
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
    def test_front_timeout_no_high_target(self):
        c=self.controller();c.step(z(1),1,80,0.);cmd=c.step(z(1.1,f=None),1.1,80,0.)
        self.assertLessEqual(cmd.motor_pwm,.30)
    def test_near_override_and_hard_front_stop(self):
        c=self.controller();cmd=c.step(z(1,l=.075,r=.20),1,60,0.)
        self.assertLess(cmd.steering_rad,0);self.assertLessEqual(cmd.motor_pwm,.25)
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'SIDE_CONTACT_LEFT|ANGLED_SIDE_STOP'):c.step(z(1,l=.035),1,60,0.)
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'FRONT_CLEARANCE|ANGLED_FRONT_STOP'):c.step(z(1,f=.14),1,100,0.)
    def test_race_terminal_cap_preserves_predictive_braking(self):
        c=self.controller()
        self.assertAlmostEqual(self.pace.budget(100)[1],.33905)
        c.guard._pace_budget(100)
        self.assertEqual(c.guard.sp.front_stop_m,FRONT_TERMINAL_CAP_M)
        self.assertAlmostEqual(c.guard.sp.v_max_mps,self.pace.budget(100)[0])
        self.assertAlmostEqual(c.guard.sp.front_age_credit_s,self.pace.budget(100)[2])
        c.guard._pace_budget(30)
        self.assertAlmostEqual(c.guard.sp.front_stop_m,self.pace.budget(30)[1])
        c=self.controller()
        cmd=c.step(z(1,f=.3236),1,100,0.)
        self.assertLess(cmd.motor_pwm,.8)
        self.assertEqual(c.debug['stop_threshold_m'],.15)
        self.assertEqual(c.guard.sp.side_contact_m,.05)
    def test_clock_and_entry(self):
        c=self.controller()
        with self.assertRaisesRegex(SupervisorStop,'ECHO_CLOCK'):c.step(z(2),1)
        c=CoursePID(self.p,self.sp,self.pace,50)
        for i in range(5):c.step(z(10+i*.096),10+i*.096)
        self.assertFalse(c.entry.normal_started);self.assertEqual(c.shadow.entry.state,'ENTRY_PAIR')
    def test_no_turn_on_memory_alone(self):
        c=self.controller();c.corner=4;cmd=c.step(z(1,f=.85),1,40,0.)
        self.assertEqual(c.debug['observed_direction'],0);self.assertEqual(c.debug['lead'],0);self.assertAlmostEqual(cmd.steering_rad,0.,places=5)
    def test_fake_runner_never_leaves_motor_on(self):
        hw=open_hardware(True,dry=False,motor=True,sensors=('left','front','right'),camera=False,hw=self.hw,max_range_m=1.);rec=Recorder(hw.clock)
        try:
            result=run(hw,rec,self.p,self.hw,self.sp,self.smap,replace(self.pace,straight_pct=60,corner_pct=50),30,1,controller_factory=CoursePID,controller_name='v3pid')
            self.assertEqual(result['end_reason'],'time_limit');self.assertEqual(hw.world.duty,0)
        finally:hw.close()
