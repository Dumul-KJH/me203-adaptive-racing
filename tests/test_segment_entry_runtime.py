"""One-shot entry, independent safety and local synchronization tests."""
import unittest
from types import SimpleNamespace

from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData
from racing.field.segment_entry import EntrySync
from racing.field.segment_narrow_entry import NARROW_RAW_MIN, NarrowEntryController
from racing.field.segment_entry_probe import probe
from racing.field.hardware import open_fake

try:
    import numpy as np
    import scipy
except ImportError:
    np=None

if np is not None:
    from racing.field.segment_runtime import ProposalSafety, straight_prior, EntryRacelineShadow, EntryPace, straight_consensus, posterior_speed_cap
    from racing.simulation.segment_closed_loop import LocalMap, Reference
    from racing.simulation.measured_track import Dimensions
    from racing.simulation.segment_raceline import generate
    from racing.field.angled_race import AngledSupervisorParams
    from racing.field.angled_pace import FastPacePlan
    from racing.fusion.params import FusionParams


def echo(t,l=.16,r=.17,f=.75):
    def sample(v):
        return RangeSample(t,RangeStatus.OK,v) if v is not None else RangeSample(t,RangeStatus.TIMEOUT)
    return SensorData(sample(l),sample(f),sample(r))


class EntryTests(unittest.TestCase):
    def release(self):
        e=EntrySync()
        e.feed(echo(1.),1.)
        self.assertEqual(e.feed(echo(1.1),1.1).state,"ENTRY_PAIR")
        return e

    def test_full_sequence_one_shot(self):
        e=self.release()
        self.assertEqual(e.feed(echo(1.2,l=None),1.2).state,"ENTRY_PAIR")
        self.assertEqual(e.feed(echo(1.3,l=.65),1.3).state,"ENTRY_OPEN")
        for t in (1.4,1.5):
            self.assertEqual(e.feed(echo(t),t).state,"ENTRY_OPEN")
        self.assertTrue(e.feed(echo(1.6),1.6).anchor_candidate)
        self.assertFalse(e.accept_registration(False))
        self.assertTrue(e.accept_registration(True))
        self.assertEqual(e.feed(echo(1.7,l=None),1.7).state,"TRACKING")
        self.assertFalse(e.accept_registration(True))

    def test_invocation_and_initial_sensor_readiness(self):
        e=EntrySync()
        self.assertEqual(e.feed(echo(1.),1.).state,"START_READY")
        self.assertEqual(e.feed(echo(1.1),1.1).state,"ENTRY_PAIR")
        e=EntrySync()
        for i in range(23):
            t=1.+i*.1
            result=e.feed(echo(t,l=None),t)
        self.assertEqual(result.reason,"initial_pair_unconfirmed")

    def test_repeated_samples_do_not_count(self):
        e=self.release()
        a=echo(1.2,l=None)
        for t in (1.2,1.23,1.26,1.29):
            self.assertEqual(e.feed(a,t).state,"ENTRY_PAIR")
        self.assertEqual(e.feed(echo(1.3,l=None),1.3).state,"ENTRY_OPEN")

    def test_right_wall_loss_breaks_confirmation(self):
        e=self.release()
        e.feed(echo(1.2,l=None),1.2)
        e.feed(echo(1.3,l=None,r=None),1.3)
        self.assertEqual(e.feed(echo(1.4,l=None),1.4).state,"ENTRY_PAIR")

    def test_initial_pair_alone_never_handoffs(self):
        e=self.release()
        for i in range(1,20):
            t=1.1+i*.1
            self.assertFalse(e.feed(echo(t),t).anchor_candidate)

    def test_narrow_pair_and_one_shot_restore(self):
        e=EntrySync()
        self.assertEqual(e.feed(echo(1.,l=.035,r=.042),1.).state,"START_READY")
        self.assertEqual(e.feed(echo(1.1,l=.035,r=.042),1.1).state,"ENTRY_PAIR")
        e.feed(echo(1.2,l=None,r=.042),1.2)
        self.assertEqual(e.feed(echo(1.3,l=None,r=.042),1.3).state,"ENTRY_OPEN")
        for t in (1.4,1.5,1.6):
            self.assertFalse(e.feed(echo(t,l=.035,r=.042),t).anchor_candidate)
        for t in (1.7,1.8,1.9):
            out=e.feed(echo(t),t)
        self.assertTrue(out.anchor_candidate)
        self.assertTrue(e.accept_registration(True))
        self.assertEqual(e.feed(echo(2.,l=None,r=.04),2.).state,"TRACKING")

    def test_below_raw_floor_never_arms(self):
        e=EntrySync()
        for t in (1.,1.1,1.2):
            out=e.feed(echo(t,l=.015,r=.04),t)
        self.assertEqual(out.state,"START_READY")

    def test_fake_straight_probe_never_registers(self):
        hw=open_fake(dry=True,sensors=("left","front","right"),camera=False,motor=False,max_range_m=1.)
        try:
            r=probe(hw.sonar,hw.clock,max_seconds=1.,echo=lambda *a:None)
            self.assertNotEqual(r["final_state"],"SYNC_CANDIDATE")
            self.assertFalse(r["actuation_enabled"])
            self.assertFalse(r["map_registered"])
            self.assertIsNone(hw.car)
        finally:
            hw.close()


@unittest.skipIf(np is None,"NumPy/SciPy required")
class RuntimeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=LocalMap(Dimensions(width=.42))
        cls.ref=Reference(generate(margin=.075))

    def params(self):
        return AngledSupervisorParams(front_stop_m=.15,v_max_mps=.60,
                                     front_reliable_range_m=1.,front_age_credit_s=.08)

    def test_safety_latches_no_timeout_free_space(self):
        g=ProposalSafety(self.params(),.384)
        cmd=ControlCommand(.25,.02)
        out,why=g.check(echo(1.,f=None),1.,cmd,True)
        self.assertEqual(why,"front_unknown")
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(g.check(echo(1.1),1.1,cmd,True)[0].motor_pwm,0.)

    def test_guard_close_side_and_speed(self):
        for sensors,cmd,reason in [(echo(1.,r=.04),ControlCommand(.25,0.),"side_contact_right"),
                                   (echo(1.),ControlCommand(.31,0.),"command_outside_low_speed_envelope"),
                                   (echo(1.,f=.12),ControlCommand(.25,0.),"front_clearance")]:
            g=ProposalSafety(self.params(),.384)
            out,why=g.check(sensors,1.,cmd,True)
            self.assertEqual(why,reason)
            self.assertEqual(out.motor_pwm,0.)

    def test_straight_prior_never_uses_timeout_as_range(self):
        prior,reason=straight_prior(self.model,echo(1.,f=None),1.)
        self.assertIsNone(prior)
        self.assertEqual(reason,"missing_or_stale_echo")

    def test_initial_readiness_and_invalid_command_are_zero(self):
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params())
        out=x.step(echo(1.),1.)
        self.assertEqual(out.state,"START_READY")
        self.assertEqual(out.guarded.motor_pwm,0.)
        self.assertFalse(out.actuation_enabled)
        out=x.step(echo(1.1),1.1,previous_duty=80.)
        self.assertEqual(out.state,"STOP")
        self.assertEqual(out.guarded.motor_pwm,0.)

    def test_prior_if_accepted_stays_in_post_c6_band(self):
        a,b=self.model.table.bounds["6:after"]
        accepted=0
        for s in np.linspace(a+.05,b-.1,16):
            q=np.asarray([[s,0.,0.,1.]])
            z=[self.model.table.expected(q,j)[0] for j in range(3)]
            if not all(np.isfinite(z)):
                continue
            prior,reason=straight_prior(self.model,echo(1.,float(z[0]),float(z[2]),float(z[1])),1.)
            if prior is not None:
                states,w=prior
                self.assertGreaterEqual(states[:,0].min(),a-.081)
                self.assertLessEqual(states[:,0].max(),b+.001)
                self.assertAlmostEqual(float(w.sum()),1.)
                accepted+=1
        # No assumption that all poses are observable; at least one local
        # candidate must be possible on the nominal closed straight.
        self.assertGreater(accepted,0)

    def test_entry_pace_preserves_steering_and_stop(self):
        pace=EntryPace(80,FastPacePlan(straight_pct=80,corner_pct=50))
        base=ControlCommand(.30,.03)
        cmd=pace.command(base,echo(1.,f=.9),1.,30.,False)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertEqual(cmd.steering_rad,base.steering_rad)
        self.assertLessEqual(cmd.motor_pwm,.80)
        stop=pace.command(ControlCommand(0.,0.),echo(1.03,f=.9),1.03,35.,False)
        self.assertEqual(stop.motor_pwm,0.)
        self.assertTrue(pace.stop_reason)

    def test_entry_pace_timeout_is_not_clearance(self):
        pace=EntryPace(80,FastPacePlan(straight_pct=80,corner_pct=50))
        base=ControlCommand(.30,0.)
        self.assertEqual(pace.command(base,echo(1.,f=None),1.,80.,False).motor_pwm,0.)
        self.assertEqual(pace.command(base,echo(1.03,f=.9),1.03,30.,False).motor_pwm,0.)

    def test_recent_high_duty_budget_survives_slow_command(self):
        pace=FastPacePlan(straight_pct=100,corner_pct=60)
        guard=ProposalSafety(self.params(),.384,100,pace)
        cmd=ControlCommand(.30,0.)
        out,reason=guard.check(echo(1.,f=.25),1.,cmd,True,previous_duty=100.)
        self.assertEqual(out.motor_pwm,0.)
        self.assertEqual(reason,"front_clearance")

    def test_narrow_runtime_can_move_without_normal_9cm_floor(self):
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params())
        x.step(echo(1.,l=.035,r=.042),1.)
        out=x.step(echo(1.1,l=.035,r=.042),1.1)
        self.assertEqual(out.state,"ENTRY_PAIR")
        self.assertGreater(out.guarded.motor_pwm,0.)
        self.assertAlmostEqual(out.guarded.steering_rad,0.,delta=.02)
        out=x.step(echo(1.2,l=.015,r=.042),1.2,previous_duty=30.)
        self.assertEqual(out.guarded.motor_pwm,0.)

    def test_narrow_pace_is_bounded_by_balance_and_clearance(self):
        pace=EntryPace(80,FastPacePlan(straight_pct=80,corner_pct=50))
        base=ControlCommand(.30,0.)
        cmd=pace.command(base,echo(1.,l=.035,r=.042,f=.9),1.,30.,False,narrow=True)
        self.assertEqual(cmd.motor_pwm,.30)
        cmd=pace.command(base,echo(1.1,l=.07,r=.077,f=.9),1.1,30.,False,narrow=True)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertLessEqual(cmd.motor_pwm,.50)
        cmd=pace.command(base,echo(1.2,l=.07,r=.077,f=.9),1.2,30.,False,narrow=False)
        self.assertEqual(cmd.motor_pwm,.30)

    def test_recent_front_echo_timeout_holds_without_acceleration(self):
        guard=ProposalSafety(self.params(),.384,80,FastPacePlan(straight_pct=80,corner_pct=50))
        self.assertEqual(guard.check(echo(1.,f=.8),1.,ControlCommand(.5,0.),True,50.)[0].motor_pwm,.5)
        cmd,reason=guard.check(echo(1.1,f=None),1.1,ControlCommand(.8,0.),True,50.)
        self.assertEqual(reason,"front_held_no_acceleration")
        self.assertLessEqual(cmd.motor_pwm,.5)

    def test_map_timeout_bridge_opt_in_and_does_not_override_real_close(self):
        guard=ProposalSafety(self.params(),.384,80,FastPacePlan(straight_pct=80,corner_pct=50))
        cmd,reason=guard.check(echo(1.,f=None),1.,ControlCommand(.8,0.),True,30.,
                               lambda duty:(True,"nominal"))
        self.assertEqual(reason,"simulated_map_timeout")
        self.assertEqual(cmd.motor_pwm,.3)
        cmd,reason=guard.check(echo(1.1,f=.09),1.1,ControlCommand(.3,0.),True,30.,
                               lambda duty:(True,"nominal"))
        self.assertEqual(reason,"front_clearance")
        self.assertEqual(cmd.motor_pwm,0.)

    def test_map_timeout_bridge_rejects_failed_prediction(self):
        guard=ProposalSafety(self.params(),.384)
        cmd,reason=guard.check(echo(1.,f=None),1.,ControlCommand(.25,0.),True,25.,
                               lambda duty:(False,"predicted_braking_gap"))
        self.assertEqual(reason,"map_timeout_predicted_braking_gap")
        self.assertEqual(cmd.motor_pwm,0.)

    def test_near_recovery_keeps_nine_cm_trigger_and_five_cm_stop(self):
        for name,direction in (("left",-1),("right",1)):
            z=echo(1.,l=.08 if name=="left" else .17,r=.08 if name=="right" else .17)
            base=ControlCommand(.30,-direction*.05)
            guard=ProposalSafety(self.params(),.384)
            cmd,reason=guard.check(z,1.,base,True,30.)
            self.assertEqual(reason,"near_side_"+name)
            self.assertEqual(cmd.motor_pwm,0.)
            guard=ProposalSafety(self.params(),.384)
            calls=[]
            def recovery(angle,duty):
                calls.append((angle,duty))
                return True,"nominal"
            cmd,reason=guard.check(z,1.,base,True,30.,recovery_guard=recovery)
            self.assertEqual(reason,"simulated_near_recovery")
            self.assertGreater(direction*cmd.steering_rad,0.)
            self.assertLessEqual(cmd.motor_pwm,.30)
            self.assertTrue(calls)
            guard=ProposalSafety(self.params(),.384)
            cmd,reason=guard.check(echo(1.,l=.04),1.,base,True,30.,recovery_guard=recovery)
            self.assertEqual(reason,"side_contact_left")
            self.assertEqual(cmd.motor_pwm,0.)

    def test_side_recovery_requires_model_approval(self):
        guard=ProposalSafety(self.params(),.384)
        base=ControlCommand(.30,0.)
        cmd,reason=guard.check(echo(1.,l=None,r=None),1.,base,True,30.,
                               recovery_guard=lambda a,d:(False,"no_side_localization"))
        self.assertEqual(reason,"side_recovery_no_side_localization")
        self.assertEqual(cmd.motor_pwm,0.)

    def test_straight_consensus_preserves_longitudinal_uncertainty(self):
        # Same long straight, broad progression, small lateral/yaw error.
        p=np.array([[2.5,.01,.02,1.],[3.1,.01,.02,1.]])
        f=SimpleNamespace(p=p.copy(),w=np.array([.5,.5]))
        a=straight_consensus(self.model,f)
        self.assertIsNotNone(a)
        self.assertLess(a,0.)
        np.testing.assert_array_equal(f.p,p)
        # A posterior straddling a bend cannot use straight-only control.
        f.p[0,0]=1.0
        self.assertIsNone(straight_consensus(self.model,f))

    def test_posterior_speed_cap_anticipates_lower_upcoming_limit(self):
        plan=np.full(self.ref.n,1.1)
        lo=round(2.3/self.model.total*self.ref.n)
        hi=round(2.6/self.model.total*self.ref.n)
        plan[lo:hi]=.317
        f=SimpleNamespace(p=np.array([[2.0,0.,0.,1.],[2.1,0.,0.,1.]]),
                          w=np.array([.5,.5]))
        cap=posterior_speed_cap(self.model,self.ref,f,plan,1.1)
        self.assertLess(cap,1.1)
        self.assertGreaterEqual(cap,.317)

    def test_field_pace_uses_supplied_measured_budget_without_map_override(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50,speed30_mps=.33,
                          cycle_s=.11,read_p95_s=.05)
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                             entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace)
        self.assertIs(x.guard.pace,pace)
        self.assertIs(x.entry_pace.pace,pace)
        self.assertEqual(x.guard.cap,80)
        self.assertIsNone(x.simulation_timeout_guard)
        with self.assertRaisesRegex(ValueError,"simulated clearance"):
            EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace,
                simulation_timeout_guard=object())
        cmd,reason=x.guard.check(echo(1.,f=None),1.,ControlCommand(.6,0.),True,50.)
        self.assertEqual(cmd.motor_pwm,0.)
        self.assertEqual(reason,"high_speed_front_unknown")

    def test_field_pace_does_not_move_on_missing_front_at_start(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                             entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace)
        x.step(echo(1.,f=None),1.)
        cmd=x.step(echo(1.1,f=None),1.1)
        self.assertEqual(cmd.guarded.motor_pwm,0.)

    def test_field_entry_repeated_timeout_moves_and_survives_open(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                             entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace)
        x.step(echo(1.,l=.035,r=.042,f=None),1.)
        x.step(echo(1.1,l=.035,r=.042,f=None),1.1)
        out=x.step(echo(1.2,l=.035,r=.042,f=None),1.2)
        self.assertGreater(out.guarded.motor_pwm,0.,out.reason)
        out=x.step(echo(1.3,l=None,r=.17,f=None),1.3,30.)
        self.assertNotEqual(out.state,"STOP",out.reason)
        out=x.step(echo(1.4,l=None,r=.17,f=None),1.4,30.)
        self.assertEqual(out.state,"ENTRY_OPEN",out.reason)
        self.assertGreater(out.guarded.motor_pwm,0.,out.reason)
        self.assertGreaterEqual(x.narrow.sp.side_contact_m,.05)

    def test_field_entry_timeout_accelerates_only_on_distinct_confirmed_echoes(self):
        ep=EntryPace(50,FastPacePlan(straight_pct=80,corner_pct=50))
        cmd=ControlCommand(.30,0.)
        z=echo(1.,l=.16,r=.17,f=None)
        a=ep.command(cmd,z,1.,30.,False,allow_timeout=True)
        b=ep.command(cmd,z,1.03,30.,False,allow_timeout=True)
        self.assertEqual(a.motor_pwm,.30)
        self.assertEqual(b.motor_pwm,.30)
        c=ep.command(cmd,echo(1.1,l=.16,r=.17,f=None),1.1,30.,False,allow_timeout=True)
        self.assertGreater(c.motor_pwm,.30)

    def test_field_timeout_gate_does_not_override_real_close_or_fault(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        cmd=ControlCommand(.5,0.)
        g=ProposalSafety(self.params(),.384,80,pace)
        out,reason=g.check(echo(1.,f=None),1.,cmd,True,50.,field_timeout_guard=lambda d:(True,"map"))
        self.assertEqual(reason,"field_map_consistent_timeout")
        self.assertEqual(out.motor_pwm,.5)
        out,reason=g.check(echo(1.1,f=.07),1.1,cmd,True,50.,field_timeout_guard=lambda d:(True,"map"))
        self.assertEqual(reason,"front_clearance")
        self.assertEqual(out.motor_pwm,0.)
        g=ProposalSafety(self.params(),.384,80,pace)
        z=echo(1.)
        z=SensorData(z.left,RangeSample(1.,RangeStatus.INVALID),z.right)
        out,reason=g.check(z,1.,cmd,True,50.,field_timeout_guard=lambda d:(True,"map"))
        self.assertEqual(reason,"front_fault")
        self.assertEqual(out.motor_pwm,0.)

    def test_field_entry_a_fast_02_wide_left_transition_has_no_stop(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                             entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace)
        x.step(echo(1.,l=.035,r=.042,f=.91),1.)
        x.step(echo(1.1,l=.035,r=.042,f=.91),1.1)
        x.step(echo(1.2,l=.44,r=.13,f=.91),1.2,30.)
        out=x.step(echo(1.3,l=.44,r=.13,f=.91),1.3,30.)
        self.assertEqual(out.state,"ENTRY_OPEN",out.reason)
        for t,l,r,f in [(1.4,.41346,.10859,.91703),
                         (1.5,.38003,.13207,.89448),
                         (1.6,.35055,.18281,.85023)]:
            out=x.step(echo(t,l=l,r=r,f=f),t,50.)
            self.assertGreater(out.guarded.motor_pwm,0.,out.reason)
            self.assertEqual(out.state,"ENTRY_OPEN")
        # Actual terminal sensor readings, with the measured acquisition skew.
        z=SensorData(RangeSample(1.696,RangeStatus.OK,.30613847598840493),
                     RangeSample(1.632,RangeStatus.OK,.9068462094883216),
                     RangeSample(1.664,RangeStatus.OK,.1720638919987323))
        out=x.step(z,1.7,50.,-.01354)
        self.assertEqual(out.state,"ENTRY_OPEN",out.reason)
        self.assertGreater(out.guarded.motor_pwm,0.,out.reason)
        self.assertFalse(x.entry_pace.stop_reason)
        self.assertIsNone(x.filter)
        # Do not relax true front or side contact checks.
        out=x.step(echo(1.8,l=.306,r=.172,f=.07),1.8,50.)
        self.assertEqual(out.guarded.motor_pwm,0.)

    def test_a_fast_03_front_range_no_artificial_eighty_cm_gate(self):
        z=echo(1.,l=.18157751149442447,r=.19828589901999294,f=.9396755970121831)
        prior,reason=straight_prior(self.model,z,1.)
        self.assertNotEqual(reason,"not_clear_paired_corridor")
        self.assertIn(reason,("provisional_candidate","map_mismatch"))
        # Map agreement remains independently required.
        fake=SimpleNamespace(table=SimpleNamespace(bounds={"6:after":(0.,.78)},
                    expected=lambda states,j:np.full(len(states),(.1815775,.9396756,.1982859)[j])))
        prior,reason=straight_prior(fake,z,1.)
        self.assertIsNotNone(prior,reason)

    def test_a_fast_03_right_wide_after_open_uses_left_wall(self):
        from racing.interfaces import TrackState
        c=NarrowEntryController(FusionParams())
        c.open_confirmed=True
        z=SensorData(RangeSample(1.929,RangeStatus.OK,.15544965799131205),
                     RangeSample(1.961,RangeStatus.OK,.8379013229873635),
                     RangeSample(1.993,RangeStatus.OK,.7428345854978033))
        cmd=c.step(z,TrackState(2.),2.)
        self.assertEqual(c.debug.mode,"ENTRY_RETURN_LEFT")
        self.assertGreater(cmd.motor_pwm,0.)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertLess(cmd.steering_rad,0.)
        c.reset()
        self.assertEqual(c.step(z,TrackState(2.),2.).motor_pwm,0.)
        c.open_confirmed=True
        self.assertEqual(c.step(echo(2.1,l=.015,r=.74,f=.84),TrackState(2.1),2.1).motor_pwm,0.)

    def test_field_filter_starts_before_third_pair_without_forced_registration(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                            entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace)
        x.step(echo(1.),1.)
        x.step(echo(1.1),1.1)
        x.step(echo(1.2,l=None),1.2,30.)
        x.step(echo(1.3,l=None),1.3,30.)
        # Select a geometrically consistent actual model snapshot.
        a,b=self.model.table.bounds["6:after"]
        for progress in np.linspace(a+.05,b-.1,30):
            q=np.asarray([[progress,0.,0.,1.]])
            z=[self.model.table.expected(q,j)[0] for j in range(3)]
            if not all(np.isfinite(z)):
                continue
            sample=echo(1.4,l=float(z[0]),r=float(z[2]),f=float(z[1]))
            prior,_=straight_prior(self.model,sample,1.4)
            if prior is not None:
                break
        else:
            self.fail("no paired map snapshot")
        out=x.step(sample,1.4,30.)
        self.assertEqual(out.state,"ENTRY_OPEN",out.reason)
        self.assertIsNotNone(x.filter,out.reason)
        self.assertEqual(out.reason,"provisional_pose_initialized")
        self.assertFalse(x.entry.result().anchor_candidate)

    def test_a_fast_04_bounded_degraded_localization(self):
        from racing.field.segment_runtime import field_degraded_command
        mean=np.array([12.118887675728319,.004235174644285807,.22860317281988096,.6610511338257746])
        std=np.array([.016783668056630566,.0059312248389996915,.026397776852649407,.03159595644285479])
        pf=SimpleNamespace(lost=False,p=np.stack([mean,mean]),w=np.array([.5,.5]),
                           report=lambda _: (mean,std,np.zeros(2),0.))
        model=SimpleNamespace(pose=lambda p:(np.zeros((len(p),2)),np.zeros(len(p))))
        ref=SimpleNamespace(command=lambda *args:(.05664,.63))
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        z=SensorData(RangeSample(1.98,RangeStatus.OK,.13167564197397041),
                     RangeSample(1.916,RangeStatus.OK,.8999839799902247),
                     RangeSample(1.948,RangeStatus.OK,.2016181440312721))
        checks=[]
        def check(*args):
            checks.append(args)
            return True,"nominal"
        guard=SimpleNamespace(check=check)
        def run(sensors=z,last=1.97,history=None,map_guard=guard):
            return field_degraded_command(model,ref,pf,None,2.,sensors,
                 {0:1.88} if history is None else history,last,50.,.05664,.63,pace,map_guard)
        out,why=run()
        self.assertIsNotNone(out,why)
        self.assertEqual(why,"field_degraded_localization")
        self.assertAlmostEqual(out[0],.05664)
        from racing.field.segment_runtime import duty_for_speed
        self.assertLessEqual(duty_for_speed(out[1]),40.00001)
        self.assertEqual(checks[-1][3],50.)
        self.assertIsNone(run(last=1.6)[0])
        self.assertIsNone(run(history={})[0])
        self.assertIsNone(run(sensors=echo(2.,l=.04,f=.90))[0])
        self.assertIsNone(run(sensors=echo(2.,f=.07))[0])
        self.assertIsNone(run(map_guard=SimpleNamespace(check=lambda *a:(False,"predicted_braking_gap")))[0])

    def test_a_fast_05_curve_direction_bridge_uses_outer_wall(self):
        from racing.field.segment_runtime import field_degraded_command,upcoming_turn_consensus,duty_for_speed
        a=self.model.total
        # The observed progress is near the first left turn after wrap.
        states=np.array([[a+.57,0.,0.,.73],[a+.68,0.,0.,.73]])
        mean=states.mean(axis=0)
        std=np.array([.058,.008,.064,.072])
        pf=SimpleNamespace(lost=False,p=states,w=np.array([.5,.5]),
                           report=lambda _: (mean,std,np.zeros(2),0.))
        self.assertEqual(upcoming_turn_consensus(self.model,states),1)
        model=SimpleNamespace(total=a,pieces=self.model.pieces,
             pose=lambda p:(np.column_stack((p[:,0],p[:,1])),np.zeros(len(p))),
             table=SimpleNamespace(expected=lambda p,j:np.full(len(p),.16)))
        ref=SimpleNamespace(command=lambda pos,*args:(.02 if pos[0]<a+.62 else .34,.63))
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        z=echo(2.,l=.21071107399154698,r=.12565427701315457,f=.8893365740134413)
        guard=SimpleNamespace(check=lambda *args:(True,"nominal"))
        def run(sample=z,previous=.180104229,history=None,map_guard=guard):
            return field_degraded_command(model,ref,pf,None,2.,sample,
                {2:1.96} if history is None else history,1.967,50.,previous,.63,pace,map_guard)
        out,why=run()
        self.assertIsNotNone(out,why)
        self.assertEqual(why,"field_degraded_turn_feedback")
        self.assertGreater(out[0],0.)
        self.assertLessEqual(abs(out[0]-.180104229),.060001)
        self.assertLessEqual(duty_for_speed(out[1]),35.00001)
        # Changing only the inside range does not create a straight-centering correction.
        self.assertEqual(out,run(echo(2.,l=.28,r=.12565427701315457,f=.8893365740134413))[0])
        self.assertIsNone(run(history={0:1.96})[0])
        self.assertIsNone(run(previous=-.18)[0])
        self.assertIsNone(run(map_guard=SimpleNamespace(check=lambda *a:(False,"predicted_braking_gap")))[0])
        self.assertIsNone(run(echo(2.,l=.04,r=.125,f=.89))[0])

    def test_curve_observation_noise_preserves_map_support(self):
        from racing.simulation.segment_closed_loop import RollingFilter
        model=SimpleNamespace(table=SimpleNamespace(expected=lambda p,j:np.full(len(p),.15)))
        pf=RollingFilter(model,self.ref,42,count=64)
        pf.observe(0,.24)
        self.assertEqual(pf.stats["mismatch"],1)
        pf.observe(0,.24,transition=True)
        self.assertEqual(pf.stats["accepted"],1)
        pf.observe(0,.50,transition=True)
        self.assertEqual(pf.stats["mismatch"],2)

    def test_a_fast_06_degraded_accepts_recent_actual_front_on_timeout(self):
        from racing.field.segment_runtime import field_degraded_command,duty_for_speed
        mean=np.array([12.066292114492411,-.011221548478418646,.08413871684977865,.7128707239605584])
        std=np.array([.03937847137608917,.007838223279432949,.04333430637598837,.05429012980676538])
        pf=SimpleNamespace(lost=False,p=np.stack([mean,mean]),w=np.array([.5,.5]),
                           report=lambda _: (mean,std,np.zeros(2),0.))
        model=SimpleNamespace(pose=lambda p:(np.zeros((len(p),2)),np.zeros(len(p))))
        ref=SimpleNamespace(command=lambda *args:(.16518,.63))
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        z=SensorData(RangeSample(1.996,RangeStatus.OK,.2142256234856177),
                     RangeSample(1.932,RangeStatus.TIMEOUT),
                     RangeSample(1.964,RangeStatus.OK,.12445446298943352))
        guard=SimpleNamespace(check=lambda *args:(True,"nominal"))
        def run(last):
            return field_degraded_command(model,ref,pf,None,2.,z,
                {2:1.964,0:1.900},1.967,50.,.16518,.63,pace,guard,last)
        out,why=run(RangeSample(1.836,RangeStatus.OK,.8605897440208992))
        self.assertIsNotNone(out,why)
        self.assertLessEqual(duty_for_speed(out[1]),35.00001)
        self.assertIsNone(run(None)[0])
        self.assertIsNone(run(RangeSample(1.7,RangeStatus.OK,.86))[0])
        self.assertIsNone(run(RangeSample(1.836,RangeStatus.OK,.15))[0])

    def test_field_localization_pause_is_not_a_terminal_latch(self):
        guard=ProposalSafety(self.params(),.384,80,FastPacePlan(straight_pct=80,corner_pct=50))
        out,reason=guard.check(echo(1.,f=.86),1.,ControlCommand(0.,0.),False,50.,pause_uncertain=True)
        self.assertEqual(reason,"localization_pause")
        self.assertEqual(out.motor_pwm,0.)
        self.assertFalse(guard.latched)
        out,reason=guard.check(echo(1.1,f=.86),1.1,ControlCommand(.30,.10),True,0.,pause_uncertain=True)
        self.assertGreater(out.motor_pwm,0.)
        out,reason=guard.check(echo(1.2,f=.07),1.2,ControlCommand(0.,0.),False,30.,pause_uncertain=True)
        self.assertEqual(reason,"front_clearance")
        self.assertTrue(guard.latched)

    def test_field_entry_topology_does_not_revert_at_corner(self):
        e=EntrySync(retain_candidate=True)
        e.feed(echo(1.),1.)
        e.feed(echo(1.1),1.1)
        e.feed(echo(1.2,l=.44),1.2)
        self.assertEqual(e.feed(echo(1.3,l=.44),1.3).state,"ENTRY_OPEN")
        for t in (1.4,1.5,1.6):
            out=e.feed(echo(t),t)
        self.assertTrue(out.anchor_candidate)
        self.assertTrue(e.feed(echo(1.7,l=.40,r=.12,f=.55),1.7).anchor_candidate)
        self.assertTrue(e.feed(echo(1.8,l=.40,r=.06,f=.55),1.8).anchor_candidate)
        # Retaining the entrance fact does not claim map registration.
        self.assertNotEqual(e.state,"TRACKING")

    def test_field_entry_can_turn_while_registration_pending(self):
        pace=FastPacePlan(straight_pct=80,corner_pct=50)
        x=EntryRacelineShadow(self.model,self.ref,FusionParams(),self.params(),
                            entry_cap=50,straight_cap=80,corner_cap=50,field_pace=pace)
        # Keep filter initialization pending: no plausible map pose is a
        # valid reason to defer registration, not to enforce straight travel.
        from unittest.mock import patch
        with patch("racing.field.segment_runtime.straight_prior",return_value=(None,"map_mismatch")):
            x.step(echo(1.,f=.9),1.)
            x.step(echo(1.1,f=.9),1.1)
            x.step(echo(1.2,l=.44,r=.17,f=.9),1.2,30.)
            x.step(echo(1.3,l=.44,r=.17,f=.9),1.3,30.)
            for t in (1.4,1.5,1.6):
                out=x.step(echo(t,f=.9),t,30.)
            self.assertEqual(out.state,"SYNC_CANDIDATE",out.reason)
            self.assertTrue(x.field_corner_ready)
            self.assertIsNone(x.filter)
            for t in (1.7,1.8):
                out=x.step(echo(t,l=.44,r=.12,f=.45),t,30.)
            self.assertEqual(out.state,"SYNC_CANDIDATE",out.reason)
            self.assertGreater(out.guarded.steering_rad,.12)
            self.assertGreater(out.guarded.motor_pwm,0.)
            self.assertLessEqual(out.guarded.motor_pwm,.30)
            out=x.step(echo(1.9,l=.44,r=.035,f=.45),1.9,30.)
            self.assertEqual(out.state,"STOP",out.reason)
            self.assertEqual(out.guarded.motor_pwm,0.)
