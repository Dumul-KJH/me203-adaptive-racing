"""Pure regression tests for opt-in pacing; no GPIO or motor access."""
import unittest
from dataclasses import replace

from racing.field.angled_race import AngledController, AngledSupervisorParams
from racing.field.angled_pace import PacePlan, PacedSupervisor, corrected_copy
from racing.field.supervisor import SupervisorStop
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState


def sample(at,d):
    return RangeSample(at,RangeStatus.OK,d) if d is not None else RangeSample(at,RangeStatus.TIMEOUT)


def state(at,left=.1655,front=.85,right=.1726):
    return SensorData(sample(at,left),sample(at,front),sample(at,right))


class TestAngledPace(unittest.TestCase):
    def setUp(self):
        self.pace=PacePlan(straight_pct=60,corner_pct=25)
        self.p=FusionParams()
        self.p.vehicle=replace(self.p.vehicle,max_steering_rad=.3844)
        v,stop,credit=self.pace.budget(30)
        self.p.speed=replace(self.p.speed,front_stop_m=stop)
        self.inner=AngledController(self.p)
        self.sup=PacedSupervisor(self.inner,AngledSupervisorParams(
            front_stop_m=stop,v_max_mps=v,front_reliable_range_m=1.,
            side_contact_m=.030,front_age_credit_s=credit),self.pace)

    def step(self,at,**kw):
        return self.sup.step(state(at,**kw),TrackState(at),at)

    def accelerate(self):
        cmd=None
        for i in range(12):
            cmd=self.step(10+i*.0962)
        return cmd

    def test_coast_conversion_no_mutation(self):
        data={"motor":{"speed_table":[{"duty_pct":30,"coast_stop_m":.0037}]}}
        out=corrected_copy(data)
        self.assertEqual(data["motor"]["speed_table"][0]["coast_stop_m"],.0037)
        self.assertEqual(out["motor"]["speed_table"][0]["coast_stop_m"],.00037)
        self.assertAlmostEqual(self.pace.budget(30)[1],.113555)
        self.assertGreater(self.pace.budget(100)[1],self.pace.budget(80)[1])

    def test_straight_requires_distinct_confirmations(self):
        cmd=self.step(10.)
        self.assertAlmostEqual(cmd.motor_pwm,.30)
        s=state(10.)
        for at in (10.03,10.06,10.09):
            cmd=self.sup.step(s,TrackState(at),at)
            self.assertLessEqual(cmd.motor_pwm,.30)
        cmd=self.step(10.12)
        self.assertLessEqual(cmd.motor_pwm,.30)
        cmd=self.step(10.22)
        self.assertGreater(cmd.motor_pwm,.30)
        self.assertLessEqual(cmd.motor_pwm,.34+1e-9)

    def test_straight_ramps_to_cap(self):
        cmd=self.accelerate()
        self.assertAlmostEqual(cmd.motor_pwm,.60)
        self.assertAlmostEqual(cmd.steering_rad,0.)

    def test_single_wall_immediately_loses_boost(self):
        self.accelerate()
        cmd=self.step(11.1544,left=None,right=.15)
        self.assertLessEqual(cmd.motor_pwm,.30)
        self.assertGreater(self.sup.sp.v_max_mps,self.pace.budget(30)[0])
        self.assertEqual(self.sup._straight_count,0)

    def test_corner_is_not_boosted_by_default(self):
        self.accelerate()
        self.step(11.1544,left=.70,right=.12)
        cmd=self.step(11.2506,left=.70,right=.115)
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertAlmostEqual(cmd.motor_pwm,.25)

    def test_front_timeout_removes_boost(self):
        self.accelerate()
        cmd=self.step(11.1544,front=None)
        self.assertLessEqual(cmd.motor_pwm,.30)

    def test_close_front_stops_even_during_high_pace(self):
        self.accelerate()
        with self.assertRaises(SupervisorStop):
            self.step(11.1544,front=.08)

    def test_braking_does_not_use_new_lower_duty_bound(self):
        self.accelerate()
        # Return to low duty on an off-centre pair, while prior high-speed
        # envelope still applies during the following control cycle.
        cmd=self.step(11.1544,left=.19,right=.12)
        self.assertLessEqual(cmd.motor_pwm,.30)
        previous=self.pace.budget(60)[1]
        self.assertAlmostEqual(self.sup.sp.front_stop_m,previous)
        self.step(11.2506,left=.19,right=.12)
        self.assertAlmostEqual(self.sup.sp.front_stop_m,previous)

    def test_cap_contract(self):
        with self.assertRaises(ValueError):
            PacePlan(straight_pct=101)
        with self.assertRaises(ValueError):
            PacePlan(straight_pct=30,corner_pct=40)


if __name__=="__main__":
    unittest.main()
