import unittest
from racing.field.side_turn import SideTurnFusion
from racing.field.supervisor import SupervisedController, SupervisorParams
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState


def step(c, t, l, f, r, left_t=None, right_t=None):
    def sample(v, stamp):
        return RangeSample(stamp, RangeStatus.OK, v) if v is not None else RangeSample(stamp, RangeStatus.TIMEOUT)
    return c.step(SensorData(sample(l, t if left_t is None else left_t), sample(f, t), sample(r, t if right_t is None else right_t)), TrackState(t), t)


class SideTurnTest(unittest.TestCase):
    def setUp(self):
        self.inner = SideTurnFusion(FusionParams())
        self.c = SupervisedController(self.inner, SupervisorParams(.20, .40, 1.0))

    def test_left_early_turn_and_release(self):
        step(self.c, 1, .175, .83, .152)
        step(self.c, 1.10, .752, .789, .102)
        self.assertEqual(self.inner.debug.turn_dir, 0)
        step(self.c, 1.13, .752, .789, .102, left_t=1.10)
        self.assertEqual(self.inner.debug.turn_dir, 0)
        cmd = step(self.c, 1.20, .775, .945, .102)
        self.assertEqual(self.inner.debug.turn_dir, 1)
        self.assertGreater(cmd.steering_rad, 0)
        self.assertGreater(cmd.motor_pwm, 0)
        step(self.c, 1.30, .9, .95, .12)
        self.assertEqual(self.inner.debug.turn_dir, 1)
        step(self.c, 1.40, .16, .90, .15)
        self.assertEqual(self.inner.debug.turn_dir, 0)

    def test_right_and_front_stop(self):
        step(self.c, 1, .10, .85, .75)
        cmd = step(self.c, 1.1, .10, .85, .76)
        self.assertEqual(self.inner.debug.turn_dir, -1)
        self.assertLess(cmd.steering_rad, 0)
        self.assertEqual(step(self.c, 1.2, .10, .10, .76).motor_pwm, 0)

    def test_side_stop_preserved(self):
        step(self.c, 1, .75, .85, .10)
        step(self.c, 1.1, .76, .85, .10)
        self.assertEqual(step(self.c, 1.2, .90, .85, .025).motor_pwm, 0)
        self.assertEqual(self.c.debug.stop_reason, 'SIDE_CONTACT_RIGHT')

    def test_timeout_alone_never_triggers(self):
        for i in range(3):
            step(self.c, 1+i*.1, None, .9, .12)
        self.assertEqual(self.inner.debug.turn_dir, 0)
