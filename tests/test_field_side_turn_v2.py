import unittest
from racing.field.side_turn_v2 import SideTurnV2
from racing.field.supervisor import SupervisedController, SupervisorParams
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState


def step(c, t, l, f, r, left_t=None, right_t=None):
    def sample(v, stamp):
        return RangeSample(stamp, RangeStatus.OK, v) if v is not None else RangeSample(stamp, RangeStatus.TIMEOUT)
    return c.step(SensorData(sample(l, t if left_t is None else left_t), sample(f, t), sample(r, t if right_t is None else right_t)), TrackState(t), t)


class V2Test(unittest.TestCase):
    def setUp(self):
        self.inner = SideTurnV2(FusionParams())
        self.c = SupervisedController(self.inner, SupervisorParams(.20, .40, 1.0))

    def arm(self):
        for t in (1, 1.1, 1.2):
            out = step(self.c, t, .16, .85, .15)
        self.assertGreater(out.motor_pwm, 0)

    def test_bad_start(self):
        for t in (1,1.1,1.2,1.3):
            out = step(self.c, t, .364, .85, .071)
            self.assertEqual((out.motor_pwm,out.steering_rad),(0,0))
        self.assertEqual(self.inner.debug.mode, 'START_WAIT')

    def test_s_left_first_echo_and_confirmation(self):
        self.arm()
        out = step(self.c, 1.3, .716, .87, .256)
        self.assertGreater(out.steering_rad, 0)
        self.assertLessEqual(out.motor_pwm, .25)
        self.assertEqual(self.inner.debug.turn_dir, 0)
        step(self.c, 1.33, .716, .87, .256, left_t=1.3)
        self.assertEqual(self.inner.debug.turn_dir, 0)
        out = step(self.c, 1.4, .72, .85, .25)
        self.assertEqual(self.inner.debug.turn_dir, 1)
        self.assertGreater(out.steering_rad, 0)

    def test_right_s_after_release(self):
        self.arm()
        step(self.c, 1.3, .75, .85, .10)
        step(self.c, 1.4, .76, .85, .10)
        step(self.c, 1.5, .16, .85, .15)
        self.assertEqual(self.inner.debug.turn_dir, 0)
        step(self.c, 1.6, .25, .85, .72)
        out = step(self.c, 1.7, .25, .85, .73)
        self.assertEqual(self.inner.debug.turn_dir, -1)
        self.assertLess(out.steering_rad, 0)

    def test_front_and_side_stop(self):
        self.arm()
        self.assertEqual(step(self.c,1.3,.72,.027,.25).motor_pwm,0)
        self.assertEqual(step(self.c,1.4,.72,.85,.025).motor_pwm,0)

    def test_timeout_not_turn(self):
        self.arm()
        for t in (1.3,1.4,1.5):
            step(self.c,t,None,.85,.16)
        self.assertEqual(self.inner.debug.turn_dir,0)

    def test_early_curve(self):
        self.arm()
        out=step(self.c,1.3,.30,.9,.10)
        self.assertGreater(out.steering_rad,0)
        self.assertLessEqual(out.motor_pwm,.25)
