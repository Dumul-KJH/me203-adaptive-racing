import unittest
from racing.field.side_turn_v3 import SideTurnV3
from racing.field.supervisor import SupervisedController, SupervisorParams
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState


def tick(c, t, l=.16, f=.85, r=.15, cam=None, stamp=None):
    def s(v):
        return RangeSample(t, RangeStatus.OK, v) if v is not None else RangeSample(t, RangeStatus.TIMEOUT)
    track = TrackState(t) if cam is None else TrackState(t if stamp is None else stamp, True,
        centerline=((.30, cam/2),(.45,cam)), confidence=.8)
    return c.step(SensorData(s(l),s(f),s(r)),track,t)


class V3Test(unittest.TestCase):
    def setUp(self):
        self.inner = SideTurnV3(FusionParams(), .40)
        self.c = SupervisedController(self.inner, SupervisorParams(.20,.40,1.0))
        for t in (1.,1.1,1.2): tick(self.c,t)

    def post_s(self):
        tick(self.c,1.3,.16,.85,.72)
        tick(self.c,1.4,.16,.85,.72)
        tick(self.c,1.5)
        self.assertGreater(self.inner._post_s_until,1.5)

    def test_assist_after_right_turn_only(self):
        tick(self.c,1.23,f=.60,cam=.17)
        out=tick(self.c,1.26,f=.55,cam=.17)
        self.assertNotEqual(self.inner.debug.mode,'CAM_ASSIST')
        self.post_s()
        tick(self.c,1.6,f=.60,cam=.17)
        out=tick(self.c,1.7,f=.55,cam=.17)
        self.assertEqual(self.inner.debug.mode,'CAM_ASSIST')
        self.assertGreater(out.steering_rad,0)
        self.assertLessEqual(self.inner.debug.target_pwm,.25)
        tick(self.c,1.8,f=.50)
        self.assertNotEqual(self.inner.debug.mode,'CAM_ASSIST')

    def test_repeat_frame_not_confirmation(self):
        self.post_s()
        tick(self.c,1.6,f=.6,cam=.17)
        tick(self.c,1.63,f=.55,cam=.17,stamp=1.6)
        self.assertNotEqual(self.inner.debug.mode,'CAM_ASSIST')

    def test_front_stop(self):
        self.post_s()
        tick(self.c,1.6,f=.60,cam=.17)
        self.assertEqual(tick(self.c,1.7,f=.18,cam=.17).motor_pwm,0)

    def test_straight_speed_only_with_camera(self):
        for t in (1.3,1.4,1.5,1.6,1.7): tick(self.c,t,cam=0.)
        self.assertEqual(self.inner.debug.target_pwm,.40)
        tick(self.c,1.8)
        self.assertLessEqual(self.inner.debug.target_pwm,.30)

    def test_near_wall_not_assisted(self):
        self.post_s()
        tick(self.c,1.6,f=.60,cam=.17)
        out=tick(self.c,1.7,.025,.55,.27,cam=.17)
        self.assertEqual(out.motor_pwm,0)
