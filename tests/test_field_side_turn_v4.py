import unittest
from racing.field.side_turn_v4 import SideTurnV4
from racing.field.supervisor import SupervisedController, SupervisorParams, SupervisorStop
from racing.fusion.params import FusionParams
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState


def tick(c, t, l=.16, f=.85, r=.15, cam=None, left_status=RangeStatus.TIMEOUT):
    def sample(v, missing=RangeStatus.TIMEOUT):
        return RangeSample(t, RangeStatus.OK, v) if v is not None else RangeSample(t, missing)
    track = TrackState(t) if cam is None else TrackState(t, True,
        centerline=((.30, cam/2),(.45,cam)), confidence=.8)
    return c.step(SensorData(sample(l,left_status),sample(f),sample(r)),track,t)


class V4Test(unittest.TestCase):
    def setUp(self):
        p=FusionParams()
        p.vehicle.max_steering_rad=.3844
        self.inner=SideTurnV4(p,.30)
        self.c=SupervisedController(self.inner, SupervisorParams(.20,.40,1.0))
        for t in (1.,1.1,1.2): tick(self.c,t)

    def post_s(self):
        tick(self.c,1.3,.16,.85,.72)
        tick(self.c,1.4,.16,.85,.72)
        tick(self.c,1.5)
        self.assertGreater(self.inner._post_s_until,1.5)

    def test_logged_timeout_after_s(self):
        self.post_s()
        tick(self.c,1.6,.257,.827,.095)
        tick(self.c,1.7,None,.984,.089)
        out=tick(self.c,1.8,None,.767,.095)
        self.assertEqual(self.inner.debug.mode,"C6_TURN")
        self.assertEqual(self.inner.debug.turn_dir,1)
        self.assertGreater(out.motor_pwm,0)
        self.assertAlmostEqual(out.steering_rad,.3844)
        for t in (1.9,2.,2.1):
            out=tick(self.c,t,None,.85,.09)
            self.assertAlmostEqual(out.steering_rad,.3844)
            self.assertGreater(out.motor_pwm,0)

    def test_no_post_s_no_override(self):
        tick(self.c,1.3,.20,.85,.10)
        tick(self.c,1.4,None,.85,.10)
        tick(self.c,1.5,None,.85,.10)
        self.assertNotEqual(self.inner.debug.mode,"C6_TURN")

    def test_prepare_and_camera_loss(self):
        self.post_s()
        tick(self.c,1.6,.18,.69,.13,cam=.17)
        out=tick(self.c,1.7,.18,.54,.13,cam=.17)
        self.assertEqual(self.inner.debug.mode,"C6_PREPARE")
        self.assertGreater(out.steering_rad,0)
        out=tick(self.c,1.8,.18,.55,.13)
        self.assertEqual(self.inner.debug.mode,"C6_PREPARE")
        self.assertLessEqual(self.inner.debug.target_pwm,.25)

    def test_front_and_side_guard(self):
        self.post_s()
        self.assertEqual(tick(self.c,1.6,.72,.185,.10).motor_pwm,0)
        self.assertEqual(tick(self.c,1.7,.72,.85,.025).motor_pwm,0)

    def test_invalid_not_timeout(self):
        self.post_s()
        out=tick(self.c,1.6,None,.85,.10,left_status=RangeStatus.INVALID)
        self.assertNotEqual(self.inner.debug.mode,"C6_TURN")

    def test_exit_requires_three_pairs(self):
        self.post_s()
        tick(self.c,1.6,.72,.85,.10)
        self.assertIsNotNone(self.inner._c6_since)
        for t in (1.7,1.8):
            tick(self.c,t)
            self.assertIsNotNone(self.inner._c6_since)
        tick(self.c,1.9)
        self.assertIsNone(self.inner._c6_since)
        self.assertLess(self.inner._post_s_until,0)

    def test_expired_turn_stops(self):
        self.post_s()
        tick(self.c,1.6,.72,.85,.10)
        for i in range(1,52):
            out=tick(self.c,1.6+i*.1,.72,.85,.10)
        self.assertEqual(out.motor_pwm,0)
