import json
import math
import unittest

from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState, STOP_REQUEST
from racing.simulation.local_arc_control import LocalArcController
from racing.simulation.local_arc_benchmark import benchmark


def inputs(t=1., front=.8, left=.15, right=.15, path=None):
    def sample(d):
        return RangeSample(t,RangeStatus.OK,d) if d is not None else RangeSample(t,RangeStatus.TIMEOUT)
    s=SensorData(sample(left),sample(front),sample(right))
    if path is None:
        path=((.08,0.),(.16,0.),(.25,0.),(.4,0.),(.5,0.))
    return s,TrackState(t,True,centerline=path,confidence=.9)


class LocalArcTests(unittest.TestCase):
    def test_straight(self):
        c=LocalArcController()
        s,p=inputs()
        cmd=c.step(s,p,1.)
        self.assertGreater(cmd.motor_pwm,0)
        self.assertAlmostEqual(cmd.steering_rad,0)
        self.assertFalse(c.last_candidate["coverage_verified"])

    def test_turn_sign_and_limits(self):
        for sign in (-1,1):
            c=LocalArcController()
            s,p=inputs(path=((.08,sign*.006),(.16,sign*.025),(.25,sign*.065),(.39,sign*.15)))
            cmd=c.step(s,p,1.)
            self.assertGreater(cmd.motor_pwm,0)
            self.assertGreater(sign*cmd.steering_rad,0)
            self.assertGreaterEqual(cmd.steering_rad,-math.atan(.18/.465)-1e-12)
            self.assertLessEqual(cmd.steering_rad,math.atan(.18/.5475)+1e-12)

    def test_front_timeout_and_contact_stop(self):
        for args in (dict(front=None),dict(front=.19),dict(left=.025)):
            c=LocalArcController()
            s,p=inputs(**args)
            self.assertEqual(c.step(s,p,1.),STOP_REQUEST)

    def test_stale_camera_and_short_path(self):
        s,p=inputs()
        self.assertEqual(LocalArcController().step(s,p,1.2),STOP_REQUEST)
        s,p=inputs(path=((.08,0.),(.16,0.),(.24,0.)))
        self.assertEqual(LocalArcController().step(s,p,1.),STOP_REQUEST)

    def test_observed_front_point_blocks_pursuit(self):
        s,p=inputs(front=.22)
        c=LocalArcController("pursuit")
        self.assertEqual(c.step(s,p,1.),STOP_REQUEST)
        self.assertEqual(c.last_reason,"observed_arc_blocked")

    def test_offline_only(self):
        with self.assertRaises(ValueError):
            LocalArcController(execution="live")

    def test_synthetic_comparison_reports_failures(self):
        for case in ("nominal","delayed","dropout","reassembled"):
            for mode in ("pursuit","arc"):
                r=benchmark(case,mode,duration=6.)
                print("LOCAL_ARC_BENCHMARK "+json.dumps(r,allow_nan=False),flush=True)
                self.assertFalse(r["usable_for_control"])
                self.assertFalse(r["actual_camera_verified"])
                self.assertTrue(math.isfinite(r["progress_m"]))
                self.assertIn(r["outcome"],("completed","time_limit","blocked","collision","initial_collision"))


if __name__=="__main__":
    unittest.main()
