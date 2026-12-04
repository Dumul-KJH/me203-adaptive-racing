import json
import math
import unittest

from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState, STOP_REQUEST
from racing.simulation.temporal_arc_control import TemporalArcController, transform, targets, agrees
from racing.simulation.local_arc_benchmark import benchmark


LONG=((.08,0.),(.16,0.),(.25,0.),(.40,0.),(.50,0.))
FAR=((.25,0.),(.35,0.),(.45,0.))


def inputs(t,path=LONG,front=.8,capture=None):
    def sample(d):
        return RangeSample(t,RangeStatus.OK,d) if d is not None else RangeSample(t,RangeStatus.TIMEOUT)
    return SensorData(sample(.15),sample(front),sample(.15)),TrackState(
        t if capture is None else capture,True,centerline=path,confidence=.9)


class TemporalTests(unittest.TestCase):
    def test_transform(self):
        self.assertAlmostEqual(transform(((.3,0.),),(0.,0.,0.),(.1,0.,0.))[0][0],.2)
        x,y=transform(((1.,0.),),(0.,0.,0.),(0.,0.,math.pi/2))[0]
        self.assertAlmostEqual(x,0.)
        self.assertAlmostEqual(y,-1.)

    def test_adaptive_targets_are_observed(self):
        near,far,nr,fr=targets(((.18,0.),(.24,0.),(.30,0.)))
        self.assertAlmostEqual(nr,.18)
        self.assertAlmostEqual(fr,.30)
        self.assertAlmostEqual(far[0],.30)
        with self.assertRaises(ValueError):
            targets(FAR)
        with self.assertRaises(ValueError):
            targets(((.08,0.),(.16,0.),(.50,0.)))

    def test_memory_agrees_but_does_not_invent_join(self):
        c=TemporalArcController()
        self.assertGreater(c.step(*inputs(1.),1.).motor_pwm,0.)
        self.assertGreater(c.step(*inputs(1.1,FAR),1.1).motor_pwm,0.)
        self.assertEqual(c.path_source,"memory")
        self.assertEqual(c.source_counts["memory"],1)
        bad=((.25,.12),(.35,.12),(.45,.12))
        self.assertFalse(agrees(LONG,bad))
        self.assertEqual(c.step(*inputs(1.2,bad),1.2),STOP_REQUEST)

    def test_memory_does_not_bypass_camera_or_front_stop(self):
        for kwargs in (dict(front=None),dict(front=.18),dict(capture=.9)):
            c=TemporalArcController()
            c.step(*inputs(1.),1.)
            self.assertEqual(c.step(*inputs(1.1,FAR,**kwargs),1.1),STOP_REQUEST)

    def test_old_frame_expires(self):
        c=TemporalArcController()
        c.step(*inputs(1.),1.)
        c.step(*inputs(1.14,FAR),1.14)
        self.assertEqual(c.step(*inputs(1.28,FAR),1.28),STOP_REQUEST)

    def test_motion_gap_rejected(self):
        c=TemporalArcController()
        c.step(*inputs(1.),1.)
        self.assertEqual(c.step(*inputs(1.3),1.3),STOP_REQUEST)
        self.assertFalse(c.frames)

    def test_short_synthetic_benchmarks(self):
        for case in ("nominal","delayed","dropout","reassembled"):
            for mode in ("adaptive","temporal"):
                r=benchmark(case,mode,duration=6.)
                print("TEMPORAL_BENCHMARK "+json.dumps(r,allow_nan=False),flush=True)
                self.assertFalse(r["usable_for_control"])
                self.assertEqual(sum(r["path_sources"].values()),r["moving_ticks"])


if __name__=="__main__":unittest.main()
