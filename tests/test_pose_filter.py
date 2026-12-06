import math
import unittest

from racing.interfaces import RangeSample, RangeStatus
from racing.simulation.pose_filter import PoseFilter, Mount
from racing.simulation.tracks import Track
from racing.simulation.pose_filter_benchmark import benchmark


class PoseFilterTests(unittest.TestCase):
    def setUp(self):
        track=Track([(0,0),(4,0)],.45)
        self.pf=PoseFilter(track,{"left":Mount(.18,.075,math.pi/2),
                                 "front":Mount(.261,0,0),
                                 "right":Mount(.18,-.075,-math.pi/2)},
                           (1.,0.,0.),count=40)

    def test_evidence_is_causal_and_not_repeated(self):
        p=self.pf
        p.predict(1.,.3,0.)
        self.assertEqual(p.observe("left",RangeSample(.99,RangeStatus.OK,.15)),"timing_rejected")
        self.assertEqual(p.observe("left",RangeSample(1.01,RangeStatus.OK,.15)),"timing_rejected")
        self.assertEqual(p.observe("left",RangeSample(1.,RangeStatus.OK,.15)),"accepted")
        self.assertEqual(p.observe("left",RangeSample(1.,RangeStatus.OK,.15)),"timing_rejected")
        self.assertEqual(p.accepted,1)

    def test_timeout_does_not_update_weights_or_claim_location(self):
        p=self.pf
        p.predict(1.,.3,0.)
        w=p.weights[:]
        self.assertEqual(p.observe("front",RangeSample(1.,RangeStatus.TIMEOUT)),"unavailable")
        self.assertEqual(p.weights,w)
        self.assertFalse(p.report()["nominal_hypothesis"])

    def test_mismatch_rejected(self):
        p=self.pf
        p.predict(1.,.3,0.)
        w=p.weights[:]
        self.assertEqual(p.observe("left",RangeSample(1.,RangeStatus.OK,.95)),"map_mismatch")
        self.assertEqual(p.weights,w)
        self.assertFalse(p.report()["usable_for_control"])

    def test_evidence_expires(self):
        p=self.pf
        p.predict(1.,0.,0.)
        for n in ("left","right"):
            self.assertEqual(p.observe(n,RangeSample(1.,RangeStatus.OK,.15)),"accepted")
        self.assertEqual(p.report()["recent_channels"],2)
        p.predict(1.21,0.,0.)
        self.assertEqual(p.report()["recent_channels"],0)
        self.assertFalse(p.report()["nominal_hypothesis"])

    def test_reject_bad_motion(self):
        self.pf.predict(1.,0.,0.)
        for args in ((1.,0.,0.),(1.3,0.,0.),(1.1,.8,0.),(1.1,.3,.5)):
            with self.assertRaises(ValueError):
                self.pf.predict(*args)

    def test_synthetic_benchmark_reports_errors_and_abstains(self):
        import json
        for case in ("nominal","dropout","reassembled"):
            r=benchmark(case,count=40)
            print("POSE_BENCHMARK "+json.dumps(r,allow_nan=False))
            self.assertTrue(math.isfinite(r["rmse_m"]))
            self.assertFalse(r["usable_for_control"])
            self.assertTrue(r["truth_rear_axle_inside"])
            self.assertEqual(sum(r["statuses"].values()),r["ticks"])


if __name__=="__main__":
    unittest.main()
