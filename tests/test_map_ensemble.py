"""Offline-only checks. A consensus pass never authorizes hardware control."""
import json
import math
import unittest

from racing.simulation.map_ensemble import consensus,map_bank,MapEnsemble
from racing.simulation.measured_track import closure
from racing.simulation.pose_filter import Mount
from racing.simulation.pose_filter_benchmark import benchmark


class EnsembleTests(unittest.TestCase):
    def test_map_bank_closes(self):
        self.assertEqual(len(map_bank()),5)
        for d in map_bank():
            x,y,yaw=closure(d)
            self.assertLess(math.hypot(x,y),1e-8)
            self.assertAlmostEqual(yaw,2*math.pi)

    def test_consensus_checks_disagreement_and_dispersion(self):
        r=dict(x_m=1.,y_m=0.,yaw_rad=0.,position_spread_m=.015,
               yaw_spread_rad=.03,nominal_hypothesis=True)
        self.assertTrue(consensus([r,r],True)["nominal_hypothesis"])
        self.assertFalse(consensus([r,dict(r,x_m=1.2)],True)["nominal_hypothesis"])
        self.assertFalse(consensus([r,dict(r,position_spread_m=.05)],True)["nominal_hypothesis"])
        self.assertFalse(consensus([r,dict(r,nominal_hypothesis=False)],True)["nominal_hypothesis"])
        self.assertFalse(consensus([r,r],False)["nominal_hypothesis"])
        self.assertFalse(consensus([r,r],True)["usable_for_control"])

    def test_yaw_wrap(self):
        r=dict(x_m=1.,y_m=0.,yaw_rad=math.pi-.02,position_spread_m=.01,
               yaw_spread_rad=.01,nominal_hypothesis=True)
        q=consensus([r,dict(r,yaw_rad=-math.pi+.02)],True)
        self.assertTrue(q["nominal_hypothesis"])
        self.assertAlmostEqual(abs(q["yaw_rad"]),math.pi)

    def test_no_evidence_initially(self):
        mounts=dict(left=Mount(.18,.075,math.pi/2),front=Mount(.261,0.,0.),
                    right=Mount(.18,-.075,-math.pi/2))
        f=MapEnsemble(mounts,(.78,-.03,0.),count=20)
        f.predict(0.,0.,0.)
        self.assertFalse(f.report()["nominal_hypothesis"])

    def test_benchmark_reports_coverage_and_false_acceptance(self):
        # Evaluation, not a performance assertion. All results go into CI logs.
        for seed in (42,83):
            for case in ("nominal","dropout","reassembled","unmodeled_lengths"):
                for ensemble in (False,True):
                    r=benchmark(case,seed=seed,count=40,ensemble=ensemble)
                    print("ENSEMBLE_BENCHMARK "+json.dumps(r,allow_nan=False))
                    self.assertTrue(math.isfinite(r["rmse_m"]))
                    self.assertLessEqual(r["nominal_over_10cm"],r["nominal_ticks"])
                    self.assertLessEqual(r["nominal_ticks"],r["ticks"])
                    self.assertFalse(r["usable_for_control"])


if __name__=="__main__":
    unittest.main()
