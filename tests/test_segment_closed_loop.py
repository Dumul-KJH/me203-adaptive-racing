"""Offline closed-loop contracts; NumPy/SciPy required."""
import math
import unittest
try:
    import numpy as np
    import scipy
except ImportError:
    np=None

if np is not None:
    from racing.simulation.measured_track import Dimensions
    from racing.simulation.segment_raceline import generate
    from racing.simulation.segment_closed_loop import LocalMap, Reference, RollingFilter, run, wrap, stationary_prior


@unittest.skipIf(np is None,"NumPy/SciPy required")
class ClosedLoopTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=LocalMap(Dimensions(width=.42))
        cls.reference=Reference(generate())

    def test_local_projection_wraps_without_lap_reset(self):
        m=self.model
        s=np.array([m.total-.01,m.total+.02])
        q=m.center(s)[:,:2]
        actual=m.project(q,s)
        np.testing.assert_allclose(actual,s,atol=.003)
        self.assertGreater(actual[1],actual[0])

    def test_filter_does_not_receive_truth_or_reset_at_wrap(self):
        f=RollingFilter(self.model,self.reference,7)
        self.assertFalse(f.lost)
        before=f.p.copy()
        report=f.report([])
        self.assertIsNotNone(report)
        np.testing.assert_array_equal(before,f.p)
        f.observe(1,None)
        np.testing.assert_array_equal(before,f.p)
        f.step(.3,.0)
        self.assertFalse(f.lost)

    def test_speed_profile_is_bounded(self):
        v=self.reference.plan(80,50)
        self.assertLessEqual(float(v.max()),1.10)
        self.assertLessEqual(float(v[abs(self.reference.k)>=.6].max()),.6302+1e-8)

    def test_short_loop_contract(self):
        r=run(self.model,self.reference,self.reference.plan(80,50),max_seconds=.64)
        self.assertFalse(r["actuation_enabled"])
        self.assertFalse(r["physical_pose_verified"])
        self.assertFalse(r["live_supervisor_verified"])
        self.assertIsNotNone(r["pose_median_error_m"])
        self.assertLess(r["laps"],.1)
        self.assertIn(r["status"],("timeout","range_stop","footprint_bound_violation","localization_lost"))

    def test_robust_reference_dense_clearance(self):
        ref=generate(margin=.075)
        self.assertGreaterEqual(ref["sampled_clearance_m"],.075)
        self.assertLessEqual(ref["steering_ratio"],1.)
        sides=[r[key] for r in ref["rows"] for key in ("left_m","right_m") if r[key] is not None]
        self.assertGreater(min(sides),.09)

    def test_stationary_gate_rejects_missing_side_and_close_echo(self):
        prior,reason=stationary_prior(self.model,self.reference,{0:[.20]*6,2:[None]*6})
        self.assertIsNone(prior)
        self.assertEqual(reason,"paired_stationary_echoes_required")
        prior,reason=stationary_prior(self.model,self.reference,{0:[.20]*6,2:[.12]*5+[.04]})
        self.assertIsNone(prior)
        self.assertEqual(reason,"close_return")

    def test_stationary_prior_uses_only_registered_pose_and_echoes(self):
        ref=Reference(generate(margin=.075))
        # Distinct observation values with small perturbations; no simulator truth passed.
        state=np.array([[0.,ref.xy[0,1],ref.yaw[0],1.]])
        batches={}
        for j in range(3):
            z=self.model.table.expected(state,j)[0]
            batches[j]=[float(z)+d for d in (-.003,.002,0.,.001,-.001,.003)] if np.isfinite(z) else [None]*6
        f=RollingFilter(self.model,ref,7)
        result=f.initialize_stationary(ref,batches)
        self.assertEqual(result,"accepted")
        self.assertFalse(f.lost)
        self.assertAlmostEqual(float(f.w.sum()),1.)
        self.assertLess(abs(float(f.w@f.p[:,1])-ref.xy[0,1]),.04)
