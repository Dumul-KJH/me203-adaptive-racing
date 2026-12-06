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
    from racing.simulation.segment_closed_loop import LocalMap, Reference, RollingFilter, run, wrap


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
