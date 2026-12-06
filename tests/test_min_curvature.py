"""Optional SciPy offline optimizer tests; no Pi or actuator access."""
import importlib.util
import unittest

from racing.simulation.measured_track import Dimensions, variants
from racing.simulation.min_curvature import optimize


@unittest.skipUnless(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"),
                     "optional offline numpy/scipy dependencies")
class MinCurvatureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report=optimize(Dimensions(), margin=.04)

    def test_nominal_dense_sample_conditions(self):
        r=self.report
        self.assertTrue(r["solver_success"], r["solver_message"])
        self.assertEqual(len(r["knot_offsets_m"]),60)
        self.assertLess(r["candidate"]["steering_limit_ratio"],1)
        self.assertGreaterEqual(r["candidate"]["sampled_clearance_m"],.04)
        self.assertGreaterEqual(r["candidate"]["min_forward_progress"],.5)
        self.assertTrue(r["candidate"]["sampled_conditions_met"])
        self.assertFalse(r["continuous_feasibility_verified"])

    def test_transfer_report_is_separate_from_reoptimization(self):
        r=optimize(variants(Dimensions(),1)[0], margin=.04,
                   reference_offsets=self.report["knot_offsets_m"])
        self.assertIn("transferred_nominal",r)
        self.assertTrue(r["solver_success"],r["solver_message"])
        self.assertTrue(r["candidate"]["sampled_conditions_met"])

    def test_invalid_parameters(self):
        with self.assertRaises(ValueError):
            optimize(Dimensions(),left_radius=0)
        with self.assertRaises(ValueError):
            optimize(Dimensions(),knots=10)


if __name__=="__main__":
    unittest.main()
