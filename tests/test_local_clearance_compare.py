import unittest
import numpy as np
from racing.simulation.local_clearance_compare import signed_gap,advance,simulate,summarize
from racing.simulation.local_corner_geometry import footprint_clearance

class ClearanceTests(unittest.TestCase):
    def test_signed_distance_positive_contact_negative(self):
        q=np.array([[-.6,0,0,.38,.45],[-.6,.15,0,.38,.45],[-.6,.16,0,.38,.45]])
        g=signed_gap(q)
        self.assertAlmostEqual(g[0],.15);self.assertAlmostEqual(g[1],0.,places=12);self.assertLess(g[2],0.)
    def test_disk_is_lower_bound_not_exact_collision(self):
        q=np.array([[-.2,0,.2,.38,.45],[.2,.15,.9,.38,.42]])
        self.assertTrue(np.all(footprint_clearance(q)<=signed_gap(q)+1e-8))
    def test_bicycle_motion_does_not_modify_source(self):
        q=np.array([-.5,0.,0.,.38,.45]);a=advance(q,.5,.3,.1)
        self.assertEqual(q[0],-.5);self.assertGreater(a[2],0.)
    def test_oracle_run_and_statistical_denominators(self):
        r=simulate(.317,'nominal_oracle',0,'oracle')
        self.assertEqual(r['status'],'complete');self.assertGreater(r['minimum_cm'],0.)
        s=summarize([r,r])[0];self.assertEqual(s['cases'],2);self.assertEqual(s['complete_fraction'],1.)
        self.assertEqual(s['minimum_cm'],r['minimum_cm'])
if __name__=='__main__':unittest.main()
