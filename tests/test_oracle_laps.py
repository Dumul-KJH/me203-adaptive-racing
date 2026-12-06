"""Oracle-only geometry and tracking regression, never hardware approval."""
import importlib.util
import math
import random
import unittest

from racing.simulation.oracle_laps import steering_request, speed_envelope, simulate, guarded_step
from racing.simulation.measured_track import Dimensions
from racing.simulation.min_curvature import optimize


class OracleMathTests(unittest.TestCase):
    def test_asymmetric_steering_limits(self):
        self.assertAlmostEqual(steering_request(10,0,0),math.atan(.18/.5475))
        self.assertAlmostEqual(steering_request(-10,0,0),-math.atan(.18/.465))

    def test_periodic_speed_limits(self):
        k=[0,0,2,0,0]
        ds=[.1]*len(k)
        v=speed_envelope(k,ds,1.6,.8,1.2,1.5)
        for i in range(len(k)):
            j=(i+1)%len(k)
            self.assertLessEqual(v[i],1.6)
            self.assertLessEqual(v[i]**2*abs(k[i]),.8+1e-9)
            self.assertLessEqual(v[j]**2-v[i]**2,2*1.2*ds[i]+1e-9)
            self.assertLessEqual(v[i]**2-v[j]**2,2*1.5*ds[i]+1e-9)

    def test_guarded_reachable_sequence(self):
        rng=random.Random(6)
        v=steer=0.
        for _ in range(10000):
            ns,nv=guarded_step(v,steer,rng.uniform(-.31,.31),rng.uniform(0.,2.),
                               .02,1.2,1.8,2.,1.5)
            self.assertLessEqual(abs(ns-steer),.03+1e-9)
            self.assertGreaterEqual(nv-v,-.04-1e-9)
            self.assertLessEqual(nv-v,.036+1e-9)
            self.assertLessEqual(max(v,nv)**2*abs(math.tan(ns)/.18),1.2+1e-9)
            steer,v=ns,nv

    def test_infeasible_prior_state(self):
        with self.assertRaises(ValueError):
            guarded_step(2.,.3,.3,0.,.02,1.2,1.8,2.,1.5)

    def test_invalid_envelope(self):
        with self.assertRaises(ValueError):
            speed_envelope([0],[0],1,.8,1,1)


@unittest.skipUnless(importlib.util.find_spec('numpy') and importlib.util.find_spec('scipy'),
                     'optional offline numpy/scipy dependencies')
class OracleLapTests(unittest.TestCase):
    def test_three_low_speed_laps(self):
        d=Dimensions()
        report=optimize(d,margin=.04)
        self.assertTrue(report['solver_success'],report['solver_message'])
        self.assertTrue(report['candidate']['sampled_conditions_met'])
        r=simulate(d,report['knot_offsets_m'])
        self.assertEqual(r['reason'],'completed')
        self.assertEqual(r['laps_completed'],3)
        self.assertGreater(r['min_tube_clearance_bound_m'],0.)
        self.assertLess(r['max_tracking_error_m'],.03)
        self.assertLessEqual(r['max_speed_mps'],.317+1e-9)
        self.assertFalse(r['usable_for_control'])


if __name__=='__main__':unittest.main()
