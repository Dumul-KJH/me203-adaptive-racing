"""Hardware-free checks for the offline S reference geometry."""
import math
import unittest

from racing.simulation.measured_track import Dimensions
from racing.simulation.s_prior import displacement,geometry


class SPriorTests(unittest.TestCase):
    def test_existing_map_displacement(self):
        dx,dy=displacement(Dimensions())
        self.assertAlmostEqual(dx,.782)
        self.assertAlmostEqual(dy,.780)
        phi,r,arc,connector,total=geometry(dx,dy)
        self.assertAlmostEqual(2*r*math.sin(phi)+connector*math.cos(phi),dx)
        self.assertAlmostEqual(2*r*(1-math.cos(phi))+connector*math.sin(phi),dy)
        self.assertAlmostEqual(total,2*arc+connector)
        self.assertLess(r,.445)

    def test_asymmetric_displacement_and_connector(self):
        for dx,dy in ((.757,.780),(.807,.780),(.782,.755),(.782,.805)):
            phi,r,arc,connector,total=geometry(dx,dy)
            self.assertAlmostEqual(2*r*math.sin(phi)+connector*math.cos(phi),dx)
            self.assertAlmostEqual(2*r*(1-math.cos(phi))+connector*math.sin(phi),dy)
            self.assertGreaterEqual(connector,0.)
            self.assertGreater(total,0.)

    def test_invalid_geometry(self):
        for dx,dy in ((0.,.78),(.78,-.01),(math.nan,.78)):
            with self.assertRaises(ValueError):
                geometry(dx,dy)

    def test_local_center_if_numpy_available(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("optional offline dependency NumPy")
        from racing.simulation.s_prior import center
        dx,dy=displacement(Dimensions())
        total=geometry(dx,dy)[-1]
        points,yaw=center([-.60,0.,total,total+.65],dx,dy)
        np.testing.assert_allclose(points,[[-.60,0.],[0.,0.],[dx,dy],[dx+.65,dy]],
                                   atol=1e-9)
        np.testing.assert_allclose(yaw,0.,atol=1e-9)


if __name__=="__main__":
    unittest.main()
