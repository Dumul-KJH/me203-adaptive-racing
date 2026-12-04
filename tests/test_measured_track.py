import math
import unittest

from racing.simulation.measured_track import (
    Dimensions, closure, length, samples, segments, simulator_track, variants,
)
from racing.simulation.measured_line_search import CentreIndex, assess, candidate


class MeasuredTrackTests(unittest.TestCase):
    def test_nominal_closure_and_length(self):
        d=Dimensions()
        x,y,heading=closure(d)
        self.assertLess(math.hypot(x,y),1e-8)
        self.assertAlmostEqual(heading,2*math.pi)
        self.assertTrue(11.42 < length(d) < 11.45)
        self.assertEqual([s.label for s in segments(d) if s.curvature],
                         ["C1","C2","C3","C4","C5","C6"])

    def test_reassembled_tracks_close(self):
        for d in variants(Dimensions(),12):
            x,y,yaw=closure(d)
            self.assertLess(math.hypot(x,y),1e-8)
            self.assertAlmostEqual(yaw,2*math.pi)

    def test_existing_simulator_adapter(self):
        d=Dimensions()
        track=simulator_track(d)
        self.assertTrue(track.closed)
        self.assertAlmostEqual(track.length,length(d),delta=.002)
        self.assertTrue(track.contains(track.at(.2)))

    def test_centreline_exceeds_measured_steering(self):
        d=Dimensions()
        centre=samples(d,.025)
        path=candidate(centre,0,0,.3,.025)
        report=assess(path,CentreIndex(centre),d.width)
        self.assertGreater(report["steering_limit_ratio"],1.4)
        self.assertFalse(report["sampled_conditions_met"])

    def test_wall_offset_has_insufficient_footprint_margin(self):
        d=Dimensions()
        centre=samples(d,.05)
        path=candidate(centre,-.21,0,.3,.05)
        report=assess(path,CentreIndex(centre),d.width)
        self.assertLess(report["sampled_clearance_m"],0)
        self.assertFalse(report["sampled_conditions_met"])


if __name__=="__main__":
    unittest.main()
