"""Dependency-free tests for the segment raceline shadow contract."""
import unittest
from racing.simulation.segment_raceline import PhaseTracker, speed, phase_bounds, advisory, fit
from racing.simulation.measured_track import Dimensions, length


def row(now=10., left=.16, right=.17, front=.85, turn=0, duty=30.):
    data=dict(now_s=str(now),motor_pwm=str(duty/100),duty_applied=duty,
              debug=dict(turn_dir=turn,near_wall=0))
    for name,value in (("left",left),("right",right),("front",front)):
        data[name+"_status"]="ok" if value is not None else "timeout"
        data[name+"_m"]=str(value) if value is not None else ""
        data[name+"_captured_at_s"]=str(now)
    return data


class SegmentRacelineTests(unittest.TestCase):
    def test_speed_provisional_interpolation(self):
        self.assertAlmostEqual(speed(50),.6302)
        self.assertEqual(speed(0),0.)
        with self.assertRaises(ValueError):
            speed(101)

    def test_map_phase_wrap_and_s_connector(self):
        d=Dimensions(width=.42)
        bounds=phase_bounds(d)
        self.assertAlmostEqual(bounds[6,"after"][0],length(d))
        self.assertAlmostEqual(bounds[6,"after"][1],length(d)+d.top)
        self.assertAlmostEqual(bounds[4,"after"][1]-bounds[4,"after"][0],0.)

    def test_only_unique_right_sync_and_prior_duty_integrated(self):
        p=PhaseTracker()
        p.feed(10.,80.,0)
        p.feed(10.1,25.,1)
        self.assertIsNone(p.key)
        p.feed(10.2,25.,0)
        p.feed(10.3,25.,-1)
        self.assertEqual(p.key,"5:turn")
        p.feed(10.4,80.,-1)
        done=p.feed(10.5,0.,0)
        self.assertEqual(done[0],"5:turn")
        self.assertAlmostEqual(done[1],.1*(speed(25)+speed(80)))
        self.assertEqual(p.key,"5:after")
        p.feed(10.6,25.,1)
        self.assertEqual(p.key,"6:turn")

    def test_gap_invalidates_position(self):
        p=PhaseTracker()
        p.feed(10.,25.,-1)
        p.feed(10.2,25.,-1)
        self.assertIsNone(p.key)
        p.feed(10.3,25.,0)
        self.assertIsNone(p.key)

    def test_impossible_left_after_c4_invalidates(self):
        p=PhaseTracker()
        p.feed(10.,25.,-1)
        t=10.
        for _ in range(5):
            t+=.1
            p.feed(t,25.,0)
            t+=.1
            p.feed(t,25.,1)
        self.assertEqual(p.key,"4:turn")
        p.feed(t+.1,25.,0)
        p.feed(t+.2,25.,1)
        self.assertIsNone(p.key)

    def test_fit_requires_repeated_complete_intervals(self):
        rows=[row(10.,turn=-1),row(10.1,turn=-1),row(10.2,turn=-1),
              row(10.3,turn=0)]
        self.assertEqual(fit(rows),{})

    def test_shadow_gate_and_reference_correction(self):
        ref=dict(center_length_m=1.,phase_bounds={"5:after":[0.,.5]},
                 rows=[dict(left_m=.17,right_m=.16,steering_rad=.10)])
        model={"5:after":.5}
        out=advisory(ref,"5:after",.1,model,row(left=.17,right=.16))
        self.assertEqual(out["reason"],"advisory_only")
        self.assertAlmostEqual(out["advisory_steering_rad"],.10)
        out=advisory(ref,"5:after",.1,model,row(left=.19,right=.16))
        self.assertGreater(out["advisory_steering_rad"],.10)
        out=advisory(ref,"5:after",.1,model,row(left=.25,right=.11))
        self.assertEqual(out["reason"],"large_residual")
        self.assertIsNone(out["advisory_steering_rad"])
        for data in (row(left=None),row(front=None),row(front=.3),row(duty=0)):
            self.assertIsNone(advisory(ref,"5:after",.1,model,data)["advisory_steering_rad"])
        self.assertEqual(advisory(ref,"5:after",.8,model,row())["reason"],"ambiguous_phase")


if __name__=="__main__":
    unittest.main()
