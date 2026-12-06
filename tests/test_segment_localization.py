"""Sonar-only localization contract and synthetic straight observations."""
import math
import unittest

try:
    import numpy as np
except ImportError:
    np=None

if np is not None:
    from racing.simulation.segment_localization import Lookup, SegmentFilter, events
    from racing.simulation.measured_track import Dimensions, simulator_track
    from racing.simulation.geometry import world, ray_hit
    from racing.simulation.segment_raceline import MOUNTS


@unittest.skipIf(np is None,"numpy required for offline localization")
class LocalizationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.table=Lookup(Dimensions(width=.42))
        cls.track=simulator_track(Dimensions(width=.42))

    def test_lookup_matches_direct_ray_at_grid_pose(self):
        i=round((self.table.bounds["1:after"][0]+.8)/self.table.ds)
        x,y,h,_=self.table.center[i]
        p=np.asarray([[i*self.table.ds,0.,0.,1.]])
        for j,(mx,my,mh) in enumerate(MOUNTS):
            hit=ray_hit(world((mx,my),(x,y,h)),(math.cos(h+mh),math.sin(h+mh)),self.track.walls,1.)
            value=self.table.expected(p,j)[0]
            if hit and hit[1]>=.35 and hit[0]>.02:
                self.assertAlmostEqual(value,hit[0],places=5)
            else:
                self.assertTrue(np.isnan(value))

    def test_anchor_is_uncertain_and_no_actuation(self):
        pf=SegmentFilter(self.table)
        self.assertEqual(pf.report()["status"],"unlocalized")
        pf.anchor("1:after",10.)
        r=pf.report()
        self.assertEqual(r["status"],"uncertain")
        self.assertGreater(r["s_std_m"],.10)
        self.assertFalse(r["usable_for_control"])

    def test_timeout_and_repeated_capture_never_reduce_uncertainty(self):
        pf=SegmentFilter(self.table)
        pf.anchor("1:after",10.)
        w=pf.w.copy()
        self.assertEqual(pf.observe(0,10.,"timeout",None),"unavailable")
        self.assertEqual(pf.observe(0,10.,"ok",.15),"duplicate")
        np.testing.assert_array_equal(pf.w,w)

    def test_clock_gap_invalidates(self):
        pf=SegmentFilter(self.table)
        pf.anchor("1:after",10.)
        pf.predict(10.2,30.,0.)
        self.assertEqual(pf.report()["status"],"unlocalized")

    def test_capture_time_order_and_dedup(self):
        def row(t):
            r=dict(now_s=t)
            for name in ("left","front","right"):
                r.update({name+"_captured_at_s":9.99,name+"_status":"ok",name+"_m":".16"})
            return r
        e=events([row(10.),row(10.03)])
        self.assertEqual(sum(q[1]==0 for q in e),3)
        self.assertEqual(sum(q[1]==1 for q in e),2)
        self.assertEqual(e[0][0],9.99)

    def test_synthetic_straight_no_false_precise_progress(self):
        pf=SegmentFilter(self.table,count=1024,seed=7)
        a,_=self.table.bounds["1:after"]
        pf.anchor("1:after",0.)
        # Independent geometric ray observations at a fixed straight pose.
        i=round((a+.15)/self.table.ds); x,y,h,_=self.table.center[i]
        pose=(x-.03*math.sin(h),y+.03*math.cos(h),h)
        for tick in range(1,19):
            t=tick*.032; j=(tick-1)%3
            pf.predict(t,0.,0.)
            mx,my,mh=MOUNTS[j]
            hit=ray_hit(world((mx,my),pose),(math.cos(h+mh),math.sin(h+mh)),self.track.walls,1.)
            if hit and hit[1]>=.35 and hit[0]>.02:
                pf.observe(j,t,"ok",hit[0])
            else:
                pf.observe(j,t,"timeout",None)
        result=pf.report()
        self.assertFalse(result["physical_pose_verified"])
        self.assertFalse(result["usable_for_control"])
        self.assertLess(abs(result["lateral_m"]-.03),.06)
        # At a straight, a precise longitudinal position is not established.
        self.assertNotEqual(result["status"],"model_consistent")


if __name__=="__main__":
    unittest.main()
