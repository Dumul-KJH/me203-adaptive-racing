import importlib.util
import unittest

from racing.simulation.reference_match import Agreement, sonar_at, match, descriptor


class EvidenceTests(unittest.TestCase):
    def test_sonar_causal_and_unknown(self):
        def row(sensor, status, value, captured, end):
            return dict(sensor=sensor,status=status,distance_m=str(value),
                        captured_at_s=str(captured),read_end_s=str(end))
        rows=[row('left','ok',.14,4.90,4.92),row('right','ok',1.2,4.94,4.96),
              row('left','timeout','',4.96,4.98),row('front','ok',.4,4.99,5.01)]
        self.assertEqual(sonar_at(rows,5.),[None,None,None])
        self.assertEqual(sonar_at(rows,5.02),[None,.4,None])

    def test_agreement_requires_three_distinct_frames_and_resets(self):
        a=Agreement(); r=dict(reason='nominal_match',reference_s=10.)
        self.assertIsNone(a.update(1.,r))
        self.assertIsNone(a.update(1.,r))
        self.assertIsNone(a.update(1.1,r))
        self.assertEqual(a.update(1.2,r),10.)
        self.assertIsNone(a.update(1.3,dict(reason='ambiguous',reference_s=10.)))
        self.assertIsNone(a.update(1.4,r))
        self.assertIsNone(a.update(1.5,dict(reason='nominal_match',reference_s=30.)))
        self.assertIsNone(a.update(1.6,r))


@unittest.skipUnless(importlib.util.find_spec('numpy'),'optional numpy')
class MatchTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        self.np=np; self.t=np.array([0.,10.]); self.ranges=np.array([[.2,.5,.2],[.2,.5,.2]])

    def test_perfect_sonar_cannot_rescue_visual_mismatch(self):
        n=self.np
        r=match(self.t,n.array([[1.,0.],[0.,1.]]),self.ranges,n.array([-1.,-1.]),self.ranges[0])
        self.assertEqual(r['reason'],'visual_mismatch')

    def test_ambiguous_identical_places(self):
        n=self.np
        r=match(self.t,n.array([[1.,0.],[1.,0.]]),self.ranges,n.array([1.,0.]),self.ranges[0])
        self.assertEqual(r['reason'],'ambiguous')

    def test_nominal_requires_sonar(self):
        n=self.np; f=n.eye(2); q=f[0]
        self.assertEqual(match(self.t,f,self.ranges,q,self.ranges[0])['reason'],'nominal_match')
        self.assertEqual(match(self.t,f,self.ranges,q,n.array([n.nan,.5,n.nan]))['reason'],'sonar_insufficient')

    @unittest.skipUnless(importlib.util.find_spec('cv2'),'optional OpenCV')
    def test_descriptor_finite_blank_frame(self):
        v=descriptor(self.np.zeros((480,640,3),dtype=self.np.uint8))
        self.assertTrue(self.np.isfinite(v).all())
        self.assertEqual(v.shape,(824,))


if __name__=='__main__':unittest.main()
