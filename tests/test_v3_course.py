import math
from types import SimpleNamespace
import unittest
import numpy as np
from racing.simulation.v3_course import plan, Landmarks, proposal, replay
from racing.simulation.segment_raceline import generate


def row(t,turn=0,r=.18,l=.18,f=.8,stamp=None,status='ok',duty=50):
    t=float(t);stamp=t if stamp is None else stamp
    out=dict(now_s=t,motor_pwm=duty/100,stop_reason='',debug=dict(applied_duty=duty,sonar_turn_dir=turn))
    for n,v in [('left',l),('front',f),('right',r)]:
        out.update({n+'_m':v,n+'_status':status,n+'_captured_at_s':stamp})
    return out


class TestV3(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.ref=generate(width=.42,margin=.075)

    def test_plan_periodic_bounds(self):
        p=plan(reference=self.ref);rs=p['rows'];v=np.array([r['speed_mps'] for r in rs]);k=np.array([r['curvature'] for r in rs]);xy=np.array([[r['x_m'],r['y_m']] for r in rs]);ds=np.linalg.norm(np.roll(xy,-1,axis=0)-xy,axis=1);dv=np.roll(v,-1)**2-v**2
        self.assertTrue(np.all(v<=1.45+1e-9));self.assertTrue(np.all(v*v*abs(k)<=2+1e-9));self.assertTrue(np.all(dv<=4*ds+1e-9));self.assertTrue(np.all(-dv<=6*ds+1e-9));self.assertGreaterEqual(p['three_laps_s'],p['constant_speed_lower_bound_s']-1e-8);self.assertFalse(p['actuation_enabled']);self.assertNotIn('speed_mps',self.ref['rows'][0])
        self.assertGreater(p['sampled_clearance_m'],.075)

    def test_right_requires_distinct_valid_echoes(self):
        t=Landmarks()
        for i in range(5):t.feed(row(i*.04,-1,r=.6,stamp=0.))
        self.assertIsNone(t.track.key)
        for i in range(5,10):t.feed(row(i*.04,-1,r=.6,status='timeout'))
        self.assertIsNone(t.track.key)
        for i in range(10,15):t.feed(row(i*.04,-1,r=.6))
        self.assertEqual(t.track.key,'5:turn');self.assertEqual(t.stats['right_anchors'],1)
        t.feed(row(2.,0));self.assertIsNone(t.track.key)

    def test_no_timed_transition(self):
        t=Landmarks()
        for i in range(40):t.feed(row(i*.04,-1,r=.6))
        self.assertEqual(t.track.key,'5:turn')
        for i in range(40,50):t.feed(row(i*.04,0))
        self.assertEqual(t.track.key,'5:after')
        for i in range(50,200):t.feed(row(i*.04,0))
        self.assertEqual(t.track.key,'5:after')

    def test_fail_closed_proposal(self):
        p=plan(reference=self.ref);t=SimpleNamespace(track=SimpleNamespace(key='1:after',travel=.5));m={'1:after':dict(low_m=1.,high_m=3.)}
        self.assertEqual(proposal(p,m,t,row(1))['reason'],'progress_ambiguous')
        self.assertEqual(proposal(p,m,t,row(1,duty=0))['reason'],'baseline_stop')
        t.track.travel=10.;self.assertEqual(proposal(p,m,t,row(1))['reason'],'phase_inconsistent')
        self.assertEqual(proposal(p,{},t,row(1))['reason'],'untrained_or_unsynchronized')

    def test_bad_limits(self):
        for kw in ({'vmax':0},{'lateral':float('nan')},{'accel':-1},{'brake':0}):
            with self.assertRaises(ValueError):plan(reference=self.ref,**kw)
