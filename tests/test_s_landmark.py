import unittest
from racing.simulation.s_landmark import SLandmark


def tick(f,i,steer,left,right,front=.8,duty=30,valid=True):
    t=i*.1
    f.command(t,duty,steer)
    for n,v in [('left',left),('right',right),('front',front)]:
        f.observe(t,n,t,'ok' if valid else 'timeout',v if valid else None)


def run_pattern(f, duty=30, valid=True, right_turn=True):
    for i in range(20):tick(f,i,.25,.28,.07,duty=duty,valid=valid)
    for i in range(20,46):tick(f,i,-.25 if right_turn else .25,.07,.28,duty=duty,valid=valid)
    for i in range(46,50):tick(f,i,0.,.15,.16,duty=duty,valid=valid)


class SLandmarkTests(unittest.TestCase):
    def test_s_sequence(self):
        f=SLandmark();run_pattern(f)
        self.assertTrue(f.report()['post_s_candidate'])
        self.assertFalse(f.report()['physical_position_verified'])
        self.assertFalse(f.report()['usable_for_control'])

    def test_stationary_and_command_only(self):
        for duty,valid in ((0,True),(30,False)):
            f=SLandmark();run_pattern(f,duty=duty,valid=valid)
            self.assertFalse(f.report()['post_s_candidate'])

    def test_no_right_turn(self):
        f=SLandmark();run_pattern(f,right_turn=False)
        self.assertFalse(f.report()['post_s_candidate'])

    def test_duplicate_pair_not_counted(self):
        f=SLandmark()
        for i in range(20):
            t=i*.1;f.command(t,30,.25)
            for n,v in [('left',.28),('right',.07),('front',.8)]:
                f.observe(t,n,0.,'ok',v)
        self.assertEqual(f.state,'seek_left')

    def test_command_gap_discards_candidate(self):
        f=SLandmark();run_pattern(f)
        f.command(5.5,30,0.)
        self.assertFalse(f.report()['post_s_candidate'])

    def test_candidate_expires_with_motion(self):
        f=SLandmark();run_pattern(f)
        for i in range(50,125):tick(f,i,0.,.15,.16)
        self.assertFalse(f.report()['post_s_candidate'])

    def test_invalid_timing(self):
        f=SLandmark();f.command(1.,30,.25)
        with self.assertRaises(ValueError):f.observe(1.1,'left',1.2,'ok',.3)
        with self.assertRaises(ValueError):f.command(.9,30,0.)


if __name__=='__main__':unittest.main()
