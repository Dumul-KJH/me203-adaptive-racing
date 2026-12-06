import unittest
from racing.simulation.track_topology import TurnDetector, Turn, Topology, ApproachCue


class TopologyTests(unittest.TestCase):
    def test_sequence_and_s_exit(self):
        t=Topology(known_start=True)
        for i,d in enumerate((1,1,1,1,-1,1)):
            self.assertTrue(t.accept(Turn(d,2*i,2*i+1,d*1.2)))
            self.assertEqual(t.post_s_candidate,i==4)
        self.assertEqual(t.cycles,1)
        self.assertEqual(t.report()['next_corner'],1)
        self.assertFalse(t.report()['usable_for_control'])

    def test_unknown_start_and_wrong_turn(self):
        self.assertFalse(Topology().accept(Turn(1,0,1,1.2)))
        t=Topology(True)
        self.assertFalse(t.accept(Turn(-1,0,1,-1.2)))
        self.assertTrue(t.lost)
        self.assertFalse(t.accept(Turn(1,2,3,1.2)))

    def test_duplicate_and_small_turn(self):
        t=Topology(True)
        e=Turn(1,0,1,1.2)
        self.assertTrue(t.accept(e))
        self.assertFalse(t.accept(e))
        self.assertTrue(t.lost)
        self.assertFalse(Topology(True).accept(Turn(1,0,1,.1)))

    def test_detector_direction_and_gap(self):
        d=TurnDetector()
        events=[]
        for i in range(1,31):
            e=d.feed(i*.2,.2,.10 if i<=12 else 0.,True)
            if e:events.append(e)
        self.assertEqual(len(events),1)
        self.assertEqual(events[0].direction,1)
        d=TurnDetector()
        for i in range(1,9):d.feed(i*.2,.2,.10,True)
        self.assertIsNone(d.feed(2.,.4,0.,False))
        for i in range(11,25):self.assertIsNone(d.feed(i*.2,.2,0.,True))
        self.assertEqual(d.bad,1)

    def test_cue_requires_context_and_distinct_reads(self):
        c=ApproachCue()
        for t in (0.,.15,.30,.45,.60):
            c.feed(t,'front',t,'ok',.8,False)
            c.feed(t,'left',t,'ok',.15,False)
        r=c.feed(.9,'front',.9,'ok',.5,True)
        self.assertFalse(r['prepare'])
        self.assertFalse(c.feed(.91,'front',.9,'ok',.5,True)['prepare'])
        c.feed(.92,'left',.92,'ok',.25,True)
        self.assertTrue(c.feed(1.,'front',1.,'ok',.5,True)['prepare'])
        self.assertTrue(c.feed(1.02,'left',1.02,'ok',.25,True)['corroborated'])
        self.assertFalse(c.feed(1.03,'right',1.03,'ok',.1,False)['prepare'])
        self.assertFalse(c.feed(1.04,'left',1.04,'timeout',None,True)['corroborated'])
        self.assertFalse(c.feed(1.06,'front',1.06,'timeout',None,True)['prepare'])

    def test_stale_and_future(self):
        c=ApproachCue()
        for t in (0.,.1,.2,.3,.4):c.feed(t,'front',t,'ok',.8,True)
        c.feed(.7,'front',.5,'ok',.4,True)
        self.assertFalse(c.feed(.8,'front',.6,'ok',.4,True)['prepare'])
        with self.assertRaises(ValueError):c.feed(.9,'front',1.,'ok',.4,True)


if __name__=='__main__':unittest.main()
