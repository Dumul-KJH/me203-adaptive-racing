import unittest
from dataclasses import replace
from racing.field.image_corner import ImageCornerTracker, ImageCue, ImageTurnMemory, with_image_cue, ImageEntryHandoff, entry_clearance
from racing.interfaces import TrackState


def shape(left,right,center):
    # At the image edges, side wall bases are lower than the central wall.
    out=[]
    for u in range(3,320,6):
        n=(u-3)//6
        if n<left:
            y=center+2+(left-n)*.8
        elif n>=53-right:
            y=center+2+(n-(53-right))*.8
        else:
            y=center
        out.append((u,y))
    return out


class ImageCornerTests(unittest.TestCase):
    def test_mirror_and_two_frames(self):
        for direction in (1,-1):
            tracker=ImageCornerTracker()
            self.assertFalse(tracker.update(shape(14,12,55),320,240,1.).bilateral)
            self.assertTrue(tracker.update(shape(14,12,55),320,240,1.04).bilateral)
            cue=shape(3,8,59) if direction==1 else shape(8,3,59)
            self.assertEqual(tracker.update(cue,320,240,1.08).direction,0)
            self.assertEqual(tracker.update(cue,320,240,1.12).direction,direction)
            self.assertEqual(tracker.update([],320,240,1.16).direction,0)
            self.assertEqual(tracker.update(cue,320,240,1.20).direction,0)

    def test_symmetric_or_stationary_not_turn(self):
        tracker=ImageCornerTracker()
        for i in range(10):
            self.assertEqual(tracker.update(shape(14,12,55),320,240,i*.04).direction,0)
        for i in range(4):
            self.assertEqual(tracker.update(shape(3,3,60),320,240,.4+i*.04).direction,0)

    def test_memory_direction_lock_and_exit(self):
        m=ImageTurnMemory()
        self.assertEqual(m.entry(ImageCue(1,False,3,8,59),1.),1)
        self.assertEqual(m.entry(ImageCue(-1,False,8,3,59),1.1),0)
        self.assertEqual(m.entry(ImageCue(0,False,3,8,59),1.2),1)
        self.assertEqual(m.entry(ImageCue(0,False,3,8,59),1.4),0)
        m.observe_turn(1,1.5)
        self.assertEqual(m.entry(ImageCue(-1),1.6),0)
        self.assertFalse(m.exit(True,2.))
        self.assertFalse(m.exit(True,2.))
        self.assertTrue(m.exit(True,2.04))
        self.assertFalse(m.exit(False,None))
        self.assertEqual(m.entry(ImageCue(-1),2.1),-1)

    def test_handoff_clearance_mirror(self):
        for direction in (1,-1):
            l,r=(.105,.14) if direction==1 else (.14,.105)
            args=dict(direction=direction,left=l,right=r,front=.8,stop=.335,
                      entry=.9,near=.08,normal=True,steer=-direction*.12)
            self.assertFalse(entry_clearance(**args,continuing=False))
            self.assertTrue(entry_clearance(**args,continuing=True))
            for change in (dict(left=.075),dict(right=.075),dict(front=.4),
                           dict(normal=False),dict(left=None)):
                self.assertFalse(entry_clearance(**dict(args,**change),continuing=True))

    def test_handoff_is_bounded_and_requires_current_evidence(self):
        h=ImageEntryHandoff()
        left=ImageCue(1,False,3,8,59)
        weak=ImageCue(0,False,4,8,59)
        self.assertEqual(h.update(left,1.,1.,1,True,False),1)
        self.assertEqual(h.update(weak,1.1,1.1,0,False,True),1)
        self.assertEqual(h.update(weak,1.12,1.12,0,False,False),0)
        self.assertTrue(h.pending(1.12))
        self.assertEqual(h.update(ImageCue(-1),1.14,1.14,0,False,True),0)
        self.assertEqual(h.update(None,None,1.16,0,False,True),0)
        self.assertEqual(h.update(weak,1.24,1.24,0,False,True),0)
        self.assertFalse(h.pending(1.7))
        h.reset()
        self.assertEqual(h.update(left,2.,2.,1,True,False),1)
        for i in range(1,7):
            now=2+i*.1
            self.assertEqual(h.update(left,now,now,0,False,True),1)
        self.assertEqual(h.update(left,2.7,2.7,0,False,True),0)

    def test_track_compatibility(self):
        v=TrackState(1.,True,centerline=((.4,0.),),confidence=.4)
        wrapped=with_image_cue(v,ImageCue(1))
        self.assertTrue(wrapped.fresh(1.1,.15))
        self.assertEqual(wrapped.centerline,v.centerline)
        self.assertEqual(wrapped.image_cue.direction,1)
        self.assertEqual(replace(wrapped,confidence=.6).image_cue,wrapped.image_cue)


if __name__=="__main__":
    unittest.main()
