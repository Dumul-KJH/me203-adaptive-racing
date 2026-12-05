import unittest
from dataclasses import replace
from racing.field.image_corner import ImageCornerTracker, ImageCue, ImageTurnMemory, with_image_cue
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

    def test_track_compatibility(self):
        v=TrackState(1.,True,centerline=((.4,0.),),confidence=.4)
        wrapped=with_image_cue(v,ImageCue(1))
        self.assertTrue(wrapped.fresh(1.1,.15))
        self.assertEqual(wrapped.centerline,v.centerline)
        self.assertEqual(wrapped.image_cue.direction,1)
        self.assertEqual(replace(wrapped,confidence=.6).image_cue,wrapped.image_cue)


if __name__=="__main__":
    unittest.main()
