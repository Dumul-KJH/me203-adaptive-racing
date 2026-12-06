import unittest
from dataclasses import replace
from racing.field.camera_corner_control import CameraCornerControl, outside_line, recover_outside_allowed
from racing.field.image_corner import ImageCue
from racing.field.target_tune import Tuning


def args(direction=1,**kw):
    data=dict(expected=direction,cue=ImageCue(direction,False,3 if direction>0 else 9,9 if direction>0 else 3,58),
              stamp=1.,now=1.02,left=.16,right=.15,front=.8,normal=True,stop=.335,
              entry=.9,near=.08,baseline=0.,us_steer=0.,max_steer=.384,sonar_direction=0)
    data.update(kw)
    return data


class CameraCornerControlTest(unittest.TestCase):
    def test_mirror_and_widening_continuation(self):
        for direction in (-1,1):
            c=CameraCornerControl()
            start=c.update(**args(direction))
            self.assertGreater(direction*start,.65*.384)
            l,r=(.28,.13) if direction>0 else (.13,.28)
            hold=c.update(**args(direction,stamp=1.1,now=1.12,left=l,right=r,normal=False))
            self.assertGreater(direction*hold,.55*.384)
            confirmed=c.update(**args(direction,stamp=1.2,now=1.22,left=l,right=r,normal=False,
                                        sonar_direction=direction,baseline=direction*.384))
            self.assertAlmostEqual(confirmed,direction*.384)

    def test_vetoes_and_no_wrong_direction_start(self):
        for changes in (dict(cue=ImageCue(-1,False,9,3,58)),dict(left=.07),
                        dict(front=.40),dict(right=None),dict(sonar_direction=-1),
                        dict(stamp=.7),dict(expected=0),dict(normal=False)):
            self.assertIsNone(CameraCornerControl().update(**args(**changes)))

    def test_freshness_and_release(self):
        c=CameraCornerControl()
        self.assertIsNotNone(c.update(**args()))
        weak=ImageCue(0,False,3,9,58)
        self.assertIsNotNone(c.update(**args(cue=weak,stamp=1.1,now=1.12)))
        self.assertIsNone(c.update(**args(cue=weak,stamp=1.3,now=1.32)))
        self.assertIsNone(c.update(**args(cue=ImageCue(0,True,9,9,58),stamp=1.4,now=1.42)))
        self.assertIsNone(c.update(**args(stamp=1.5,now=1.52)))

    def test_progressive_entry_and_mirror(self):
        for direction in (-1,1):
            c=CameraCornerControl()
            l,r=(.19,.111) if direction>0 else (.111,.19)
            self.assertIsNone(c.update(**args(direction,left=l,right=r,
                                  entry_steer_frac=.25,outside_target=.04)))
            self.assertEqual(c.stage,"prepare")
            self.assertIsNone(c.started)
            early=c.update(**args(direction,left=l,right=r,front=.64,
                                  entry_steer_frac=.25,outside_target=.04))
            self.assertGreater(direction*early,0.)
            self.assertLessEqual(direction*early,.29*.384+1e-9)
            l,r=(.29,.13) if direction>0 else (.13,.29)
            later=c.update(**args(direction,stamp=1.1,now=1.12,left=l,right=r,
                                  normal=False,entry_steer_frac=.25,outside_target=.04))
            self.assertGreater(direction*later,direction*early)
            full=c.update(**args(direction,stamp=1.2,now=1.22,left=l,right=r,
                                 normal=False,sonar_direction=direction,
                                 baseline=direction*.384,
                                 entry_steer_frac=.25,outside_target=.04))
            self.assertAlmostEqual(full,direction*.384)

    def test_recover_outside_after_interrupted_preview(self):
        for direction in (-1,1):
            c=CameraCornerControl()
            l,r=(.19,.111) if direction>0 else (.111,.19)
            self.assertIsNotNone(c.update(**args(direction,left=l,right=r,front=.64,
                                 entry_steer_frac=.25,outside_target=.04)))
            self.assertIsNone(c.update(**args(direction,left=l,right=r,front=.64,
                 cue=ImageCue(-direction),stamp=1.1,now=1.12,
                 entry_steer_frac=.25,outside_target=.04)))
            self.assertEqual(c.stage,"recover")
            self.assertTrue(recover_outside_allowed(direction,l,r,True,.30,.04))
            wide=(.29,.13) if direction>0 else (.13,.29)
            self.assertFalse(recover_outside_allowed(direction,*wide,False,.30,.04))
            self.assertFalse(recover_outside_allowed(direction,*wide,True,.30,.04))
            c.interrupt(False,True)
            self.assertIsNone(c.started)
            self.assertIsNotNone(c.update(**args(direction,left=l,right=r,front=.64,
                                 stamp=1.2,now=1.22,entry_steer_frac=.25,outside_target=.04)))

    def test_outside_line_width_and_mirror(self):
        for direction in (-1,1):
            target,steer=outside_line(direction,.04,.15,.15,0.,3.,.384,.08)
            self.assertAlmostEqual(target,direction*.04)
            self.assertAlmostEqual(steer,-direction*.12)
            target,_=outside_line(direction,.04,.13,.13,0.,3.,.384,.08)
            self.assertAlmostEqual(target,direction*.02)
            self.assertEqual(outside_line(direction,.04,.07,.23,.2,3.,.384,.08),(0.,.2))
            self.assertIsNone(CameraCornerControl().update(**args(
                direction,left=.109 if direction<0 else .19,
                right=.109 if direction>0 else .19,
                entry_steer_frac=.25,outside_target=.04)))

    def test_bounded_and_opt_in(self):
        c=CameraCornerControl()
        self.assertIsNotNone(c.update(**args()))
        self.assertIsNone(c.update(**args(stamp=3.,now=3.02)))
        self.assertTrue(c.finished)
        self.assertFalse(Tuning().validate().camera_corner_control)
        self.assertTrue(replace(Tuning(),image_corner=True,course_prior_start=3,
                                camera_corner_control=True).validate().camera_corner_control)
        with self.assertRaises(ValueError):
            replace(Tuning(),camera_corner_control=True).validate()


if __name__=="__main__":
    unittest.main()
