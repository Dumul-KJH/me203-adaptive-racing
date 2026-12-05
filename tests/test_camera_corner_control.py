import unittest
from dataclasses import replace
from racing.field.camera_corner_control import CameraCornerControl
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
