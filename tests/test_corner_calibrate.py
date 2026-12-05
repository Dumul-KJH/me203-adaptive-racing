import unittest
from racing.field.corner_calibrate import summarize, alignment, parse_known_pose


def row(y,d=0,b=0,valid=1,stamp=1.):
    r=dict(row=y,direction=d,bilateral=b,usable=valid,now_s=stamp)
    for n in ("left","front","right"):
        r.update({n+"_status":"ok",n+"_m":".15",n+"_captured_at_s":str(stamp)})
    return r


class CalibrationTests(unittest.TestCase):
    def test_baseline_and_delta(self):
        s=summarize([row(60,b=1),row(62,b=1),row(64,b=1)],None,1)
        self.assertEqual(s["bilateral_row_median"],62)
        s=summarize([row(80,d=1),row(82,d=1),row(0,valid=0)],62,1)
        self.assertEqual(s["row_delta"],19)
        self.assertEqual(s["matching"],2)
        self.assertEqual(s["left_samples"],1)
    def test_alignment(self):
        args=(.075,.40,.50,4.,1.)
        offset,hint=alignment(.19,.11,*args)
        self.assertAlmostEqual(offset,4.)
        self.assertEqual(hint,"OK")
        self.assertEqual(alignment(.15,.15,*args)[1],"MOVE RIGHT")
        self.assertEqual(alignment(.23,.07,*args)[1],"MOVE LEFT")
        self.assertEqual(alignment(None,.11,*args),(None,"UNKNOWN"))
        self.assertEqual(alignment(.50,.11,*args),(None,"NON_CORRIDOR"))

    def test_known_pose_units_and_sign(self):
        p=parse_known_pose("-25 -4 45")
        self.assertEqual(p["x_m"],-.25)
        self.assertEqual(p["y_m"],-.04)
        self.assertAlmostEqual(p["yaw_rad"],.7853981633974483)

    def test_known_pose_rejects_bad_input(self):
        for mark in ("", "25", "nan 0 0", "0 inf 0", "0 0 180", "-321 0 0", "1 2 3 4"):
            with self.subTest(mark=mark), self.assertRaises(ValueError):
                parse_known_pose(mark)

    def test_missing_baseline(self):
        s=summarize([row(0),row(70,d=1)],None,1)
        self.assertIsNone(s["bilateral_row_median"])
        self.assertIsNone(s["row_delta"])


if __name__=="__main__":
    unittest.main()
