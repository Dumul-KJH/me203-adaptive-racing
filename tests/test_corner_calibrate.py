import unittest
from racing.field.corner_calibrate import summarize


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
    def test_missing_baseline(self):
        s=summarize([row(0),row(70,d=1)],None,1)
        self.assertIsNone(s["bilateral_row_median"])
        self.assertIsNone(s["row_delta"])


if __name__=="__main__":
    unittest.main()
