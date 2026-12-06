"""Contract tests for segment approach prediction (no hardware)."""
import unittest

from racing.simulation.segment_approach import approach, replay_preview


class SegmentApproachTests(unittest.TestCase):
    def setUp(self):
        self.ref={"phase_bounds":{"5:after":[0.,1.5],"4:after":[2.,2.],
                                  "1:after":[3.,6.]}}
        self.env={key:dict(low=lo,high=hi,median=(lo+hi)/2,n=3)
                  for key,lo,hi in (("5:after",1.4,1.6),("4:after",.18,.23),
                                   ("1:after",2.9,3.1))}

    def test_approach_before_observed_landmark(self):
        self.assertEqual(approach(self.ref,self.env,"5:after",.5,80)["reason"],"cruise")
        out=approach(self.ref,self.env,"5:after",1.05,80)
        self.assertEqual(out["reason"],"approach")
        self.assertEqual(out["next_corner"],6)
        self.assertEqual(out["next_direction"],1)
        self.assertAlmostEqual(out["remaining_low_m"],.27)
        self.assertAlmostEqual(out["remaining_high_m"],.65)

    def test_no_cue_before_sync_or_after_overrun(self):
        self.assertEqual(approach(self.ref,self.env,None,0,30)["reason"],
                         "untrained_or_unsynchronized")
        self.assertEqual(approach(self.ref,self.env,"5:after",1.8,80)["reason"],
                         "phase_overrun")
        self.assertEqual(approach(self.ref,self.env,"4:after",.15,30)["reason"],
                         "short_connector")

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            approach(self.ref,self.env,"5:after",-1.,80)
        with self.assertRaises(ValueError):
            approach(self.ref,self.env,"5:after",1.,101.)

    def test_replay_reports_censored_prediction_not_success(self):
        # Observe C5, then enough straight travel to raise an approach cue.
        rows=[dict(now_s=0.,duty_applied=80.,debug=dict(turn_dir=-1))]
        rows.extend(dict(now_s=i/10,duty_applied=80.,debug=dict(turn_dir=0))
                    for i in range(1,12))
        result=replay_preview(self.ref,self.env,rows)
        self.assertFalse(result["actuation_enabled"])
        self.assertEqual(result["results"],{"censored_at_record_end":1})
        self.assertIsNone(result["median_lead_s"])

    def test_replay_observed_transition(self):
        rows=[dict(now_s=0.,duty_applied=80.,debug=dict(turn_dir=-1))]
        rows.extend(dict(now_s=i/10,duty_applied=80.,debug=dict(turn_dir=0))
                    for i in range(1,12))
        rows.append(dict(now_s=1.2,duty_applied=50.,debug=dict(turn_dir=1)))
        result=replay_preview(self.ref,self.env,rows)
        self.assertEqual(result["results"],{"predicted":1})
        self.assertGreater(result["median_lead_s"],0)
        self.assertEqual(result["target"],"baseline_turn_transition")


if __name__=="__main__":
    unittest.main()
