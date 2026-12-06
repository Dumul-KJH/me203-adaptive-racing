import unittest
from racing.field.test_day_review import paired_intervals,compare,state


class TwoPassTests(unittest.TestCase):
    def pair(self):
        c=[dict(now_s=str(i*.04)) for i in range(3)]
        m=[dict(t=str(i*.04+.002),duty_applied='30') for i in range(3)]
        return c,m

    def test_interval_alignment(self):
        c,m=self.pair(); a=list(paired_intervals(c,m))
        self.assertEqual(len(a),2)
        self.assertAlmostEqual(sum(r[3] for r in a),.08)

    def test_bad_alignment_rejected(self):
        c,m=self.pair(); m[1]['t']='0.5'
        with self.assertRaises(ValueError):list(paired_intervals(c,m))

    def test_count_mismatch_rejected(self):
        c,m=self.pair()
        with self.assertRaises(ValueError):list(paired_intervals(c,m[:-1]))

    def test_incomplete_run_is_not_faster(self):
        a=dict(operator_three_laps_no_contact=True,log_integrity_ok=True,decision='REVIEW_NEXT_CANDIDATE_NOT_AUTHORIZED',phase_seconds={'straight_like':5.})
        b=dict(a,operator_three_laps_no_contact=False)
        r=compare(a,b,same_layout=True,official_a=90.,official_b=20.)
        self.assertFalse(r['comparable_official_times']);self.assertIsNone(r['official_seconds_saved'])

    def test_requires_same_layout_and_official_times(self):
        a=dict(operator_three_laps_no_contact=True,log_integrity_ok=True,decision='REVIEW_NEXT_CANDIDATE_NOT_AUTHORIZED',phase_seconds={})
        self.assertFalse(compare(a,a,official_a=90.,official_b=75.)['comparable_official_times'])
        self.assertFalse(compare(a,a,same_layout=True)['comparable_official_times'])
        self.assertEqual(compare(a,a,same_layout=True,official_a=90.,official_b=75.)['official_seconds_saved'],15.)

    def test_wall_and_stopped_precede_straight(self):
        row=dict(mode='US_ONLY',detail='{}',now_s='1.0')
        for name,value in [('left',.20),('right',.07)]:
            row.update({name+'_m':str(value),name+'_status':'ok',name+'_captured_at_s':'0.97'})
        m=dict(steering_rad='0.02')
        self.assertEqual(state(row,m,30,.4,.5,.075),'wall_approach')
        self.assertEqual(state(row,m,0,.4,.5,.075),'stopped')


if __name__=='__main__':unittest.main()
