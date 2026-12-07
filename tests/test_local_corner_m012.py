"""Independent offline geometry, uncertainty and original-D1 replay regressions."""
import json,math,os,subprocess,sys,tempfile,unittest
from pathlib import Path
import numpy as np
from racing.simulation.local_corner_geometry import (predict,jacobian,compatible,observe_async,footprint_clearance,MOUNTS)
from racing.simulation.local_corner_paths import curve,metrics,common_actions,envelope_gap,oracle_tracking
from racing.simulation.geometry import ray_hit
from racing.simulation.c2_feasibility import gap

class LocalGeometryTests(unittest.TestCase):
    def test_mounts_are_current_60_degree_axle_coordinates(self):
        self.assertEqual(MOUNTS[0][:2],(.240,.065));self.assertEqual(MOUNTS[2][:2],(.240,-.065))
        self.assertAlmostEqual(MOUNTS[0][2],math.pi/3);self.assertAlmostEqual(MOUNTS[2][2],-math.pi/3)
        self.assertEqual(MOUNTS[1][0],.261)
    def test_analytic_ranges_match_independent_polygon_raycast(self):
        walls=[]
        for rad in (.155,.605):
            theta=np.linspace(-math.pi/2,0,1500)
            xy=np.c_[rad*np.cos(theta),.38+rad*np.sin(theta)]
            walls.extend(zip(xy[:-1],xy[1:]));walls.extend([((-.9,.38-rad),(0,.38-rad)),((rad,.38),(rad,1.5))])
        for x,y,h in ((-.5,.01,.03),(-.2,-.01,-.02),(.05,.02,.15)):
            expected=predict([x,y,h,.38,.45])[0]
            for j,(mx,my,yaw) in enumerate(MOUNTS):
                origin=(x+mx*math.cos(h)-my*math.sin(h),y+mx*math.sin(h)+my*math.cos(h))
                hit=ray_hit(origin,(math.cos(h+yaw),math.sin(h+yaw)),walls,1.)
                if np.isfinite(expected[j]):self.assertIsNotNone(hit);self.assertAlmostEqual(expected[j],hit[0],places=5)
                else:self.assertIsNone(hit)
    def test_left_right_mirror_and_no_timeout_distance_credit(self):
        q=np.array([-.15,.01,.04,.38,.45]);mirror=q.copy();mirror[1:3]*=-1
        np.testing.assert_allclose(predict(q,1)[0],predict(mirror,-1)[0,::-1],equal_nan=True)
        all_timeout=np.array([np.nan,np.nan,np.nan]);keep,n=compatible(np.array([q,mirror]),all_timeout)
        self.assertEqual(n,0);self.assertTrue(keep.all())
    def test_straight_d_is_unobservable_and_approach_has_null_direction(self):
        a=predict([-.9,0,0,.38,.45],0);b=predict([-.4,0,0,.38,.45],0)
        np.testing.assert_allclose(a,b,equal_nan=True)
        _,valid,sv=jacobian([-.4,0,0,.38,.45]);self.assertEqual(sum(valid),3);self.assertLess(sv[-1],1e-7)
        _,valid,sv=jacobian([-.1,0,0,.38,.45]);self.assertGreater(sv[-1],1e-4)
    def test_async_margin_preserves_truth_and_timeout_only_widens_support(self):
        q=np.array([[-.2,0,0,.38,.45],[-.5,0,0,.38,.45]])
        obs=observe_async(q[0],speed=.317)
        keep,_=compatible(q,obs);self.assertTrue(keep[0])
        drop,_=compatible(q,obs,drop_index=1);self.assertTrue(np.all(~keep|drop))
        wide,_=compatible(q,obs,v_bound=2.175);self.assertTrue(np.all(~keep|wide))
    def test_geometry_and_outlier_can_reject_all_instead_of_force_pose(self):
        q=np.array([[-.4,0,0,.38,.45]])
        obs=predict(q)[0];obs[1]=.05
        keep,_=compatible(q,obs,error_m=.005,beam_deg=0,ages=(0,0,0));self.assertFalse(keep.any())
    def test_original_gap_and_new_vectorized_footprint_agree(self):
        q=curve();states=np.c_[q.T,np.full(q.shape[1],.38),np.full(q.shape[1],.45)]
        self.assertAlmostEqual(footprint_clearance(states).min(),gap(q),places=12)
    def test_ramp_vs_centerline_and_no_silent_6cm_relaxation(self):
        m=metrics(curve());self.assertLess(m['max_left_rad'],.3844);self.assertGreater(m['geometry_gap_m'],.06)
        self.assertGreater(math.atan(.18/.38),.3844);self.assertAlmostEqual(m['initial_steer_rad'],0.)
        self.assertLess(m['max_steer_per_m']*1.45,6.)
    def test_heading_and_lateral_entry_are_actual_initial_conditions(self):
        q=curve(e=.02,psi=.03)
        self.assertAlmostEqual(q[0,0],-.55);self.assertAlmostEqual(q[1,0],.02);self.assertAlmostEqual(q[2,0],.03)
    def test_uncertain_state_cannot_be_dropped_to_make_action_feasible(self):
        safe=np.array([[-.6,0,0,.38,.45]])
        unsafe=np.array([[-.6,.15,0,.38,.42]])
        a=common_actions(safe);b=common_actions(np.vstack([safe,unsafe]))
        self.assertTrue(any(v['feasible_006'] for v in a));self.assertFalse(any(v['feasible_006'] for v in b))
    def test_common_action_can_exist_without_precise_longitudinal_pose(self):
        q=np.array([[-.7,0,0,.38,.45],[-.4,0,0,.38,.45]])
        ans=common_actions(q)
        self.assertTrue(next(a for a in ans if a['target_rad']==.1)['feasible_006'])
    def test_oracle_tracking_obeys_explicit_field_slew_and_steering(self):
        r=oracle_tracking(.317,lag=.08)
        self.assertTrue(r['endpoint_reached']);self.assertLessEqual(r['max_rate_rad_s'],6.+1e-9)
        self.assertLessEqual(r['max_steer_rad'],.4049);self.assertGreater(r['geometry_gap_m'],.06)
    def test_pose_error_reduces_full_corner_margin(self):
        q=curve();exact=np.array([[-.55,0,0,.38,.45]])
        uncertain=np.vstack([exact,[-.50,.03,.05,.36,.42]])
        self.assertLess(envelope_gap(q,uncertain,stride=1),envelope_gap(q,exact,stride=1))

class HistoricalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        archive=os.environ.get('ME203_D1_ARCHIVE');source=os.environ.get('ME203_D1_SOURCE')
        if not archive or not source:raise unittest.SkipTest('set archive and exact D1 source to replay external recordings')
        output=subprocess.check_output([sys.executable,'scripts/local_corner_m0.py',archive,'--source',source],text=True)
        cls.rows=json.loads(output)
    def test_all_9_records_and_terminal_causes_reproduced(self):
        self.assertEqual(len(self.rows),9)
        for r in self.rows:
            self.assertEqual(r['first_command_mismatch_steps'],[])
            self.assertEqual(r['replay_end'],None if r['summary_end']=='ctrl-c' else r['summary_end'])
    def test_low_wide_pause_loss_and_no_relaxation(self):
        r=next(r for r in self.rows if '150951' in r['run'])
        self.assertEqual(r['original_low_c6_rows'],46);self.assertEqual(r['original_low_relaxed_rows'],0)
        self.assertGreater(r['mode_counts']['ANGLED_CORNER_WIDE'],0);self.assertGreater(r['mode_counts']['ANGLED_TURN_PAUSE'],0)
        self.assertEqual(r['pause_calls'][-1]['result'],'ANGLED_TURN_EVIDENCE_LOST')
        self.assertGreater(r['pause_calls'][-1]['seen_age'],.45)
        self.assertLess(r['pause_calls'][-1]['turn_age'],5.)
    def test_dirty_status_and_failed_front_or_left_regressions(self):
        self.assertEqual(sum(r['git']['dirty'] for r in self.rows),4)
        self.assertEqual(sum(r['replay_end']=='FRONT_CLEARANCE' for r in self.rows),5)
        self.assertEqual(sum(r['replay_end']=='SIDE_CONTACT_LEFT' for r in self.rows),2)

if __name__=='__main__':unittest.main()
