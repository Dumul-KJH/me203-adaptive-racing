import unittest
import numpy as np
from racing.simulation.local_m3_estimator import LocalEstimator
from racing.simulation.local_m3_planner import rollout,gaps
from racing.simulation.local_corner_geometry import predict
from scripts.local_corner_station import collect

class EstimatorTests(unittest.TestCase):
    def test_duplicate_and_timeout_never_become_free_space(self):
        e=LocalEstimator();e.propagate(.032,0,0);count=e.active.sum()
        self.assertEqual(e.update(0,0,'timeout'),'unavailable');self.assertEqual(e.active.sum(),count)
        self.assertEqual(e.update(0,0,'ok',.8),'duplicate')
    def test_capture_time_buffer_uses_past_state(self):
        e=LocalEstimator();before=e.capture_states(0).copy();e.propagate(.1,80,.3)
        np.testing.assert_allclose(e.capture_states(0),before);self.assertGreater(e.cells[:,0].mean(),before[:,0].mean())
        self.assertEqual(e.update(0,-1,'ok',.2),'outside_capture_buffer')
    def test_missing_history_reexpands_instead_of_false_certainty(self):
        e=LocalEstimator(window=.3);e.propagate(.032,0,0);e.update(1,0,'ok',.6);small=e.active.sum()
        e.propagate(.5,0,0);self.assertGreaterEqual(e.active.sum(),small)
    def test_known_and_soft_prior_have_different_authority(self):
        a=LocalEstimator(prior='none');b=LocalEstimator(prior='prior');c=LocalEstimator(prior='known')
        self.assertEqual(a.active.sum(),b.active.sum());self.assertLess(c.active.sum(),a.active.sum())
        self.assertGreater(b.weights[b.cells[:,9]==1].sum(),.5)
    def test_truth_is_evaluation_only_and_initial_coverage(self):
        e=LocalEstimator();self.assertTrue(e.contains(np.array([-.55,.02,.05,.38,.45])))
        self.assertFalse(e.contains(np.array([-2.,0,0,.38,.45])))
    def test_single_outlier_does_not_permanently_prune(self):
        e=LocalEstimator();e.propagate(.032,0,0);e.update(1,0,'ok',.05)
        self.assertTrue(e.active.any());e.propagate(.8,0,0);self.assertEqual(e.active.sum(),len(e.cells))
    def test_braking_and_initial_minimum_are_separate(self):
        e=LocalEstimator(prior='known');cells=e.support();cells[:,8]=.5
        future,g,initial,after=rollout(cells,.1,0,.4,True)
        self.assertGreaterEqual(initial,g);self.assertLess(future[:,8].max(),.01)
        self.assertTrue(np.isfinite(after))
    def test_station_tool_cannot_open_actuator(self):
        from racing.field.hardware import open_hardware
        hw=open_hardware(True,dry=True,motor=False,camera=False,sensors=('left','front','right'))
        try:r=collect(hw,'test',[-.2,0,0],2)
        finally:hw.close()
        self.assertFalse(r['motor_opened']);self.assertEqual(len(r['samples']),6)

    def test_snapshot_retains_latest_echo_per_sensor_despite_delivery_delay(self):
        e=LocalEstimator(window=0.)
        for i in range(1,7):
            now=i*.032;e.propagate(now,0,0)
            sensor=(i-1)%3;distance=float(predict([-.55,0,0,.38,.45])[0,sensor])
            e.update(sensor,max(0.,now-.032),'ok',distance)
        self.assertEqual(len(e.events),3)
        self.assertEqual({v[2] for v in e.events},{0,1,2})
        self.assertLess(e.active.sum(),len(e.cells))
    def test_initial_minimum_and_future_gap_are_not_interchangeable(self):
        e=LocalEstimator(prior='known');s=e.support();s[:,8]=.317
        _,g,initial,future=rollout(s,0.,.317,.12)
        self.assertLessEqual(g,initial);self.assertLessEqual(g,future)
    def test_known_wrong_prior_releases_on_distinct_contradictions(self):
        e=LocalEstimator(prior='known',expected_direction=-1)
        # Force disjoint observation support as a deterministic pruning regression.
        penalty=np.where(e.cells[:,9]==1,0.,6.)
        from collections import deque
        e.events=deque((i*.032,penalty,i%3) for i in range(3));e.now=.064;e.recompute()
        self.assertTrue(e.direction_released)
        self.assertTrue(e.active[e.cells[:,9]==1].any())

    def test_outside_geometry_and_initial_grid_are_distinguished(self):
        e=LocalEstimator()
        self.assertEqual(e.loss_reason(np.array([-.55,0,0,.6,.7])),'geometry_mismatch')
        self.assertEqual(e.loss_reason(np.array([-2.,0,0,.38,.45])),'initial_grid_coverage')
    def test_future_capture_is_rejected_and_not_an_observation(self):
        e=LocalEstimator();count=e.observed
        self.assertEqual(e.update(0,1.,'ok',.2),'outside_capture_buffer')
        self.assertEqual(e.observed,count)
        e.propagate(.032,0,0)
        self.assertEqual(e.update(0,0.,'ok',.18),'accepted')

class SensorPredictionEquivalenceTests(unittest.TestCase):
    def test_single_mount_matches_original_all_mount_rays(self):
        from racing.simulation.local_m3_estimator import sensor_predictions,association
        e=LocalEstimator(.5,'prior',1)
        for i in range(5):
            e.propagate((i+1)*.096,50.,.2 if i%2 else -.2)
            cells=e.cells
            for sensor in range(3):
                actual=sensor_predictions(cells,sensor)
                expected=np.empty_like(actual)
                for j,angle in enumerate((0.,-5.,5.)):
                    for direction in (1,-1):
                        mask=cells[:,9]==direction
                        expected[j,mask]=predict(cells[mask,:5],direction,angle)[:,sensor]
                np.testing.assert_allclose(actual,expected,rtol=0,atol=0,equal_nan=True)
                np.testing.assert_array_equal(association(cells,sensor,actual[0]),association(cells,sensor))
