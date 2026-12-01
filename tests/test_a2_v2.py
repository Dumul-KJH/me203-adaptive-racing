"""V2 changes only; V1 source and experiments remain on the simulator base commit."""
import unittest
from dataclasses import replace
from test_a2_control import config, sensors, path, unavailable
from racing.control.controller import RacingController
from racing.control.pure_pursuit import lookahead_point
from racing.control.safety import SafetyController
from racing.interfaces import RangeSample, RangeStatus, STOP_REQUEST, TrackState


class V2Tests(unittest.TestCase):
    def test_far_turn_not_rejected_and_no_extrapolation(self):
        p=lookahead_point(((.1,0.),(.6,0.),(.6,.5),(.3,.5)),.5)
        self.assertAlmostEqual(p[0],.5)
        self.assertAlmostEqual(p[1],0.)
        with self.assertRaises(ValueError):
            lookahead_point(((.1,0.),(.2,.1)),.5)

    def test_near_behind_duplicate_and_loop_fail(self):
        for points in (((.1,0.),(-.2,.1),(.6,.3)),((.1,0.),(.1,0.),(.7,0.))):
            with self.subTest(points=points),self.assertRaises(ValueError):
                lookahead_point(points,.5)

    def test_normal_corner_not_lateral_fusion(self):
        gate=SafetyController(config())
        corner=TrackState(1.,True,centerline=((.08,0.),(.5,0.),(.5,.5)))
        self.assertFalse(gate.parallel_model_applicable(corner))
        self.assertTrue(gate.camera_agrees(sensors(left=2.32,right=.32),corner))
        self.assertFalse(gate.camera_agrees(sensors(left=2.32,right=.32),path()))

    def test_corner_sensor_fault_and_lost_camera_stop(self):
        ctrl=RacingController(config(allow_wall_fallback=True))
        self.assertGreater(ctrl.step(sensors(),path(.3),1.).motor_pwm,0)
        self.assertEqual(ctrl.step(sensors(t=1.1),unavailable(1.1),1.1),STOP_REQUEST)
        self.assertEqual(ctrl.last_reason,'corner_camera_unavailable')
        for name in ('left','front','right'):
            ctrl=RacingController(config())
            ss=replace(sensors(),**{name:RangeSample(1.,RangeStatus.TIMEOUT)})
            self.assertEqual(ctrl.step(ss,path(.3),1.),STOP_REQUEST)

    def test_hysteresis_waits_for_new_samples_and_duration(self):
        ctrl=RacingController(config(mode='pure_pursuit', restart_hold_s=.2, restart_samples=3))
        ctrl.step(sensors(front=.1),path(),1.)
        for t in (1.05,1.1,1.15):
            self.assertEqual(ctrl.step(sensors(t=t),path(t=t),t),STOP_REQUEST)
        self.assertGreater(ctrl.step(sensors(t=1.3),path(t=1.3),1.3).motor_pwm,0)

    def test_repeated_measurements_do_not_rearm(self):
        ctrl=RacingController(config(restart_hold_s=.05))
        ctrl.step(sensors(front=.1),unavailable(),1.)
        for t in (1.05,1.1,1.15):
            self.assertEqual(ctrl.step(sensors(t=1.05),unavailable(t),t),STOP_REQUEST)

    def test_fault_during_recovery_restarts_dwell(self):
        ctrl=RacingController(config())
        ctrl.step(sensors(front=.1),unavailable(),1.)
        ctrl.step(sensors(t=1.05),unavailable(1.05),1.05)
        ctrl.step(sensors(front=.1,t=1.1),unavailable(1.1),1.1)
        self.assertEqual(ctrl.step(sensors(t=1.25),unavailable(1.25),1.25),STOP_REQUEST)
        ctrl.reset()
        self.assertGreater(ctrl.step(sensors(),unavailable(),1.).motor_pwm,0)

    def test_brief_clear_gaps_do_not_restart(self):
        ctrl=RacingController(config())
        ctrl.step(sensors(),unavailable(),1.)
        for t in (1.05,1.15,1.25):
            self.assertEqual(ctrl.step(sensors(front=.1,t=t),unavailable(t),t),STOP_REQUEST)
            self.assertEqual(ctrl.step(sensors(t=t+.05),unavailable(t+.05),t+.05),STOP_REQUEST)
        self.assertGreater(ctrl.step(sensors(t=1.45),unavailable(1.45),1.45).motor_pwm,0)

    def test_policy_settings_validated(self):
        for kw in ({'restart_hold_s':0},{'restart_samples':1},{'restart_samples':2.5},
                   {'straight_heading_tolerance_rad':2.}):
            with self.subTest(kw=kw),self.assertRaises(ValueError):
                config(**kw)
