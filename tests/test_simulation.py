"""Independent geometry/physics/sensor checks and real-A2 closed-loop regressions."""
from copy import deepcopy
import json
from math import pi, sin, cos, tan
from pathlib import Path
import tempfile
import unittest

from racing.control.config import ControllerConfig
from racing.interfaces import ControlCommand, RangeStatus
from racing.simulation.config import load_suite, validate, merge
from racing.simulation.geometry import ray_hit, clearance, local, world, convex_hull
from racing.simulation.tracks import Track, build_track
from racing.simulation.vehicle import Vehicle
from racing.simulation.sensors import SensorRig
from racing.simulation.runner import simulate, MODES
from racing.simulation.report import make_report

ROOT = Path(__file__).resolve().parents[1]


def suite():
    return load_suite(ROOT / 'racing/simulation/synthetic_suite.json')


def controller():
    return ControllerConfig.from_json(ROOT / 'tests/fixtures/a2_simulation.json')


class GeometryTests(unittest.TestCase):
    def test_frame_roundtrip_and_left_positive(self):
        pose = (2., 3., pi / 2)
        self.assertAlmostEqual(world((1., 0.), pose)[1], 4.)
        self.assertAlmostEqual(world((0., 1.), pose)[0], 1.)
        p = local(world((.7, -.2), pose), pose)
        self.assertAlmostEqual(p[0], .7)
        self.assertAlmostEqual(p[1], -.2)

    def test_ray_nearest_range_and_incidence(self):
        walls = [((4., -1.), (4., 1.)), ((2., -1.), (2., 1.))]
        self.assertEqual(ray_hit((0., 0.), (1., 0.), walls, 5.), (2., 1.))
        self.assertIsNone(ray_hit((0., 0.), (1., 0.), walls, 1.))
        self.assertIsNone(ray_hit((0., 0.), (0., 1.), walls, 5.))

    def test_full_rectangle_edge_contact_and_contained_wall(self):
        rectangle = [(0., 0.), (2., 0.), (2., 1.), (0., 1.)]
        self.assertEqual(clearance(rectangle, [((1., -2.), (1., 2.))]), 0.)
        self.assertEqual(clearance(rectangle, [((.2, .2), (.8, .2))]), 0.)
        self.assertAlmostEqual(clearance(rectangle, [((0., 2.), (2., 2.))]), 1.)

    def test_rotated_footprint_not_center_only(self):
        cfg = suite()['environment']['vehicle']
        car = Vehicle(1., 0., pi/2)
        self.assertEqual(clearance(car.footprint(cfg), [((0., .27), (2., .27))]), 0.)

    def test_track_endcaps_and_closed_seam(self):
        open_track = Track([(0., 0.), (3., 0.)], .8)
        self.assertEqual(len(open_track.walls), 4)
        self.assertAlmostEqual(open_track.project((1., .2))[0], 1.)
        closed = build_track(suite()['scenarios'][4]['track'])
        self.assertAlmostEqual(closed.at(closed.length + .2)[0], closed.at(.2)[0])
        self.assertEqual(len(closed.walls), 2 * len(closed.points))

    def test_invalid_track_geometry(self):
        for points in ([(0., 0.), (0., 0.)], [(0., 0.), (float('nan'), 0.)]):
            with self.assertRaises(ValueError):
                Track(points, .8)
        with self.assertRaises(ValueError):
            Track([(0., 0.), (1., 0.)], float('nan'))


class VehicleTests(unittest.TestCase):
    def test_acceleration_and_coast_are_finite(self):
        cfg = suite()['environment']['vehicle']
        car = Vehicle(0., 0., 0.)
        car.advance(ControlCommand(.25, 0.), .1, cfg, [((10., -10.), (10., 10.))])
        self.assertAlmostEqual(car.speed, .1)
        self.assertAlmostEqual(car.x, .005)
        before = car.x
        car.advance(ControlCommand(0., 0.), .05, cfg, [((10., -10.), (10., 10.))])
        self.assertGreater(car.speed, 0)
        self.assertGreater(car.x, before)

    def test_constant_steering_matches_circle_and_sign(self):
        cfg = suite()['environment']['vehicle']
        for angle in (.2, -.2):
            car = Vehicle(0., 0., 0., .75)
            car.advance(ControlCommand(.25, angle), .2, cfg, [((10., -10.), (10., 10.))])
            radius = cfg['wheelbase_m'] / tan(angle)
            heading = .75 * .2 / radius
            self.assertAlmostEqual(car.yaw, heading)
            self.assertAlmostEqual(car.x, radius * sin(heading))
            self.assertAlmostEqual(car.y, radius * (1 - cos(heading)))

    def test_swept_collision_prevents_tunneling(self):
        cfg = dict(suite()['environment']['vehicle'], speed_per_pwm_mps=10., max_speed_mps=10.,
                   max_substep_m=100., max_substep_yaw_rad=10.)
        car = Vehicle(0., 0., 0., 10.)
        hit, gap, _ = car.advance(ControlCommand(1., 0.), .5, cfg, [((2., -1.), (2., 1.))])
        self.assertTrue(hit)
        self.assertEqual(gap, 0.)

    def test_speed_and_steering_saturate(self):
        cfg = suite()['environment']['vehicle']
        a, b = Vehicle(0.,0.,0.,.3), Vehicle(0.,0.,0.,.3)
        walls = [((10.,-10.),(10.,10.))]
        a.advance(ControlCommand(1., 10.), .1, cfg, walls)
        b.advance(ControlCommand(1., cfg['max_steering_rad']), .1, cfg, walls)
        self.assertEqual(a, b)
        self.assertLessEqual(a.speed, cfg['max_speed_mps'])


class SensorTests(unittest.TestCase):
    def setUp(self):
        self.cfg = suite()['environment']['sensors']
        self.track = Track([(0.,0.),(8.,0.)],.8)
        self.car = Vehicle(.8,0.,0.)

    def test_geometric_ranges_and_capture_frame(self):
        ss, camera = SensorRig(self.cfg, 7).sample(0.,self.car,self.track)
        self.assertAlmostEqual(ss.left.distance_m,.32)
        self.assertAlmostEqual(ss.front.distance_m,6.95)
        self.assertAlmostEqual(ss.right.distance_m,.32)
        self.assertTrue(camera.valid)
        self.assertAlmostEqual(camera.centerline[0][0],.08)
        self.assertAlmostEqual(camera.centerline[0][1],0.)

    def test_no_return_is_timeout_not_infinity(self):
        cfg=merge(self.cfg, {'front':{'max_range_m':1.}})
        ss,_=SensorRig(cfg,7).sample(0.,self.car,self.track)
        self.assertEqual(ss.front.status,RangeStatus.TIMEOUT)
        self.assertIsNone(ss.front.distance_m)

    def test_delay_retains_original_timestamp_and_position(self):
        cfg=merge(self.cfg, {'front':{'delay_s':.1},'camera':{'delay_s':.1}})
        rig=SensorRig(cfg,7)
        ss,_=rig.sample(0.,self.car,self.track)
        self.assertEqual(ss.front.status,RangeStatus.MISSING)
        self.car.x=1.8
        ss,camera=rig.sample(.1,self.car,self.track)
        self.assertEqual(ss.front.captured_at_s,0.)
        self.assertAlmostEqual(ss.front.distance_m,6.95)
        self.assertEqual(camera.captured_at_s,0.)

    def test_packet_drop_keeps_old_sample_until_stale(self):
        cfg=merge(self.cfg, {'left':{'drop_windows':[[.05,1.]]}})
        rig=SensorRig(cfg,7)
        rig.sample(0.,self.car,self.track)
        for t in (.05,.1,.15,.2,.25):
            ss,_=rig.sample(t,self.car,self.track)
        self.assertEqual(ss.left.captured_at_s,0.)
        self.assertFalse(ss.left.fresh(.25,.2))

    def test_faults_missing_noise_and_reproducibility(self):
        cfg=merge(self.cfg, {'left':{'timeout_probability':1.},'right':{'missing_probability':1.},
                            'front':{'noise_std_m':.1},'camera':{'invalid_probability':1.}})
        r1=SensorRig(cfg,19).sample(0.,self.car,self.track)
        r2=SensorRig(cfg,19).sample(0.,self.car,self.track)
        self.assertEqual(r1,r2)
        self.assertEqual(r1[0].left.status,RangeStatus.TIMEOUT)
        self.assertEqual(r1[0].right.status,RangeStatus.MISSING)
        self.assertNotEqual(r1[0].front.distance_m,6.95)
        self.assertFalse(r1[1].valid)

    def test_camera_field_of_view(self):
        self.car.yaw=pi
        _,camera=SensorRig(self.cfg,7).sample(0.,self.car,self.track)
        self.assertFalse(camera.valid)


class ClosedLoopTests(unittest.TestCase):
    def test_actual_a2_straight_all_modes_and_determinism(self):
        s=suite()
        for mode in MODES:
            a=simulate(s,s['scenarios'][0],controller(),mode,7)
            b=simulate(s,s['scenarios'][0],controller(),mode,7)
            self.assertTrue(a['summary']['completed'])
            self.assertEqual(a['summary'],b['summary'])
            self.assertEqual(a['rows'],b['rows'])
            self.assertEqual(a['summary']['collision_count'],0)

    def test_timeout_failure_is_preserved(self):
        s=suite(); scenario=next(x for x in s['scenarios'] if x['name']=='long_front_timeout')
        scenario=deepcopy(scenario); scenario['overrides']['duration_s']=.5
        for mode in MODES:
            r=simulate(s,scenario,controller(),mode,7)['summary']
            self.assertFalse(r['completed'])
            self.assertEqual(r['progress_m'],0.)
            self.assertIn('front_unavailable',r['stop_reason_ticks'])
            self.assertIsNone(r['completion_time_s'])

    def test_normal_corner_sensor_disagreement(self):
        s=suite(); scenario=deepcopy(next(x for x in s['scenarios'] if x['name']=='normal_corner_observation'))
        scenario['overrides']['duration_s']=.2
        r=simulate(s,scenario,controller(),'pure_pursuit',7)
        self.assertNotIn('camera_ultrasonic_disagreement',r['summary']['stop_reason_ticks'])
        self.assertGreater(r['summary']['progress_m'], 0)
        self.assertAlmostEqual(r['rows'][0]['wall_error_m'],1.)
        self.assertAlmostEqual(r['rows'][0]['camera_first_y_m'],0.)

    def test_initial_collision_is_reported(self):
        s=suite(); scenario=deepcopy(s['scenarios'][0]); scenario['overrides']={'initial_lateral_m':.8}
        r=simulate(s,scenario,controller(),'wall',7)['summary']
        self.assertEqual(r['outcome'],'initial_collision')
        self.assertEqual(r['collision_count'],1)

    def test_closed_track_not_completed_at_seam_only(self):
        s=suite(); scenario=deepcopy(s['scenarios'][4]); track=build_track(scenario['track'])
        scenario['overrides']={'start_s_m':track.length-.01,'duration_s':.1}
        r=simulate(s,scenario,controller(),'pure_pursuit',7)['summary']
        self.assertFalse(r['completed'])

    def test_stop_restart_and_fallback_are_distinct(self):
        s=suite(); scenario=deepcopy(next(x for x in s['scenarios'] if x['name']=='camera_restarts'))
        scenario['overrides']['duration_s']=7.
        pp=simulate(s,scenario,controller(),'pure_pursuit',7)['summary']
        fb=simulate(s,scenario,controller(),'pure_pursuit_fallback',7)['summary']
        self.assertEqual(pp['stop_count'],3)
        self.assertEqual(pp['restart_count'],3)
        self.assertEqual(fb['stop_count'],0)

    def test_report_evidence_and_failed_run(self):
        s=suite(); scenario=deepcopy(s['scenarios'][0]); scenario['overrides']={'duration_s':.1}
        r=simulate(s,scenario,controller(),'wall',7)
        with tempfile.TemporaryDirectory() as d:
            make_report(Path(d),[r],{'test':True})
            data=json.loads((Path(d)/'summary.json').read_text())
            self.assertFalse(data['runs'][0]['completed'])
            self.assertTrue((Path(d)/data['runs'][0]['evidence']/'trajectory.csv').exists())
            self.assertIn('time_limit',(Path(d)/'index.html').read_text())
            self.assertIn('<svg',(Path(d)/'plots/straight.svg').read_text())

    def test_real_a2_closed_lap_and_coast_collision(self):
        s=suite()
        loop=simulate(s,s['scenarios'][4],controller(),'pure_pursuit',7)
        self.assertTrue(loop['summary']['completed'])
        self.assertGreaterEqual(loop['summary']['progress_m'],loop['track'].length)
        weak=next(x for x in s['scenarios'] if x['name']=='weak_deceleration')
        result=simulate(s,weak,controller(),'pure_pursuit',7)
        self.assertEqual(result['summary']['outcome'],'collision')
        self.assertEqual(result['summary']['collision_count'],1)
        self.assertFalse(result['summary']['completed'])
        self.assertEqual(result['rows'][-1]['motor_pwm'],0.)
        self.assertGreater(result['rows'][-1]['next_speed_mps'],0.)

    def test_invalid_environment_rejected(self):
        for override in ({'dt_s':0},{'vehicle':{'deceleration_mps2':0}},
                         {'sensors':{'left':{'period_s':.07}}},
                         {'sensors':{'front':{'timeout_probability':1.1}}}):
            with self.subTest(override=override),self.assertRaises(ValueError):
                validate(merge(suite()['environment'],override))
