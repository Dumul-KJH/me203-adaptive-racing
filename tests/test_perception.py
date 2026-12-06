"""Hardware-free tests for the racing camera geometry, perception and shake compensation.

The camera images here are synthetic (wall-floor boundaries rendered from the
simulator track with a known camera pose). Passing tests do not show that the
real camera image can be segmented; they check the geometry and the logic.
"""
import math
import random
import unittest
from dataclasses import replace

from racing.interfaces import RangeSample, RangeStatus, SensorData
from racing.fusion.camera_model import CameraPose, PinholeCamera
from racing.fusion.params import BoundaryParams, PerceptionParams
from racing.fusion.perception import WallPerception
from racing.fusion.sim import (Arc, SimParams, Simulator, Straight, Track, params_for_sim,
                               render_boundary)

try:
    import numpy as np
except ImportError:          # CI without numpy
    np = None

LENS_X = 0.215                # simulator lens position (rear axle -> lens)
SENSOR_X = 0.185              # simulator side sensor position
OFFSET = 0.075                # side sensor offset from the centreline


def perception_params(**changes) -> PerceptionParams:
    return replace(PerceptionParams(lens_x_m=LENS_X, front_sensor_ahead_of_lens_m=0.051), **changes)


def side_sensors(y0, yaw, half=0.225, t=0.0):
    """Exact side ultrasonic distances in a straight corridor along the x axis."""
    sy = y0 + SENSOR_X * math.sin(yaw)
    left = (half - (sy + OFFSET * math.cos(yaw))) / math.cos(yaw)
    right = ((sy - OFFSET * math.cos(yaw)) + half) / math.cos(yaw)
    return SensorData(RangeSample(t, RangeStatus.OK, left), RangeSample(t, RangeStatus.TIMEOUT),
                      RangeSample(t, RangeStatus.OK, right))


class CameraModelTest(unittest.TestCase):
    def setUp(self):
        self.cam = PinholeCamera(320, 240, math.radians(48))

    def test_ground_round_trip(self):
        pose = CameraPose(math.radians(9), math.radians(2), 0.026)
        for x, y in ((0.3, 0.2), (0.5, -0.1), (0.9, 0.0)):
            u, v = self.cam.project_ground(x, y, pose)
            gx, gy = self.cam.ground_from_pixel(u, v, pose)
            self.assertAlmostEqual(gx, x, places=9)
            self.assertAlmostEqual(gy, y, places=9)

    def test_above_horizon_is_not_floor(self):
        pose = CameraPose(math.radians(8), 0.0, 0.024)
        self.assertIsNone(self.cam.ground_from_pixel(160, 0, pose))

    def test_vanishing_point_gives_pitch_and_yaw(self):
        pose = CameraPose(math.radians(10), math.radians(3), 0.024)
        yaw = math.radians(5)
        u, v = self.cam.project_direction(math.cos(yaw), math.sin(yaw), 0.0, pose)
        pitch, found_yaw = self.cam.pitch_yaw_from_vanishing_point(u, v, pose.roll_rad)
        self.assertAlmostEqual(math.degrees(pitch), 10.0, places=6)
        self.assertAlmostEqual(math.degrees(found_yaw), 5.0, places=6)

    def test_low_camera_is_pitch_sensitive(self):
        # Why the pitch must be estimated: 1 deg moves a point 50 cm ahead by > 10 %.
        rest = CameraPose(math.radians(8), 0.0, 0.024)
        u, v = self.cam.project_ground(0.5, 0.0, rest)
        x, _ = self.cam.ground_from_pixel(u, v, replace(rest, pitch_rad=math.radians(9)))
        self.assertLess(x, 0.45)


class StraightPerceptionTest(unittest.TestCase):
    """Straight corridor, car off-centre, wrong pitch / roll / height."""

    def setUp(self):
        self.fusion = params_for_sim(SimParams())
        self.cam = PinholeCamera(320, 240, math.radians(48))
        self.track = Track([Straight(10.0)], 0.45)

    def run_frames(self, pp, pose, y0=0.05, yaw=0.0, frames=40, noise=0.0, sensors=True):
        per = WallPerception(pp, self.fusion)
        rng = random.Random(1)
        idx = self.track.nearest_global(5.0, y0)
        state = None
        for k in range(frames):
            t = k / 30
            cols = render_boundary(self.track, self.cam, pose, 5.0 + LENS_X * math.cos(yaw),
                                   y0 + LENS_X * math.sin(yaw), yaw, idx, 6, noise, 2.0, rng)
            state = per.update(cols, t, side_sensors(y0, yaw, t=t) if sensors else None)
        return per, state

    def test_exact_pose(self):
        pp = perception_params()
        per, state = self.run_frames(pp, CameraPose(pp.tilt_rad, 0.0, pp.height_m))
        self.assertEqual(per.debug.mode, "STRAIGHT")
        self.assertAlmostEqual(state.lateral_error_m, -0.05, delta=0.005)
        self.assertAlmostEqual(state.heading_error_rad, 0.0, delta=0.01)
        self.assertAlmostEqual(per.debug.camera_width_m, 0.45, delta=0.01)

    def test_pitch_error_is_measured(self):
        pp = perception_params()
        pose = CameraPose(pp.tilt_rad + math.radians(3), 0.0, pp.height_m)
        per, state = self.run_frames(pp, pose)
        self.assertEqual(per.debug.pitch_source, "VANISHING_POINT")
        self.assertAlmostEqual(per.debug.pitch_rad, pose.pitch_rad, delta=math.radians(0.2))
        self.assertAlmostEqual(state.lateral_error_m, -0.05, delta=0.01)

    def test_roll_and_height_from_ultrasonics(self):
        pp = perception_params()
        pose = CameraPose(pp.tilt_rad, math.radians(3), pp.height_m + 0.004)
        per, state = self.run_frames(pp, pose, y0=-0.05, frames=120)
        self.assertAlmostEqual(per.debug.roll_rad, pose.roll_rad, delta=math.radians(0.3))
        self.assertAlmostEqual(per.debug.height_m, pose.height_m, delta=0.002)
        self.assertAlmostEqual(state.lateral_error_m, 0.05, delta=0.015)

    def test_without_compensation_roll_breaks_the_estimate(self):
        pp = perception_params(estimate_pitch=False, estimate_roll_height=False)
        pose = CameraPose(pp.tilt_rad, math.radians(3), pp.height_m)
        _, state = self.run_frames(pp, pose, y0=-0.05, frames=5)
        self.assertTrue(state.lateral_error_m is None or abs(state.lateral_error_m - 0.05) > 0.05)

    def test_heading(self):
        pp = perception_params()
        per, state = self.run_frames(pp, CameraPose(pp.tilt_rad, 0.0, pp.height_m), y0=0.0, yaw=0.08)
        self.assertEqual(per.debug.mode, "STRAIGHT")
        self.assertAlmostEqual(state.heading_error_rad, -0.08, delta=0.01)

    def test_noisy_boundary_still_straight(self):
        pp = perception_params()
        per, state = self.run_frames(pp, CameraPose(pp.tilt_rad, 0.0, pp.height_m), noise=0.5)
        self.assertEqual(per.debug.mode, "STRAIGHT")
        self.assertAlmostEqual(state.lateral_error_m, -0.05, delta=0.03)

    def test_no_walls_is_invalid(self):
        per = WallPerception(perception_params(), self.fusion)
        state = per.update([(u, None) for u in range(3, 320, 6)], 1.0)
        self.assertFalse(state.valid)


class CornerPerceptionTest(unittest.TestCase):
    """Straight into a 90 deg left corner, camera pitched 2 deg more than at rest."""

    def setUp(self):
        self.fusion = params_for_sim(SimParams())
        self.cam = PinholeCamera(320, 240, math.radians(48))
        self.track = Track([Straight(3.0), Arc(0.6, math.radians(90)), Straight(3.0)], 0.45)

    def run_corner(self, pp, frames=20):
        per = WallPerception(pp, self.fusion)
        pose = CameraPose(pp.tilt_rad + math.radians(2), 0.0, pp.height_m)
        rng = random.Random(2)
        x0 = 2.75                                   # rear axle; the corner starts at x = 3.0
        idx = self.track.nearest_global(x0, 0.0)
        for k in range(frames):
            t = k / 30
            cols = render_boundary(self.track, self.cam, pose, x0 + LENS_X, 0.0, 0.0, idx, 6, 0.0, 2.0, rng)
            # Ultrasonic cone: nearest echo within +/- 10 deg (front_cone_rad).
            front = min(self.track.raycast(x0 + LENS_X + 0.051, 0.0, math.radians(a), idx, 2.0)[0]
                        for a in range(-10, 11, 2))
            sensors = SensorData(RangeSample(t, RangeStatus.TIMEOUT), RangeSample(t, RangeStatus.OK, front),
                                 RangeSample(t, RangeStatus.OK, 0.15))
            state = per.update(cols, t, sensors)
        return per, state, pose

    def test_front_wall_gives_pitch_and_left_bend(self):
        per, state, pose = self.run_corner(perception_params())
        self.assertEqual(per.debug.pitch_source, "FRONT_WALL")
        self.assertAlmostEqual(per.debug.pitch_rad, pose.pitch_rad, delta=math.radians(0.3))
        self.assertEqual(per.debug.mode, "BEND")
        self.assertTrue(state.valid)
        self.assertGreater(state.curvature_inv_m, 0.2)       # turns left before the corner starts
        self.assertIsNotNone(state.corner_distance_m)

    def test_front_wall_pitch_needs_the_sensor_position(self):
        per, _, _ = self.run_corner(perception_params(front_sensor_ahead_of_lens_m=None), frames=3)
        self.assertNotEqual(per.debug.pitch_source, "FRONT_WALL")


class PerceptionParamsTest(unittest.TestCase):
    def test_lens_position_must_be_measured(self):
        self.assertTrue(any("lens_x_m" in issue for issue in PerceptionParams().problems()))
        with self.assertRaises(ValueError):
            WallPerception(PerceptionParams(), params_for_sim(SimParams()))
        self.assertEqual(perception_params().problems(), [])

    def test_boundary_params(self):
        self.assertEqual(BoundaryParams().problems(), [])
        self.assertTrue(BoundaryParams(column_step_px=0).problems())


class ClosedLoopTest(unittest.TestCase):
    def test_one_lap_with_bounce(self):
        # SIMULATION ONLY: example track, synthetic boundary, assumed bounce.
        sim = SimParams(camera_mode="perception", bounce_pitch_rad=math.radians(1.5),
                        bounce_roll_rad=math.radians(1.0), bounce_height_m=0.002,
                        camera_pitch_error_rad=math.radians(1.0))
        result = Simulator(sim).run(laps=1, max_time_s=40.0)
        self.assertTrue(result.finished, result.stop_reason)
        self.assertEqual(result.collisions, 0)
        self.assertLess(result.camera_stats["pitch_err_mean_deg"], 1.0)


@unittest.skipIf(np is None, "numpy is not installed")
class BoundaryTest(unittest.TestCase):
    def image(self):
        rng = np.random.default_rng(0)
        img = np.clip(rng.normal(120, 4, (240, 320, 3)), 0, 255).astype(np.uint8)
        bottom = (100 + 0.1 * np.arange(320)).astype(int)
        for u in range(320):
            if not 150 <= u <= 200:                  # a gap with no wall
                img[:bottom[u] + 1, u] = (230, 230, 230)
        img[205, :] = 60                             # one-row dark line on the floor
        return img, bottom

    def test_boundary_rows(self):
        from racing.fusion.boundary import extract_boundary
        img, bottom = self.image()
        columns = extract_boundary(img)
        self.assertEqual(len(columns), len(range(3, 320, 6)))
        for u, v in columns:
            if 150 <= u <= 200:
                self.assertIsNone(v)
            else:
                self.assertEqual(v, bottom[int(u)])

    def test_fixed_floor_colour(self):
        from racing.fusion.boundary import extract_boundary
        img, bottom = self.image()
        columns = extract_boundary(img, BoundaryParams(floor_color_bgr=(120, 120, 120)))
        self.assertEqual(columns[0][1], bottom[3])

    def test_racing_camera_hook(self):
        from racing.fusion.run_course import RacingCamera
        img, _ = self.image()
        per = WallPerception(perception_params(), params_for_sim(SimParams()))
        camera = RacingCamera(lambda: img, lambda frame: frame, per, BoundaryParams(), clock=lambda: 2.0)
        state = camera(2.0, side_sensors(0.0, 0.0, t=2.0))
        self.assertEqual(state.captured_at_s, 2.0)
        self.assertEqual(len(camera.log_fields()), 6)
        missing = RacingCamera(lambda: None, lambda frame: frame, per, BoundaryParams(), clock=lambda: 3.0)
        self.assertFalse(missing(3.0, side_sensors(0.0, 0.0, t=3.0)).valid)


if __name__ == "__main__":
    unittest.main()
