from types import SimpleNamespace
import unittest

from racing.field.experiment import camera_perception, Failed
from racing.field.race_session import CameraGuidance
from racing.field.supervisor import SupervisorStop
from racing.fusion.params import FusionParams
from racing.interfaces import TrackState


def worker(track=None, error=None):
    return SimpleNamespace(latest=None if track is None else (track, ("STRAIGHT",) * 6),
                           error=error, clock=lambda: 10.0)


class CameraGuidanceTest(unittest.TestCase):
    def test_fresh_and_stale(self):
        track = TrackState(10.0, True, centerline=((0.4, 0.0),), confidence=0.8)
        guidance = CameraGuidance(worker(track), FusionParams().camera, False)
        self.assertIs(guidance(10.05, None), track)
        self.assertEqual(guidance.summary()["usable_rate"], 1)
        with self.assertRaisesRegex(SupervisorStop, "CAMERA_GUIDANCE_LOST"):
            guidance(10.3, None)

    def test_loss_dry_diagnoses_live_stops(self):
        p = FusionParams().camera
        for w in (worker(), worker(TrackState(10.0)), worker(
                TrackState(10.0, True, centerline=((0.4, 0.0),), confidence=0.1)),
                worker(TrackState(10.0, True, centerline=((0.4, 0.0),), confidence=0.8),
                       "camera disconnected")):
            with self.subTest(w=w):
                dry = CameraGuidance(w, p, True)
                self.assertFalse(dry(10.0, None).valid)
                self.assertEqual(dry.summary()["usable_rate"], 0)
                with self.assertRaisesRegex(SupervisorStop, "CAMERA_GUIDANCE_LOST"):
                    CameraGuidance(w, p, False)(10.0, None)

    def test_local_geometry(self):
        p = camera_perception({"camera": {"height_m": 0.025, "tilt_deg": 11.8,
                                         "vfov_deg": 41.4, "lens_x_m": 0.21,
                                         "lens_y_m": 0.005}})
        self.assertEqual(p.height_m, 0.025)
        self.assertEqual(p.lens_x_m, 0.21)
        self.assertEqual(p.lens_y_m, 0.005)
        self.assertFalse(p.estimate_roll_height)
        self.assertFalse(p.estimate_pitch_from_front)
        self.assertFalse(p.problems())
        with self.assertRaises(Failed):
            camera_perception({})


class CoherentBoundaryTest(unittest.TestCase):
    def test_wall_base_not_bottom_floor_gradient(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest("OpenCV and numpy not installed")
        from racing.field.camera_boundary import extract_boundary
        from racing.fusion.params import BoundaryParams
        im = np.full((240, 320, 3), 170, dtype=np.uint8)
        im[57:60] = 45
        for y in range(60, 240):
            im[y] = 165 - (y - 60) // 2
        # Vertical floor seam, not a coherent wall across columns.
        im[75:, 153:158] = 50
        rows = [v for _, v in extract_boundary(im, BoundaryParams()) if v is not None]
        self.assertGreaterEqual(len(rows), 40)
        self.assertTrue(all(54 <= y <= 64 for y in rows))

    def test_blank_image_is_not_wall(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest("OpenCV and numpy not installed")
        from racing.field.camera_boundary import extract_boundary
        from racing.fusion.params import BoundaryParams
        im = np.full((240, 320, 3), 100, dtype=np.uint8)
        self.assertTrue(all(v is None for _, v in extract_boundary(im, BoundaryParams())))
