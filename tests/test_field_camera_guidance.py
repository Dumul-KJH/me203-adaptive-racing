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
