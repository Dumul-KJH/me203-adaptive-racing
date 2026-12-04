from types import SimpleNamespace

import pytest

from racing.field.experiment import camera_perception, Failed
from racing.field.race_session import CameraGuidance
from racing.field.supervisor import SupervisorStop
from racing.fusion.params import FusionParams
from racing.interfaces import TrackState


def worker(track=None, error=None):
    return SimpleNamespace(latest=None if track is None else (track, ("STRAIGHT",) * 6),
                           error=error, clock=lambda: 10.0)


def test_camera_guidance_fresh_and_stale():
    track = TrackState(10.0, True, centerline=((0.4, 0.0),), confidence=0.8)
    guidance = CameraGuidance(worker(track), FusionParams().camera, False)
    assert guidance(10.05, None) is track
    assert guidance.summary()["usable_rate"] == 1
    with pytest.raises(SupervisorStop, match="CAMERA_GUIDANCE_LOST"):
        guidance(10.3, None)


@pytest.mark.parametrize("w", [worker(), worker(TrackState(10.0)), worker(
    TrackState(10.0, True, centerline=((0.4, 0.0),), confidence=0.1)),
    worker(TrackState(10.0, True, centerline=((0.4, 0.0),), confidence=0.8), "camera disconnected")])
def test_camera_loss_dry_diagnoses_live_stops(w):
    p = FusionParams().camera
    dry = CameraGuidance(w, p, True)
    assert not dry(10.0, None).valid
    assert dry.summary()["usable_rate"] == 0
    with pytest.raises(SupervisorStop, match="CAMERA_GUIDANCE_LOST"):
        CameraGuidance(w, p, False)(10.0, None)


def test_camera_perception_uses_local_geometry():
    p = camera_perception({"camera": {"height_m": 0.025, "tilt_deg": 11.8,
                                     "vfov_deg": 41.4, "lens_x_m": 0.21,
                                     "lens_y_m": 0.005}})
    assert p.height_m == 0.025
    assert p.lens_x_m == 0.21
    assert p.lens_y_m == 0.005
    assert not p.estimate_roll_height
    assert not p.estimate_pitch_from_front
    assert not p.problems()
    with pytest.raises(Failed):
        camera_perception({})
