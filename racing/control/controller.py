"""A owns this stub. No actual hardware access. Deliberately non-driving."""
from racing.interfaces import ControlCommand, SensorData, STOP_REQUEST, TrackState


class RacingController:
    def reset(self) -> None:
        pass

    def step(self, sensors: SensorData, track: TrackState, now_s: float) -> ControlCommand:
        # TODO(A): calibrated baseline, perception-assisted steering, safety and speed.
        return STOP_REQUEST
