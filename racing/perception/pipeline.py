"""B owns this stub. Replay-friendly, intentionally invalid until implemented."""
from racing.interfaces import TrackState


def process(frame, captured_at_s: float) -> TrackState:
    # TODO(B): real camera calibration and boundary detection.
    return TrackState(captured_at_s)
