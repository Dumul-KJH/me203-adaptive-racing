# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v1 - 12 V supply: line tracing + traffic light, then side-sonar racing (commit d9a8222, 2026-12-07)
# File    : racing/interfaces.py
# Role    : Shared data types (sensor samples, statuses) used by the controllers.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Hardware-independent initial contract. No GPIO or motion side effects."""
from dataclasses import dataclass
from enum import Enum
from math import isfinite
from typing import Optional, Tuple

Point = Tuple[float, float]


# Result of one ultrasonic ping: OK (valid echo), TIMEOUT (nothing within range), INVALID or MISSING.
class RangeStatus(str, Enum):
    OK = "ok"
    TIMEOUT = "timeout"
    INVALID = "invalid"
    MISSING = "missing"


# One timestamped ultrasonic reading from a named sensor.
@dataclass(frozen=True)
class RangeSample:
    captured_at_s: float
    status: RangeStatus
    distance_m: Optional[float] = None

    # Reject inconsistent samples: OK needs a finite positive distance, other statuses no distance.
    def __post_init__(self):
        if not isfinite(self.captured_at_s):
            raise ValueError("invalid timestamp")
        if self.status == RangeStatus.OK:
            if self.distance_m is None or not isfinite(self.distance_m) or self.distance_m <= 0:
                raise ValueError("OK range must be finite and positive")
        elif self.distance_m is not None:
            raise ValueError("unavailable range must be None")

    # True for an OK sample no older than max_age_s at time now_s.
    def fresh(self, now_s: float, max_age_s: float) -> bool:
        return self.status == RangeStatus.OK and 0 <= now_s - self.captured_at_s <= max_age_s


# Latest left / front / right readings (shared interface type; the side-sonar racer uses left and right only).
@dataclass(frozen=True)
class SensorData:
    left: RangeSample
    front: RangeSample
    right: RangeSample


# Camera track estimate: boundaries, centreline and errors (shared interface type; not used by the side-sonar racer).
@dataclass(frozen=True)
class TrackState:
    captured_at_s: float
    valid: bool = False
    left_boundary: Tuple[Point, ...] = ()
    right_boundary: Tuple[Point, ...] = ()
    centerline: Tuple[Point, ...] = ()
    lateral_error_m: Optional[float] = None
    heading_error_rad: Optional[float] = None
    curvature_inv_m: Optional[float] = None
    corner_distance_m: Optional[float] = None
    confidence: float = 0.0

    # Validate the estimate: a valid track needs a centreline, an invalid one must carry no usable data.
    def __post_init__(self):
        if not isfinite(self.captured_at_s) or not 0 <= self.confidence <= 1:
            raise ValueError("invalid timestamp or confidence")
        if self.valid and not self.centerline:
            raise ValueError("valid track requires a centerline")
        if not self.valid and (self.left_boundary or self.right_boundary or self.centerline or self.confidence != 0 or any(v is not None for v in (self.lateral_error_m, self.heading_error_rad, self.curvature_inv_m, self.corner_distance_m))):
            raise ValueError("invalid track must not expose usable data")
        for points in (self.left_boundary, self.right_boundary, self.centerline):
            if any(len(p) != 2 or not all(isfinite(v) for v in p) for p in points):
                raise ValueError("invalid boundary point")
        for value in (self.lateral_error_m, self.heading_error_rad, self.curvature_inv_m, self.corner_distance_m):
            if value is not None and not isfinite(value):
                raise ValueError("nonfinite track estimate")
        if self.corner_distance_m is not None and self.corner_distance_m < 0:
            raise ValueError("negative corner distance")

    # True for a valid estimate no older than max_age_s at time now_s.
    def fresh(self, now_s: float, max_age_s: float) -> bool:
        return self.valid and 0 <= now_s - self.captured_at_s <= max_age_s


# Motor command (-1..1) and steering angle (rad) produced by a controller (shared interface type).
@dataclass(frozen=True)
class ControlCommand:
    motor_pwm: float
    steering_rad: float

    # Validate the motor range (-1..1) and that the steering angle is finite.
    def __post_init__(self):
        if not -1 <= self.motor_pwm <= 1 or not isfinite(self.steering_rad):
            raise ValueError("invalid control command")


STOP_REQUEST = ControlCommand(0.0, 0.0)  # Not a verified physical brake.
