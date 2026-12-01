"""Parameters for the camera + ultrasonic fusion racing controller.

Every value that depends on the real car or the real track lives in this file
so it can be changed in one place.

Markers used in the comments:
    [MEASURE]  Must be measured on the real car or track. ``None`` means "not
               measured yet"; the controller refuses to start until it is set.
    [TUNE]     Starting value for tuning. Safe to change after testing.

Units: metres, seconds and radians unless a name says otherwise.
Motor commands are normalised to 0..1 (forward only), matching
``racing.interfaces.ControlCommand``. The mapping to real PWM duty is done by
the hardware adapter, not here.
"""
from dataclasses import dataclass, field, fields, is_dataclass
import math
from typing import List, Optional


@dataclass
class TrackParams:
    # [MEASURE] Distance between the two walls of the driving corridor.
    # 0.45 m is a preliminary measurement; re-measure on the real track.
    width_m: float = 0.45


@dataclass
class VehicleParams:
    # [MEASURE] Distance between the front and rear axle centres.
    wheelbase_m: Optional[float] = None
    # [MEASURE] Largest front wheel angle actually reached at full steering.
    max_steering_rad: Optional[float] = None


@dataclass
class UltrasonicParams:
    # [MEASURE] Lateral distance from the vehicle centreline to the face of
    # each side sensor (assumes the left and right sensors are symmetric).
    side_sensor_offset_m: Optional[float] = None
    # [MEASURE] Longest distance that still returns a reliable echo.
    max_range_m: float = 1.5
    # [TUNE] Readings older than this are ignored.
    max_age_s: float = 0.15


@dataclass
class CameraParams:
    # [TUNE] Camera track estimates older than this are ignored.
    max_age_s: float = 0.15
    # [TUNE] Camera track estimates below this confidence are ignored.
    min_confidence: float = 0.3


@dataclass
class SteeringParams:
    # [TUNE] Ultrasonic centring: steering (rad) per metre of lateral offset.
    k_center: float = 3.0
    # [TUNE] Ultrasonic centring: steering (rad) per m/s of lateral offset rate.
    k_center_d: float = 0.25
    # [TUNE] Low-pass time constant for the offset rate estimate.
    rate_filter_s: float = 0.05
    # [TUNE] Pure pursuit look-ahead distance from the rear axle.
    lookahead_m: float = 0.35
    # [TUNE] Camera share of the steering command on straights (0..1).
    camera_weight_straight: float = 0.3
    # [TUNE] Camera share of the steering command near corners (0..1).
    camera_weight_corner: float = 0.85
    # [TUNE] Maximum steering change rate.
    max_rate_rad_s: float = 8.0


@dataclass
class CornerParams:
    # [TUNE] Camera curvature (1/m) above which the path counts as a corner.
    curvature_threshold: float = 1.0
    # [TUNE] Ultrasonic-only mode: commit to a turn when the front wall is closer.
    front_turn_m: float = 0.45
    # [TUNE] Ultrasonic-only mode: release the turn when the front opens beyond this.
    front_release_m: float = 0.8
    # [TUNE] A side reading this much larger than the corridor means that side opened.
    opening_margin_m: float = 0.15
    # [TUNE] Ultrasonic-only turn steering as a fraction of max steering.
    turn_steer_frac: float = 0.85
    # [TUNE] Ultrasonic-only mode: smallest left/right difference that picks a turn side.
    turn_decision_margin_m: float = 0.15
    # [TUNE] Keep following the last camera corner for this long after the camera loses the path.
    camera_memory_s: float = 0.6
    # [TUNE] Safety limit on how long a remembered camera corner is followed.
    max_memory_turn_s: float = 2.5


@dataclass
class SpeedParams:
    # [TUNE] Motor command on straights.
    straight_pwm: float = 0.5
    # [TUNE] Motor command in corners.
    corner_pwm: float = 0.35
    # [TUNE] Motor command when the camera is unavailable or only one sensor group works.
    fallback_pwm: float = 0.3
    # [TUNE] Motor command when the front sensor has no echo but the camera sees open track.
    blind_front_pwm: float = 0.35
    # [TUNE] Lowest moving command used while approaching the front wall.
    creep_pwm: float = 0.2
    # [MEASURE] Front distance at which the car must stop. Include the
    # measured braking distance from the fastest command plus a margin.
    front_stop_m: float = 0.12
    # [TUNE] Start slowing down when the front wall is closer than this.
    front_slow_m: float = 0.6
    # [TUNE] Camera corner distance at which braking for the corner starts.
    corner_brake_start_m: float = 0.6
    # [TUNE] Fraction of the motor command removed at full steering.
    steer_slowdown: float = 0.4
    # [TUNE] Motor command slew limits (command units per second).
    max_accel_per_s: float = 1.5
    max_decel_per_s: float = 6.0


@dataclass
class FusionParams:
    track: TrackParams = field(default_factory=TrackParams)
    vehicle: VehicleParams = field(default_factory=VehicleParams)
    ultrasonic: UltrasonicParams = field(default_factory=UltrasonicParams)
    camera: CameraParams = field(default_factory=CameraParams)
    steering: SteeringParams = field(default_factory=SteeringParams)
    corner: CornerParams = field(default_factory=CornerParams)
    speed: SpeedParams = field(default_factory=SpeedParams)

    def missing(self) -> List[str]:
        """Return the names of parameters that still need a measured value."""
        names = []
        for group in fields(self):
            value = getattr(self, group.name)
            if not is_dataclass(value):
                continue
            for item in fields(value):
                if getattr(value, item.name) is None:
                    names.append(f"{group.name}.{item.name}")
        return names

    def problems(self) -> List[str]:
        """Return human-readable reasons why these parameters cannot drive."""
        issues = [f"{name} is not measured yet (None)" for name in self.missing()]
        for group in fields(self):
            value = getattr(self, group.name)
            for item in fields(value):
                number = getattr(value, item.name)
                if number is not None and not math.isfinite(number):
                    issues.append(f"{group.name}.{item.name} must be finite")
        if issues:
            return issues
        t, v, u, s, c, p = (self.track, self.vehicle, self.ultrasonic,
                            self.steering, self.corner, self.speed)
        checks = [
            (t.width_m > 0, "track.width_m must be positive"),
            (v.wheelbase_m > 0, "vehicle.wheelbase_m must be positive"),
            (0 < v.max_steering_rad < math.pi / 2, "vehicle.max_steering_rad must be in (0, pi/2)"),
            (0 <= u.side_sensor_offset_m < t.width_m / 2,
             "ultrasonic.side_sensor_offset_m must be smaller than half the track width"),
            (u.max_range_m > 0 and u.max_age_s > 0, "ultrasonic range and age must be positive"),
            (self.camera.max_age_s > 0, "camera.max_age_s must be positive"),
            (0 <= self.camera.min_confidence <= 1, "camera.min_confidence must be in [0, 1]"),
            (s.lookahead_m > 0 and s.max_rate_rad_s > 0 and s.rate_filter_s >= 0,
             "steering look-ahead, rate limit and filter must be positive"),
            (0 <= s.camera_weight_straight <= 1 and 0 <= s.camera_weight_corner <= 1,
             "camera weights must be in [0, 1]"),
            (c.curvature_threshold > 0, "corner.curvature_threshold must be positive"),
            (0 < c.front_turn_m < c.front_release_m, "corner.front_turn_m must be below front_release_m"),
            (c.opening_margin_m > 0, "corner.opening_margin_m must be positive"),
            (0 < c.turn_steer_frac <= 1, "corner.turn_steer_frac must be in (0, 1]"),
            (c.turn_decision_margin_m >= 0, "corner.turn_decision_margin_m must not be negative"),
            (c.camera_memory_s >= 0 and c.max_memory_turn_s > 0,
             "corner camera memory times must be positive"),
            (all(0 <= x <= 1 for x in (p.straight_pwm, p.corner_pwm, p.fallback_pwm,
                                       p.blind_front_pwm, p.creep_pwm)),
             "motor commands must be in [0, 1]"),
            (0 < p.front_stop_m < p.front_slow_m, "speed.front_stop_m must be below front_slow_m"),
            (p.corner_brake_start_m > 0, "speed.corner_brake_start_m must be positive"),
            (0 <= p.steer_slowdown < 1, "speed.steer_slowdown must be in [0, 1)"),
            (p.max_accel_per_s > 0 and p.max_decel_per_s > 0, "motor slew limits must be positive"),
        ]
        return [message for ok, message in checks if not ok]

    def require_complete(self) -> None:
        issues = self.problems()
        if issues:
            raise ValueError("Fusion parameters are not ready:\n  - " + "\n  - ".join(issues))
