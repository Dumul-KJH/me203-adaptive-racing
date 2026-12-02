"""A2 offline configuration. All numeric values are explicit, never vehicle defaults."""
from dataclasses import dataclass, fields
import json
from math import isfinite, pi
from pathlib import Path


@dataclass(frozen=True)
class ControllerConfig:
    provenance: str
    mode: str
    allow_wall_fallback: bool
    wheelbase_m: float
    width_m: float
    length_m: float
    front_overhang_m: float  # Rear axle origin to foremost body point.
    left_sensor_y_m: float
    right_sensor_y_m: float
    front_sensor_x_m: float
    max_steering_rad: float
    lookahead_m: float
    kp: float
    kd: float
    derivative_filter_tau_s: float
    target_lateral_m: float  # Desired offset from corridor center, left positive.
    left_max_age_s: float
    front_max_age_s: float
    right_max_age_s: float
    camera_max_age_s: float
    max_pair_skew_s: float
    max_step_s: float
    front_stop_m: float  # Body clearance, not sensor range.
    front_slow_m: float
    side_stop_m: float
    side_warn_m: float
    wall_front_clear_m: float
    wall_max_width_m: float
    wall_max_error_m: float
    max_camera_disagreement_m: float
    comparison_max_x_m: float
    cruise_pwm: float
    cautious_pwm: float
    max_pwm: float

    # Synthetic policy defaults, not measured vehicle properties.
    restart_hold_s: float = 0.1
    restart_samples: int = 2
    straight_heading_tolerance_rad: float = 0.2
    # A fault within this time after the previous restart is treated as chatter:
    # the next restart then needs restart_hold_s and restart_samples.
    restart_escalation_window_s: float = 0.5

    def __post_init__(self):
        if self.provenance not in ('simulation', 'measured'):
            raise ValueError('configuration must explicitly identify its provenance')
        if self.mode not in ('wall', 'pure_pursuit'):
            raise ValueError('unknown control mode')
        if type(self.allow_wall_fallback) is not bool:
            raise ValueError('allow_wall_fallback must be a boolean')
        signed = {'left_sensor_y_m', 'right_sensor_y_m', 'front_sensor_x_m',
                  'target_lateral_m'}
        nonnegative = {'kp', 'kd', 'derivative_filter_tau_s'}
        for f in fields(self):
            if f.name in ('provenance', 'mode', 'allow_wall_fallback'):
                continue
            v = getattr(self, f.name)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v):
                raise ValueError(f'{f.name} must be a finite number')
            if f.name not in signed and (v < 0 if f.name in nonnegative else v <= 0):
                raise ValueError(f'invalid {f.name}')
        if not (self.wheelbase_m <= self.front_overhang_m <= self.length_m):
            raise ValueError('inconsistent longitudinal geometry')
        if not (self.right_sensor_y_m < self.left_sensor_y_m):
            raise ValueError('sensor lateral order must be right < left')
        if not 0 < self.max_steering_rad < pi / 2:
            raise ValueError('steering limit must be below pi/2')
        if not 0 < self.cautious_pwm <= self.cruise_pwm <= self.max_pwm <= 1:
            raise ValueError('PWM must be forward, ordered and normalized')
        if not self.front_stop_m < self.front_slow_m <= self.wall_front_clear_m:
            raise ValueError('front distances must be ordered')
        if not self.side_stop_m < self.side_warn_m:
            raise ValueError('side distances must be ordered')
        if self.wall_max_width_m <= self.width_m + 2 * self.side_stop_m:
            raise ValueError('corridor must fit vehicle and margins')
        if abs(self.target_lateral_m) > self.wall_max_error_m:
            raise ValueError('target outside permitted wall-following error')
        if type(self.restart_samples) is not int or self.restart_samples < 2:
            raise ValueError('restart_samples must be an integer >= 2')
        if self.straight_heading_tolerance_rad >= pi / 2:
            raise ValueError('invalid straight model tolerance')
        if self.comparison_max_x_m > self.lookahead_m:
            raise ValueError('comparison must use a near-field point')

    @classmethod
    def from_json(cls, path):
        try:
            return cls(**json.loads(Path(path).read_text(encoding='utf-8')))
        except (TypeError, KeyError) as exc:
            raise ValueError('incomplete or unknown A2 configuration fields') from exc

    def require_hardware_ready(self):
        # No calibrated PWM-speed/brake map or verified actuator watchdog yet.
        # A label alone MUST NOT enable hardware, even if it says "measured".
        raise ValueError('A2 is offline-only; vehicle calibration and actuator validation pending')
