# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v1 - 12 V supply: line tracing + traffic light, then side-sonar racing (commit d9a8222, 2026-12-07)
# File    : racing/fusion/params.py
# Role    : Measured hardware values. The side-sonar runner uses HardwareParams only
#           (ultrasonic GPIO pins and the ping interval).
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Parameters for the camera + ultrasonic fusion racing controller.

Every value that depends on the real car or the real track lives in this file
so it can be changed in one place.

Markers used in the comments:
    [MEASURE]  Must be measured on the real car or track. ``None`` means "not
               measured yet"; the controller refuses to start until it is set.
    [TUNE]     Starting value for tuning. Safe to change after testing.

Units: metres, seconds and radians unless a name says otherwise.
Motor commands are normalised to 0..1 (forward only), matching
``racing.interfaces.ControlCommand``. With the default ``HardwareParams`` a
command of 0.34 becomes 34 % motor duty.
"""
from dataclasses import dataclass, field, fields, is_dataclass
import math
from typing import List, Optional, Tuple


# Track parameters of the fusion controller.
@dataclass
class TrackParams:
    # [MEASURE] Nominal distance between the two walls of the driving corridor.
    # 0.45 m is a preliminary measurement; re-measure on the real track.
    width_m: float = 0.45
    # [MEASURE] Narrowest and widest corridor width expected anywhere on the
    # track (the width may change in corners). The controller only relies on
    # this range, not on the exact nominal width.
    width_min_m: float = 0.40
    width_max_m: float = 0.50

    def plausible(self, measured_width_m: float, tolerance_m: float = 0.05) -> bool:
        """True when a measured width fits the expected range (for sensor checks)."""
        return self.width_min_m - tolerance_m <= measured_width_m <= self.width_max_m + tolerance_m


# Vehicle body parameters of the fusion controller.
@dataclass
class VehicleParams:
    # Distance between the front and rear axle centres. Measured: 180 mm.
    wheelbase_m: Optional[float] = 0.18
    # [MEASURE] Front WHEEL angle at the largest steering command the racing
    # code uses: servo 90 +/- 36 deg (54-126 deg), i.e. Car.steer = +/-0.8, see
    # HardwareParams.steer_at_max. This is not the servo angle; the steering
    # linkage changes it. One way to measure it: drive a slow full-lock circle,
    # measure the radius R of the rear axle centre path, then
    # max_steering_rad = atan(wheelbase_m / R).
    # 12/03 measured (rear-axle circle diameter, 30 % duty, Car.steer +/-0.8 =
    # servo 58/130 deg with SERVO_CENTER 94): left 1095 mm -> R 54.8 cm ->
    # 18.2 deg; right 930 mm -> R 46.5 cm -> 21.2 deg. The smaller (left) is
    # used, so right turns are about 16 % stronger than commanded.
    # 12/03 later: racing hit the walls in corners (turning too wide), so the
    # racing code now uses the full servo range (HardwareParams.steer_at_max
    # 0.8 -> 1.0). ESTIMATE, not measured: 0.318 * 1.0 / 0.8 = 0.40 rad,
    # assuming the wheel angle is proportional to the servo angle. Re-measure
    # with steering_circle --steer -1.0 / 1.0 and replace.
    max_steering_rad: Optional[float] = 0.40
    # Body size. Measured: 250 mm long, 150 mm wide.
    length_m: float = 0.25
    width_m: float = 0.15


# Ultrasonic mounting and range parameters of the fusion controller.
@dataclass
class UltrasonicParams:
    # Lateral distance from the vehicle centreline to the face of each side
    # sensor. Measured: the sensors are flush with the 150 mm wide body sides.
    side_sensor_offset_m: Optional[float] = 0.075
    # Measured: the side sensors sit 30 mm behind the front of the body and the
    # front sensor sticks out 51 mm in front of the body, so the front sensor is
    # the foremost point of the car and front distances are measured from it.
    side_sensor_behind_front_m: float = 0.030
    front_sensor_ahead_of_front_m: float = 0.051
    # [MEASURE] Longest distance that still returns a reliable echo.
    max_range_m: float = 1.5
    # [TUNE] Readings older than this are ignored.
    max_age_s: float = 0.15


# Camera parameters of the fusion controller.
@dataclass
class CameraParams:
    # [TUNE] Camera track estimates older than this are ignored.
    max_age_s: float = 0.15
    # [TUNE] Camera track estimates below this confidence are ignored.
    min_confidence: float = 0.3


# Steering parameters of the fusion controller.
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


# Corner handling parameters for the fusion controller.
@dataclass
class CornerParams:
    # [TUNE] Camera curvature (1/m) above which the path counts as a corner.
    curvature_threshold: float = 1.0
    # [TUNE] Ultrasonic-only mode: commit to a turn when the front wall is closer.
    front_turn_m: float = 0.45
    # [TUNE] Ultrasonic-only mode: release the turn when the front opens beyond this.
    front_release_m: float = 0.8
    # [TUNE] A side reading this much larger than the widest corridor means that side opened.
    opening_margin_m: float = 0.10
    # [TUNE] Ultrasonic-only turn steering as a fraction of max steering.
    # 0.85 -> 1.0 (12/03: corners too wide, hit the wall).
    turn_steer_frac: float = 1.0
    # [TUNE] Ultrasonic-only mode: smallest left/right difference that picks a turn side.
    turn_decision_margin_m: float = 0.15
    # [TUNE] Keep following the last camera corner for this long after the camera loses the path.
    camera_memory_s: float = 0.6
    # [TUNE] Safety limit on how long a remembered camera corner is followed.
    max_memory_turn_s: float = 2.5
    # [TUNE] A side wall closer than this forces steering away from it.
    side_near_m: float = 0.08
    # [TUNE] Minimum steering away from a near wall, as a fraction of max steering.
    side_near_steer_frac: float = 0.65


# Speed / duty parameters for the fusion controller.
@dataclass
class SpeedParams:
    # Defaults come from the earlier real-car code: 34 % duty on straights and
    # 30 % in corners ("30 % drove fine in Lab 9"). Lower duty has not been
    # tested and may not move the car, see HardwareParams.min_moving_duty.
    # [TUNE] Motor command on straights.
    straight_pwm: float = 0.34
    # [TUNE] Motor command in corners.
    corner_pwm: float = 0.30
    # [TUNE] Motor command when the camera is unavailable or only one sensor group works.
    fallback_pwm: float = 0.30
    # [TUNE] Motor command when the front sensor has no echo but the camera sees open track.
    blind_front_pwm: float = 0.30
    # [TUNE] Lowest moving command used while approaching the front wall.
    creep_pwm: float = 0.30
    # [MEASURE] Front distance at which the car must stop. Include the
    # measured braking distance from the fastest command plus a margin.
    # Because duty below about 30 % may not move the car, the car can hardly
    # slow down before stopping, so this must cover the full stop from
    # cruising speed. In simulation (coasting, assumed speeds) 0.16 m was the
    # minimum without collisions; 0.20 m adds a margin until it is measured.
    front_stop_m: float = 0.20
    # [TUNE] Start slowing down when the front wall is closer than this.
    front_slow_m: float = 0.6
    # [TUNE] Camera corner distance at which braking for the corner starts.
    corner_brake_start_m: float = 0.6
    # [TUNE] Fraction of the motor command removed at full steering.
    steer_slowdown: float = 0.4
    # [TUNE] Motor command slew limits (command units per second).
    max_accel_per_s: float = 1.5
    max_decel_per_s: float = 6.0


# All parameter groups of the camera + ultrasonic fusion controller.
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
            (0 < t.width_min_m <= t.width_m <= t.width_max_m,
             "track widths must satisfy 0 < width_min_m <= width_m <= width_max_m"),
            (v.wheelbase_m > 0, "vehicle.wheelbase_m must be positive"),
            (v.length_m > 0 and v.width_m > 0, "vehicle size must be positive"),
            (u.side_sensor_behind_front_m >= 0 and u.front_sensor_ahead_of_front_m >= 0,
             "sensor positions must not be negative"),
            (0 < v.max_steering_rad < math.pi / 2, "vehicle.max_steering_rad must be in (0, pi/2)"),
            (0 <= u.side_sensor_offset_m < t.width_min_m / 2,
             "ultrasonic.side_sensor_offset_m must be smaller than half the narrowest track width"),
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
            (c.side_near_m >= 0 and 0 <= c.side_near_steer_frac <= 1,
             "corner.side_near_m must not be negative and side_near_steer_frac must be in [0, 1]"),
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

    # Raise if any [MEASURE] value is still None (refuse to start unmeasured).
    def require_complete(self) -> None:
        issues = self.problems()
        if issues:
            raise ValueError("Fusion parameters are not ready:\n  - " + "\n  - ".join(issues))


# =====================================================================
# Raspberry Pi wiring and actuator mapping (used only on the real car)
# =====================================================================

Pins = Tuple[Optional[int], Optional[int]]


# Measured GPIO pins and ping timing. The side-sonar runner only uses this class
# (left/right sensor pins and ping interval).
@dataclass
class HardwareParams:
    # BCM pin numbers as (trigger, echo).
    # 12/03 field check: the readings were swapped (the "left" pins read the
    # right wall), so the pairs are exchanged here. This also explains the
    # 2.6 cm wall/line disagreement at the traffic light (logs 727ea107,
    # 601bb17e): with the sides swapped the car was left of the corridor
    # centre, not right, and the centring move pushed it the wrong way.
    left_pins: Pins = (5, 6)
    right_pins: Pins = (17, 27)
    # Front sensor: trigger BCM 23 (physical pin 16), echo BCM 24 (physical pin 18).
    front_pins: Pins = (23, 24)
    # Motor direction, motor PWM and servo pins. Must match
    # DIR_PIN, PWM_PIN and SERVO_PIN in racing/course/line_tracing_low_mount.py.
    reserved_pins: Tuple[int, ...] = (16, 12, 13)

    # Ultrasonic timing, taken from the earlier real-car code.
    # [TUNE] Minimum time between two pings of any sensor (limits cross-talk).
    ping_interval_s: float = 0.032
    # [TUNE] Longest wait for the echo pin to rise after a trigger pulse.
    echo_rise_timeout_s: float = 0.023
    # [MEASURE] Distances below this are reported as invalid.
    min_range_m: float = 0.02
    # Speed of sound (m/s) at room temperature.
    speed_of_sound_mps: float = 343.0

    # Motor and steering mapping for line_tracing_low_mount.Car.
    # Motor duty (%) = command * duty_per_command.
    duty_per_command: float = 100.0
    # [MEASURE] Lowest duty (%) that reliably moves the car. Non-zero commands
    # below this are raised to it. 30 % worked in Lab 9.
    min_moving_duty: float = 30.0
    # [TUNE] Safety cap on motor duty (%).
    max_duty: float = 40.0
    # Car.steer value that corresponds to vehicle.max_steering_rad. The earlier
    # racing code limited steering to 80 % of the servo range: servo
    # 90 +/- 36 deg (54-126 deg), while Car.steer = +/-1 is the servo limit
    # 90 +/- 45 deg (45-135 deg). Assumes the wheel angle is roughly
    # proportional to the servo angle.
    # 12/03: 0.8 -> 1.0 (full servo range, as the line stage uses) because the
    # car turned too wide in racing corners. Right side is clipped by
    # SERVO_LIMIT (94 + 45 = 139 -> 135 deg).
    steer_at_max: float = 1.0

    # Mapping sensor name -> (trigger, echo): left and right, plus front if its pins are set or required.
    def ultrasonic_pins(self, require_front: bool) -> dict:
        pins = {"left": self.left_pins, "right": self.right_pins}
        if self.front_pins != (None, None) or require_front:
            pins["front"] = self.front_pins
        return pins

    # List of human-readable problems with the hardware parameters (empty when OK).
    def problems(self, require_front: bool = True) -> List[str]:
        issues = []
        pins = self.ultrasonic_pins(require_front)
        if require_front and None in self.front_pins:
            issues.append("front_pins is not set; measure the front sensor wiring")
        flat = [pin for pair in pins.values() for pin in pair if pin is not None]
        if any(type(pin) is not int or not 0 <= pin <= 27 for pin in flat):
            issues.append("ultrasonic pins must be BCM numbers between 0 and 27")
        if len(set(flat)) != len(flat):
            issues.append("ultrasonic pins must all be different")
        if set(flat) & set(self.reserved_pins):
            issues.append("ultrasonic pins must not overlap the motor or servo pins")
        if any(None in pair for name, pair in pins.items() if name != "front"):
            issues.append("left_pins and right_pins must both be set")
        if not (self.ping_interval_s > 0 and self.echo_rise_timeout_s > 0
                and self.min_range_m >= 0 and self.speed_of_sound_mps > 0):
            issues.append("ultrasonic timing values must be positive")
        if not (0 < self.min_moving_duty <= self.max_duty <= 100 and self.duty_per_command > 0):
            issues.append("motor duty values must satisfy 0 < min_moving_duty <= max_duty <= 100")
        if not 0 < self.steer_at_max <= 1:
            issues.append("steer_at_max must be in (0, 1]")
        return issues


# =====================================================================
# Racing camera perception (used only when the camera is enabled)
# =====================================================================

# Thresholds for camera perception (line and traffic light).
@dataclass
class PerceptionParams:
    # ---- Camera geometry ----
    # [MEASURE] Lens height above the floor at rest. About 24 mm.
    height_m: float = 0.024
    # [MEASURE] Downward tilt of the camera at rest. About 8 deg.
    tilt_rad: float = math.radians(8.0)
    # [MEASURE] Vertical field of view of the processed 4:3 image (estimate).
    vfov_rad: float = math.radians(48.0)
    # Processed image size (frames are resized to this and rotated by 180 deg).
    image_width_px: int = 320
    image_height_px: int = 240
    # [MEASURE] Lens position forward of the rear axle centre. Unknown until
    # the axle positions are measured (the lens is near the body front).
    lens_x_m: Optional[float] = None
    # [MEASURE] Lens position left of the vehicle centreline (0 = centred).
    lens_y_m: float = 0.0
    # [MEASURE] How far the front ultrasonic sensor face is ahead of the lens.
    # Needed only for the front-wall pitch estimate below (off while None).
    front_sensor_ahead_of_lens_m: Optional[float] = None

    # ---- Shake (suspension) compensation ----
    # Estimate the pitch every frame from the vanishing point of the two wall lines.
    estimate_pitch: bool = True
    # Estimate camera roll and height from the side ultrasonic wall distances.
    estimate_roll_height: bool = True
    # Where no vanishing point is visible (bends, corners), estimate the pitch
    # from a wall straight ahead whose distance the front ultrasonic measures.
    # Needs front_sensor_ahead_of_lens_m.
    estimate_pitch_from_front: bool = True
    # [TUNE] Front ultrasonic samples older than this, or farther than the
    # range below, are not used for the pitch.
    front_pitch_max_age_s: float = 0.1
    front_pitch_max_range_m: float = 0.8
    # [TUNE] Largest pitch / roll change from rest that is accepted.
    max_pitch_change_rad: float = math.radians(6.0)
    max_roll_rad: float = math.radians(5.0)
    # [TUNE] Allowed height range as a fraction of height_m.
    height_frac_range: Tuple[float, float] = (0.6, 1.5)
    # [TUNE] Smoothing of the per-frame pitch estimate (1 = no smoothing).
    pitch_alpha: float = 0.7
    # [TUNE] Smoothing of the roll / height calibration (small = slow).
    calib_alpha: float = 0.05
    # [TUNE] How fast pitch, roll and height return to rest when they cannot be measured.
    hold_decay: float = 0.1
    # [TUNE] Roll / height are only calibrated while the car is nearly parallel
    # to the walls (the side ultrasonics then measure the wall offsets).
    calib_max_heading_rad: float = math.radians(4.0)
    calib_grid: int = 9                    # roll values scanned before bisection
    calib_iterations: int = 12

    # ---- Wall line fitting (image space) ----
    # [TUNE] RANSAC inlier distance in pixels and minimum inliers per wall line.
    line_tolerance_px: float = 1.5
    min_line_points: int = 8
    ransac_iterations: int = 40
    # [TUNE] Smallest |dv/du| for a side wall line (rejects the front wall).
    min_side_slope: float = 0.02
    # [TUNE] Wall lines (and so the pitch) use only points nearer than this.
    line_fit_range_m: float = 1.0
    # [TUNE] Straight only when at least this fraction of each side's near points
    # lie on its line (curved walls in bends fail this).
    straight_inlier_frac: float = 0.8
    # [TUNE] Wall lines are not evaluated closer to the horizon than this
    # (normalised image units, about 5 px), where the floor distance blows up.
    horizon_margin: float = 0.02

    # ---- Track estimate ----
    # [TUNE] Boundary points farther than this from the lens are ignored.
    max_range_m: float = 0.9
    # [TUNE] A column with free floor beyond this counts as open.
    open_range_m: float = 0.8
    # [TUNE] A wall straight ahead closer than this means a corner.
    corner_detect_m: float = 0.6
    # [TUNE] Half angle of the "straight ahead" cone used for the front wall.
    front_cone_rad: float = math.radians(10.0)
    # [TUNE] Distance to the target point in corner mode.
    corner_target_m: float = 0.45
    # [TUNE] Centreline points are reported from this distance ahead of the
    # rear axle up to the target distance, every step.
    path_start_m: float = 0.1
    path_end_m: float = 0.7
    path_step_m: float = 0.05
    # [TUNE] A straight whose camera width is outside the track width range by
    # more than this is rejected (bad fit or bad pose).
    width_tolerance_m: float = 0.08
    # [TUNE] Smoothing of the track width measured by the camera on straights.
    width_alpha: float = 0.1
    # [TUNE] Bend / corner centreline from the walls (see perception._offset_centreline).
    chunk_gap_m: float = 0.15              # wall points farther apart start a new wall piece
    normal_window: int = 2                 # neighbours used for the wall direction
    offset_clearance_tol_m: float = 0.05   # allowed shortfall from half a width to other walls
    min_path_points: int = 2               # fewer centreline bins -> fall back to the opening
    # [TUNE] Confidence reported in straight, bend and opening mode.
    straight_confidence: float = 0.8
    corner_confidence: float = 0.6
    opening_confidence: float = 0.4

    # List of human-readable problems with the perception parameters (empty when OK).
    def problems(self) -> List[str]:
        issues = []
        if self.lens_x_m is None:
            issues.append("perception.lens_x_m is not measured yet (lens forward of the rear axle)")
        numbers = [self.height_m, self.tilt_rad, self.vfov_rad, self.lens_y_m, self.max_range_m,
                   self.open_range_m, self.corner_detect_m, self.corner_target_m]
        if not all(math.isfinite(x) for x in numbers):
            issues.append("perception values must be finite")
        elif not (self.height_m > 0 and 0 < self.vfov_rad < math.pi and -0.5 < self.tilt_rad < 1.2
                  and self.image_width_px > 0 and self.image_height_px > 0):
            issues.append("camera geometry is invalid")
        if not (0 < self.open_range_m <= self.max_range_m and 0 < self.corner_detect_m
                and 0 < self.corner_target_m and 0 < self.path_start_m < self.path_end_m
                and self.path_step_m > 0):
            issues.append("perception ranges are invalid")
        if not (0 < self.pitch_alpha <= 1 and 0 < self.calib_alpha <= 1 and 0 <= self.hold_decay <= 1):
            issues.append("perception smoothing factors must be in (0, 1]")
        low, high = self.height_frac_range
        if not 0 < low <= 1 <= high:
            issues.append("height_frac_range must contain 1")
        if self.front_sensor_ahead_of_lens_m is not None and not math.isfinite(self.front_sensor_ahead_of_lens_m):
            issues.append("front_sensor_ahead_of_lens_m must be finite")
        if not (0 < self.line_fit_range_m and 0 < self.straight_inlier_frac <= 1 and 0 < self.width_alpha <= 1
                and self.calib_grid >= 3 and self.max_roll_rad > 0 and self.max_pitch_change_rad > 0):
            issues.append("perception fitting values are invalid")
        return issues


@dataclass
class BoundaryParams:
    """Image part of the racing camera: where the floor ends in each column.

    The floor and wall colours of the real track are not known yet. By
    default the floor colour is learned every frame from a patch at the bottom
    of the image (always floor a few centimetres ahead of the low camera).
    """
    # One boundary sample every N image columns.
    column_step_px: int = 6
    # [TUNE] Bottom patch used as the floor colour sample: rows from the
    # bottom, and the middle fraction of the image width.
    floor_patch_rows: int = 12
    floor_patch_width_frac: float = 0.5
    # [TUNE] A pixel is floor when every BGR channel is within
    # clip(floor_sigma * patch std, min_tolerance, max_tolerance) of the patch mean.
    floor_sigma: float = 3.0
    min_tolerance: float = 18.0
    max_tolerance: float = 60.0
    # [MEASURE] Fixed floor colour (B, G, R) and tolerance, used instead of the
    # bottom patch when set (for example if the patch is often not floor).
    floor_color_bgr: Optional[Tuple[float, float, float]] = None
    floor_tolerance: float = 30.0
    # [TUNE] Consecutive non-floor rows needed for a wall (rejects specks).
    min_wall_run_px: int = 3

    # List of human-readable problems with the boundary parameters (empty when OK).
    def problems(self) -> List[str]:
        issues = []
        if self.column_step_px < 1 or self.floor_patch_rows < 1 or self.min_wall_run_px < 1:
            issues.append("boundary: column step, patch rows and wall run must be at least 1")
        if not 0 < self.floor_patch_width_frac <= 1:
            issues.append("boundary: floor_patch_width_frac must be in (0, 1]")
        if not 0 <= self.min_tolerance <= self.max_tolerance:
            issues.append("boundary: need 0 <= min_tolerance <= max_tolerance")
        return issues
