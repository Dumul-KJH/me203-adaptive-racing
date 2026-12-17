# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v2 - 13 V supply: course only, racing starts at the green light (commit 6702a65, 2026-12-08)
# File    : racing/side_sonar/config.py
# Role    : All side-sonar racing parameters: geometry, sensors, servo, course order, tuning.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Parameters for side-sonar-only racing.

Coordinate convention (same as docs/INTERFACE.md): origin at the rear-axle centre,
+x forward, +y left, yaw and curvature positive to the left.

Every value carries its source. "measured" values come from the real car;
"assumed" and "tuned in simulation" values are NOT field-validated.
"""
import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

SIN60 = math.sin(math.radians(60.0))


# Measured car dimensions (wheelbase, width, rear axle to front / rear).
@dataclass(frozen=True)
class VehicleGeometry:
    wheelbase_m: float = 0.18             # measured
    width_m: float = 0.15                 # measured (body and wheels)
    rear_axle_to_front_m: float = 0.27    # derived from bumper measurements; verify with tape
    rear_axle_to_rear_m: float = 0.04     # derived from bumper measurements; verify with tape


# Position (x forward, y left of the rear-axle centre, m) and yaw of one ultrasonic sensor.
@dataclass(frozen=True)
class SensorMount:
    x_m: float
    y_m: float
    yaw_deg: float


# Mounting of the two side sensors (left yaw +60 deg, right -60 deg) and their reported range limits.
@dataclass(frozen=True)
class SensorLayout:
    # Confirmed 2026-12-07 (docs/HARDWARE.md on feat/b-downward-line-tracing).
    left: SensorMount = SensorMount(0.240, 0.065, 60.0)
    right: SensorMount = SensorMount(0.240, -0.065, -60.0)
    # Reported range limit; longer echoes are reported as TIMEOUT by the reader.
    max_range_m: float = 1.0
    # HC-SR04 style readers report INVALID below this distance.
    min_range_m: float = 0.02


@dataclass(frozen=True)
class ServoMap:
    """Car.steer(u): servo = center + direction * range * u, clipped to the limits.

    u < 0 turns left, u > 0 turns right (12/03 circle tests). Full-lock radii were
    measured on 2026-12-07 at 30 % duty with the 93.4 deg centre (one run per side);
    full lock is the servo limit on each side (45 / 135 deg) whatever the centre
    (SteeringMap), so with the 85 deg centre the left lock is 3.4 deg past the measured
    48.4 deg (radius kept) and the right lock needs u = 50/45.
    Between centre and full lock the wheel angle is ASSUMED proportional to the
    servo deflection; this has not been measured.
    """
    # 94 drifted right (12/07) -> 93.4 -> 93.2 -> 91 -> 85: operator choice 2026-12-08
    # after the 3-lap run at 85 (best lap 8.37 s). The lane-keeping loop held the servo
    # at 88-93 deg on the straights with every centre tried.
    center_deg: float = 85.0
    range_deg: float = 45.0               # code constant STEER_RANGE
    direction: int = 1                    # code constant STEER_DIR
    limit_deg: Tuple[float, float] = (45.0, 135.0)   # code constant SERVO_LIMIT
    # Rear-axle turning radius at full lock (measured 2026-12-07, one run each).
    left_full_lock_radius_m: float = 0.364   # servo 48.4 deg (u = -1.0)
    right_full_lock_radius_m: float = 0.365  # servo 135 deg (u = +0.92, clipped from 138.4)
    # Measured partial-lock points: (servo deflection from centre in deg, rear-axle radius m),
    # from `bench circle`. Empty = wheel angle proportional to deflection (not measured).
    left_partial: Tuple[Tuple[float, float], ...] = ()
    right_partial: Tuple[Tuple[float, float], ...] = ()


@dataclass(frozen=True)
class CoursePrior:
    """Corner order and nominal geometry. Order and S layout from the operator;
    dimensions are approximate ("feel" values, not survey data)."""
    # +1 = left, -1 = right. C1..C6. C4 -> C5 is an S bend without a straight.
    order: Tuple[int, ...] = (1, 1, 1, 1, -1, 1)
    track_width_m: float = 0.45           # operator value; 0.42-0.48 should be tolerated
    corner_inner_radius_m: float = 0.12   # operator value (centreline 0.345 m)
    # Approximate centreline straight length BEFORE each corner C1..C6 (2026-12-04 sketch;
    # C5 follows C4 directly). Used only to reject implausibly early TIMEOUT openings.
    straight_before_m: Tuple[float, ...] = (0.78, 3.04, 1.47, 0.78, 0.0, 1.56)


@dataclass(frozen=True)
class Tuning:
    """Controller tuning. All values tuned in simulation only.

    The goal is lap time (3 laps + 5 s per collision), so the defaults favour speed:
    few stop conditions, fast straights, short entry braking.
    """
    # ---- sensor handling ----
    max_age_s: float = 0.20               # a side reading older than this is ignored
    wall_max_m: float = 0.34              # beam range accepted as a straight side wall
    side_bias_m: float = 0.0              # added to the lateral estimate (sensor asymmetry trim)
    # Wall distances are the median of the newest OK readings within this window (at most
    # 3). E1: single spikes ~0.5 %, ~4 mm cycle-slip steps. 0.045 s = 3 readings at 20 ms.
    filter_window_s: float = 0.045
    # Rates (look-ahead error, outer gap) are least-squares slopes over this window, so
    # fast updates do not turn 4 mm steps into large derivative kicks.
    rate_window_s: float = 0.065

    # ---- straight tracking ----
    # Lateral target of the look-ahead point on straights (negative = right of centre).
    # Every straight on this course leads into a LEFT corner, so a small right offset
    # widens the following turn.
    straight_offset_m: float = -0.03
    lateral_gain: float = 22.0            # curvature (1/m) per metre of look-ahead error at low speed
    # The gain is divided by 1 + (speed / gain_rolloff_mps)^2: sensor and servo delay
    # eat the look-ahead at high speed, so the gain must drop to stay damped.
    gain_rolloff_mps: float = 0.9
    lateral_rate_s: float = 0.10          # derivative time on the look-ahead error (damping)
    straight_curvature_limit: float = 2.2

    # ---- corner entry ----
    open_m: float = 0.36                  # inner reading beyond this (or TIMEOUT) = wall opened
    open_samples: int = 2                 # distinct consecutive "open" readings needed
    open_samples_expected: int = 1        # ... for a far OK echo on the expected side
    # The one-sample entry needs an echo beyond this. Field 2026-12-08 (60 % lap): a lone
    # 0.365 m reading on the C2 straight (wall at ~0.21 m) entered C2 ~0.34 m early; real
    # openings started at 0.69 m (C1) and 0.75 m (C2). Nearer far readings need open_samples.
    open_quick_m: float = 0.50
    # ... when the streak contains a TIMEOUT. Real openings start with a far OK echo (E5,
    # 5/5 corners); 4 x 20 ms rejects pairs of dropped echoes at high speed.
    open_samples_timeout: int = 4
    open_samples_unexpected: int = 4      # ... on the side opposite to the expected corner
    min_straight_s: float = 0.30          # ignore openings right after a corner exit
    # An opening that relies on TIMEOUT readings is accepted only after this fraction
    # of the expected straight has been covered (dead-reckoned from the duty).
    timeout_open_min_fraction: float = 0.5

    # ---- corner tracking ----
    # Field 2026-12-08 (60 % lap): with 2.0 / 0.10 the outer beam still read the straight's
    # outer wall (0.12-0.14 m) early in the bend, the gap term cut the curvature to ~1.5
    # and the car turned wide first, then near full lock late. Sim: 2.4 / 0.12 no failures.
    corner_feedforward: float = 2.4       # curvature (1/m) at corner start
    outer_gap_ref_m: float = 0.12         # desired outer beam range inside the bend
    outer_gain: float = 15.0              # curvature per metre of outer gap error
    outer_rate_s: float = 0.15            # derivative time on the outer gap (damping)
    inner_gap_min_m: float = 0.12         # inner beam closer than this = cutting the apex
    inner_gain: float = 12.0
    corner_curvature_min: float = 0.8
    # Outer wall contact guard: after an outer reading at or below outer_close_m, steer at
    # full lock toward the inside for outer_close_hold_s, whatever the outer beam reads.
    # Field 2026-12-08 (C5, duty 80): at 2-5 cm the outer echo turned into timeouts and
    # single 0.5 m readings; the gap/rate terms then cut the curvature to the 0.8 floor
    # and the car scraped the outer wall four times. None = off.
    outer_close_m: Optional[float] = 0.06
    outer_close_hold_s: float = 0.15
    # ---- corner exit ----
    exit_m: float = 0.30                  # inner reading back below this = inner wall regained
    exit_samples: int = 2
    # False-entry cancel: if the inner wall comes back (<= wall_max_m for
    # cancel_wall_samples readings in a row) before the dead-reckoned turn reaches
    # cancel_max_turn_deg, the "opening" was a wall glitch: go back to the straight
    # without counting a corner. Field 2026-12-08: 1-2 far readings (0.365, 0.63/0.45 m)
    # on the long straight, then the wall at ~0.21 m again. None = off.
    cancel_wall_samples: int = 3
    cancel_max_turn_deg: Optional[float] = 35.0
    min_corner_s: float = 0.35
    max_corner_s: float = 6.0             # safety: stop if a bend never ends
    # In the corner before the S bend, wait this long for the outer opening before
    # allowing a normal exit (fallback if the handover is never seen).
    s_handover_max_s: float = 2.5
    # A following opposite corner counts as an S bend only if the straight before it
    # (CoursePrior.straight_before_m) is at most this long (C4 -> C5, not C5 -> C6).
    s_bend_max_straight_m: float = 0.20
    handover_curvature: float = 2.2       # minimum curvature right after the S handover
    # S handover on TIMEOUT readings: two are enough when the last outer echo before
    # them was already beyond this range (wall falling away); otherwise three.
    handover_rising_m: float = 0.15
    # Before the S handover, once the inner beam sees the next bend's outer wall, the
    # curvature is capped here so the reversal starts earlier (None = no cap).
    # 0.7 from 1.0 at 13 V (operator: hand over to the right turn earlier). Sim S 80, 8 seeds:
    # min C5 clearance 4.0 -> 8.9 cm at model speed, failures 2 -> 3 of 8 at speed x1.2.
    s_unwind_curvature: Optional[float] = 0.7
    # Normal corner exit: once the inner beam reads closer than exit_unwind_m (the next
    # straight's wall coming into view), the curvature is capped at exit_unwind_curvature
    # before the exit is confirmed. None = off.
    exit_unwind_m: Optional[float] = None
    exit_unwind_curvature: float = 1.5
    handover_hold_s: float = 0.5
    # Early S handover: in the corner before the S, once the inner beam has seen the next
    # bend's outer wall (exit_samples readings <= exit_m, dead-reckoned turn >= the
    # minimum), hand over as soon as open_samples outer readings in a row are beyond
    # s_early_outer_m (the outer wall falling away), without waiting for the full opening.
    # Field 2026-12-08 (C4 at duty 70, 3 laps): the inner beam saw the C5 outer wall at
    # 62-63 deg; the outer range then grew 0.12 -> 0.17 -> 0.20 -> 0.24 m and opened
    # 0.12-0.16 s later; the car met the C5 outer wall at 2-3 cm. This rule hands over
    # 0.06-0.09 s earlier on those logs. Handing over on the inner beam alone hit the C5
    # inner wall in the sim (outer still at 0.14 m). None = wait for the opening only.
    s_early_outer_m: Optional[float] = 0.17
    s_early_min_turn_deg: float = 45.0

    # ---- speed (duty %) ----
    straight_duty: float = 100.0
    corner_duty: float = 80.0             # used when the course order is lost
    # Per-corner duty for C1..C6 (overrides corner_duty while the course order is
    # known). The S bend (C4, C5) is the tightest section. None = corner_duty everywhere.
    corner_duty_by_corner: Optional[Tuple[float, ...]] = (80.0, 80.0, 80.0, 60.0, 60.0, 80.0)
    max_duty: float = 100.0               # software cap for this module
    # Launch after the line stage (2026-12-08 run: a 17 deg launch turn overshot, left wall touched).
    # Right readings only decide the end of the launch turn; base = mean of the first readings.
    launch_init_samples: int = 3          # right readings averaged into the launch base
    launch_away_m: float = 0.025          # right >= base + this, launch_away_samples in a row: turn done
    launch_away_samples: int = 2
    launch_closer_m: float = 0.01         # right < base - this (one reading): end the turn, hold the base
    exit_hold_s: float = 0.10             # stay at corner duty briefly after the exit
    # Approach: the side beams see a corner only ~0.33 m ahead, too late to brake from
    # full speed. Near the dead-reckoned end of the straight the duty drops to
    # approach_duty. The margin covers speed-model error (fraction of the straight).
    approach_duty: float = 85.0
    # Full straight duty only once the car has settled: |look-ahead error| below
    # settle_error_m and |error rate| below settle_rate_mps; otherwise approach_duty.
    settle_error_m: float = 0.035
    settle_rate_mps: float = 0.15
    approach_margin_m: float = 0.35
    approach_margin_fraction: float = 0.25
    # Duty 0 right after a corner is detected, to shed straight-line speed. The
    # duration is SpeedModel.coast_time(estimated speed, corner speed), capped.
    entry_brake_max_s: float = 0.35

    # ---- safety (kept minimal on purpose: stopping costs more time than it saves) ----
    contact_m: float = 0.03               # reading below this counts as contact
    contact_stop: bool = False            # True: stop on contact; False: keep racing
    blind_stop_s: float = 0.50            # no usable side reading for this long stops the car
    one_side_open_stop_s: Optional[float] = None  # stop on a long unexplained opening (None = never)


@dataclass(frozen=True)
class SpeedModel:
    """Duty -> speed, used to time the entry braking and to gate TIMEOUT openings.

    E2 (2026-12-08, 12 V supply cable, straight runs with lane keeping, 240 fps video,
    rear axle over 50 cm floor marks): steady speed 0.795 m/s at 60 %, 1.03 at 80 %,
    1.27 at 100 % (linear). From standstill the speed approaches the steady value
    with a time constant of about 0.24 s. At duty 0 it decays with about 0.15 s
    (coast distance ~ speed x 0.15 s, ~19 cm from 1.27 m/s). Stop positions were read
    from oblique photos (+/- 5 cm). Below 60 % the line is an extrapolation.

    battery_v: supply now; the speeds above were measured at measured_v. The motor sees
    the mean voltage duty x supply, so a duty at battery_v behaves like duty x battery_v /
    measured_v at measured_v (above 100 % that is the same linear extrapolation, not measured).
    """
    duty_a: float = 60.0
    speed_a_mps: float = 0.795
    duty_b: float = 100.0
    speed_b_mps: float = 1.27
    accel_tau_s: float = 0.24
    coast_tau_s: float = 0.15             # duty 0, and assumed for any lower duty
    stop_mps: float = 0.02                # at duty 0 the car is treated as stopped below this
    measured_v: float = 12.0              # supply during the E2 measurement above
    battery_v: float = 12.0               # supply now (side_sonar.run --battery-v sets it)

    # Estimated steady speed (m/s) for a motor duty at the configured supply voltage.
    def steady_speed(self, duty_pct: float) -> float:
        if duty_pct <= 0:
            return 0.0
        duty_pct = duty_pct * self.battery_v / self.measured_v      # equivalent duty at measured_v
        slope = (self.speed_b_mps - self.speed_a_mps) / (self.duty_b - self.duty_a)
        return max(0.0, self.speed_a_mps + slope * (duty_pct - self.duty_a))

    def step(self, speed: float, duty_pct: float, dt: float) -> float:
        """First-order speed response over dt toward the steady speed of duty_pct."""
        target = self.steady_speed(duty_pct)
        tau = self.accel_tau_s if target > speed else self.coast_tau_s
        speed += (target - speed) * (1.0 - math.exp(-max(0.0, dt) / tau))
        return 0.0 if target == 0.0 and speed < self.stop_mps else speed

    def coast_time(self, from_mps: float, to_mps: float) -> float:
        """Time at duty 0 to slow from from_mps to to_mps."""
        if from_mps <= to_mps or to_mps <= 0:
            return 0.0
        return self.coast_tau_s * math.log(from_mps / to_mps)


# Complete configuration of the side-sonar racer: geometry, sensors, steering, speed and tuning.
@dataclass(frozen=True)
class SideSonarConfig:
    vehicle: VehicleGeometry = field(default_factory=VehicleGeometry)
    sensors: SensorLayout = field(default_factory=SensorLayout)
    servo: ServoMap = field(default_factory=ServoMap)
    course: CoursePrior = field(default_factory=CoursePrior)
    tuning: Tuning = field(default_factory=Tuning)
    speed: SpeedModel = field(default_factory=SpeedModel)

    def problems(self):
        """Return a list of configuration errors (empty when usable)."""
        t, s, c = self.tuning, self.servo, self.course
        issues = []
        if not 0 < t.corner_duty <= t.max_duty <= 100 or not 0 < t.straight_duty <= t.max_duty:
            issues.append("duties must satisfy 0 < duty <= max_duty <= 100")
        by = t.corner_duty_by_corner
        if by is not None and (len(by) != len(c.order) or not all(0 < d <= t.max_duty for d in by)):
            issues.append("corner_duty_by_corner needs one duty in (0, max_duty] per corner")
        if not s.limit_deg[0] < s.center_deg < s.limit_deg[1]:
            issues.append("servo centre must lie inside the servo limits")
        if s.direction not in (-1, 1):
            issues.append("servo direction must be +1 or -1")
        if not t.exit_m < t.open_m <= self.sensors.max_range_m:
            issues.append("exit_m < open_m <= max_range_m required")
        if len(c.straight_before_m) != len(c.order) or any(v < 0 for v in c.straight_before_m):
            issues.append("straight_before_m needs one non-negative length per corner")
        if any(d not in (-1, 1) for d in c.order) or not c.order:
            issues.append("course order must contain only +1 / -1")
        if not (t.launch_init_samples >= 1 and t.launch_away_samples >= 1
                and t.launch_away_m > 0 and t.launch_closer_m > 0):
            issues.append("launch_init_samples, launch_away_samples >= 1; launch_away_m, launch_closer_m > 0")
        if not 0 < t.contact_m < t.outer_gap_ref_m < t.wall_max_m:
            issues.append("contact_m < outer_gap_ref_m < wall_max_m required")
        if t.outer_close_m is not None and not (0 < t.outer_close_m < t.outer_gap_ref_m
                                                and t.outer_close_hold_s > 0):
            issues.append("0 < outer_close_m < outer_gap_ref_m and outer_close_hold_s > 0 required")
        if min(t.open_samples, t.open_samples_expected, t.open_samples_timeout,
               t.open_samples_unexpected, t.exit_samples) < 1:
            issues.append("sample counts must be positive")
        return issues
