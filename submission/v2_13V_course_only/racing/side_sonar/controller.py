# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v2 - 13 V supply: course only, racing starts at the green light (commit 6702a65, 2026-12-08)
# File    : racing/side_sonar/controller.py
# Role    : Hardware-free side-sonar racing controller (straight / corner / stop).
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Hardware-free side-sonar racing controller.

Inputs are the latest left and right RangeSample (sensors at +/-60 deg). Output is a
duty (%) and a Car.steer value. No front sensor and no camera are used.

Straight tracking
    On a straight, a +/-60 deg beam hits its wall about 0.09 m ahead of the sensor.
    p = range * sin(60) is the sensor-to-wall distance measured perpendicular to the
    car. (p_right - p_left) / 2 is then the lateral offset of a point about 0.33 m
    ahead of the rear axle (lateral error + 0.33 m * heading error, to first order),
    and it does not depend on the track width. A proportional law on this look-ahead
    offset is therefore already damped.

Corners
    The inner beam loses its wall (reading jumps or TIMEOUT) roughly 0.33-0.36 m
    before the rear axle reaches the corner tangent. The controller then turns with a
    feed-forward curvature and regulates the OUTER beam range, which inside the bend
    points almost radially at the outer wall. The corner ends when the inner beam
    finds a wall again. In the C4 -> C5 S bend the outer wall of C4 opens into the
    inner side of C5; this hands over directly to the next corner.

Speed
    Straights run at a high duty. On corner detection the motor is cut for a short
    time (entry braking), then the bend runs at the corner duty. An opening on the
    side of the expected next corner is accepted after one reading.

Safety (stops are motor duty 0; a physical brake is not verified)
    Kept minimal because lap time is the goal: both sides blind and a bend that never
    ends always stop; contact and long unexplained openings stop only when enabled.

Simulation-tuned only. Not validated on the real car.
"""
import math
import statistics
from collections import deque
from dataclasses import dataclass
from typing import Optional

from racing.interfaces import RangeSample, RangeStatus
from racing.side_sonar.config import SIN60, SideSonarConfig
from racing.side_sonar.steering import SteeringMap

STRAIGHT, CORNER, STOP = "STRAIGHT", "CORNER", "STOP"


# Output of one controller step: duty, steering, mode and diagnostic fields for the log.
@dataclass(frozen=True)
class Decision:
    duty_pct: float
    steer: float
    curvature: float
    mode: str
    corner: int                 # 1..6 while in a bend, 0 otherwise
    next_corner: int            # 1..6, 0 when the course order is lost
    lateral_m: Optional[float]  # look-ahead lateral estimate on straights, None if unknown
    event: str = ""
    reason: str = ""


def slope(points) -> Optional[float]:
    """Least-squares slope of [(t, value)], or None for a degenerate time span."""
    n = len(points)
    mt = sum(t for t, _ in points) / n
    mv = sum(v for _, v in points) / n
    den = sum((t - mt) ** 2 for t, _ in points)
    if den <= 0:
        return None
    return sum((t - mt) * (v - mv) for t, v in points) / den


class SideTracker:
    """Distinct readings of one sensor, newest last."""

    # Keep the last `keep` distinct readings of one sensor.
    def __init__(self, keep: int = 8):
        self.history = deque(maxlen=keep)
        self.last_valid_s = None    # last capture with OK or TIMEOUT (sensor alive)

    # Add a new reading; returns False for a missing or repeated sample.
    def update(self, sample: Optional[RangeSample]) -> bool:
        if sample is None:
            return False
        if self.history and sample.captured_at_s <= self.history[-1].captured_at_s:
            return False
        self.history.append(sample)
        if sample.status in (RangeStatus.OK, RangeStatus.TIMEOUT):
            self.last_valid_s = sample.captured_at_s
        return True

    # Most recent reading, or None before the first one.
    def latest(self) -> Optional[RangeSample]:
        return self.history[-1] if self.history else None

    # Latest distance if it is recent enough, else None.
    def fresh_distance(self, now_s: float, max_age_s: float) -> Optional[float]:
        s = self.latest()
        return s.distance_m if s is not None and s.fresh(now_s, max_age_s) else None

    def filtered_distance(self, now_s: float, max_age_s: float, window_s: float) -> Optional[float]:
        """Median of the newest OK readings (at most 3) within window_s of the newest one.

        The newest reading must be a fresh OK echo. E1 (2026-12-07) showed single spikes
        (~0.5 %) and ~4 mm cycle-slip steps; at a 20 ms update the median removes both.
        With slow updates the window holds one reading and this is the raw value.
        """
        newest = self.latest()
        if newest is None or newest.status != RangeStatus.OK or not newest.fresh(now_s, max_age_s):
            return None
        values = [s.distance_m for s in self.history
                  if s.status == RangeStatus.OK and s.captured_at_s >= newest.captured_at_s - window_s]
        return statistics.median(values[-3:])

    def rate(self, now_s: float, max_age_s: float, window_s: float = 0.0,
             max_span_s: float = 0.25) -> Optional[float]:
        """d(range)/dt (m/s): least-squares slope of the OK readings within window_s of the
        newest one, or from the two newest OK readings when the window holds fewer."""
        ok = [s for s in self.history if s.status == RangeStatus.OK]
        if len(ok) < 2 or not ok[-1].fresh(now_s, max_age_s):
            return None
        newest_s = ok[-1].captured_at_s
        points = [(s.captured_at_s, s.distance_m) for s in ok if s.captured_at_s >= newest_s - window_s]
        if len(points) < 2:
            points = [(s.captured_at_s, s.distance_m) for s in ok[-2:]]
            if not 0 < points[1][0] - points[0][0] <= max_span_s:
                return None
        return slope(points)

    def streak(self, predicate, since_s: float) -> int:
        """Consecutive newest readings captured at or after since_s that satisfy predicate."""
        count = 0
        for s in reversed(self.history):
            if s.captured_at_s < since_s or not predicate(s):
                break
            count += 1
        return count


# Racing state machine driven only by the left/right side sonars.
# STRAIGHT: hold a look-ahead lateral target from (R - L) / 2 and watch for the inner wall to open.
# CORNER: feed-forward curvature plus outer-wall PD, S-bend handover, early cancel.
# STOP: motor off after the lap limit or a safety stop.
class SideSonarController:
    def __init__(self, config: SideSonarConfig = SideSonarConfig(), start_corner: int = 1,
                 finish_after_corners: Optional[int] = None, finish_straight_s: float = 0.0,
                 first_straight_m: Optional[float] = None, launch_s: float = 0.0,
                 launch_turn_rad: float = 0.0, launch_straight: bool = False):
        """start_corner: the first corner ahead (1..6). first_straight_m: rough distance
        from the start to that corner. Default None: unknown (the race starts after
        line tracing at no fixed point), so the first straight uses no dead-reckoned
        distance: no TIMEOUT gating and approach duty until the first corner.
        launch_s: drive at max_duty for this long from the first step (start after the
        green light), with no corner detection (the hand-off point at the traffic light
        has no usable left wall: 2026-12-08 run entered C1 at 0.12 s). Steering:
          1. launch_turn_rad (left positive): heading error left by the line stage, which
             set the wheels along the tape at the red light. Keep that wheel angle
             (curvature tan(|turn|) / wheelbase) until the dead-reckoned turn reaches it.
             The right wall can end the turn earlier (see _launch_step).
          2. Then hold a right-wall reading (the lane centre at the hand-off point is not
             known): the reading at the end of the turn, or the mean of the first
             readings when there was no turn or the car was closing in on the wall.
        launch_straight: course-only start (no line stage): wheels centred for the whole
        launch, no turn and no wall holding.
        Normal course driving follows."""
        problems = config.problems()
        if problems:
            raise ValueError("; ".join(problems))
        n = len(config.course.order)
        if type(start_corner) is not int or not 1 <= start_corner <= n:
            raise ValueError(f"start_corner must be 1..{n}")
        self.cfg = config
        self.t = config.tuning
        self.map = SteeringMap(config.servo, config.vehicle.wheelbase_m)
        self.order = config.course.order
        self.half_width = config.course.track_width_m / 2
        self.first_straight_m = first_straight_m
        if not 0.0 <= launch_s <= 2.0:
            raise ValueError("launch_s must be 0..2 s")
        self.launch_s = launch_s
        self.launched = False                    # a corner was entered: launch over
        self.launch_right_m = None               # right wall distance held during launch (None: base)
        self.launch_init = []                    # first right readings of the launch (base = mean)
        self.launch_turn_over = False            # turn ended early by the right wall
        self.launch_away_streak = 0
        self.right_new = False                   # this step brought a new right sample
        if abs(launch_turn_rad) > math.radians(45):
            raise ValueError("launch_turn_rad must be within +/-45 deg")
        self.launch_turn_rad = launch_turn_rad
        self.launch_straight = launch_straight
        self.launch_turned = 0.0                 # dead-reckoned |turn| so far in the launch
        self.lateral_from_launch = False         # lateral_history holds launch values
        self.finish_after_corners = finish_after_corners
        self.finish_straight_s = finish_straight_s
        self.left, self.right = SideTracker(), SideTracker()
        self.mode = STRAIGHT
        self.next_index: Optional[int] = start_corner - 1    # None = order lost
        self.corner_dir = 0
        self.corner_number = 0
        self.corner_started_s = None
        self.entered_from_straight = False
        self.brake_s = 0.0
        self.corner_magnitude = None
        self.corner_turn = 0.0                    # dead-reckoned |heading change| in this corner (rad)
        self.s_near_since = None                  # before an S: inner beam first saw the next outer wall
        self.pre_corner_index: Optional[int] = None
        self.lateral_history = deque(maxlen=8)    # (time, look-ahead lateral) on the straight
        self.speed_est = 0.0
        self.straight_distance = 0.0
        self.last_duty = 0.0
        self.last_step_s = None
        self.last_exit_s = -math.inf
        self.open_since_s = None
        self.corners_done = 0
        self.started_s = None
        self.stop_reason = ""
        self.last_curvature = 0.0

    # ------------------------------------------------------------------ helpers
    # A reading counts as 'open' (no wall) when it timed out or is beyond open_m.
    def _is_open(self, s: RangeSample) -> bool:
        return s.status == RangeStatus.TIMEOUT or (s.status == RangeStatus.OK and s.distance_m > self.t.open_m)

    # A reading counts as a wall when it is a valid echo within wall_max_m.
    def _is_wall(self, s: RangeSample) -> bool:
        return s.status == RangeStatus.OK and s.distance_m <= self.t.wall_max_m

    # A valid echo closer than exit_m (used to detect the exit / outer wall).
    def _near(self, s: RangeSample) -> bool:
        return s.status == RangeStatus.OK and s.distance_m <= self.t.exit_m

    # Tracker on the given side: +1 = left, -1 = right.
    def _side(self, direction: int) -> SideTracker:
        return self.left if direction > 0 else self.right

    # Median-filtered distance of one side (None if too old or missing).
    def _wall_distance(self, tracker: SideTracker, now_s: float) -> Optional[float]:
        return tracker.filtered_distance(now_s, self.t.max_age_s, self.t.filter_window_s)

    # Filtered wall distance, or None when that side does not see a wall.
    def _fresh_wall(self, tracker: SideTracker, now_s: float) -> Optional[float]:
        d = self._wall_distance(tracker, now_s)
        return d if d is not None and d <= self.t.wall_max_m else None

    def lateral_estimate(self, now_s: float) -> Optional[float]:
        """Look-ahead lateral offset (m, positive left of centre) from straight side walls."""
        lo = self.cfg.sensors.left.y_m
        ro = -self.cfg.sensors.right.y_m
        dl = self._fresh_wall(self.left, now_s)
        dr = self._fresh_wall(self.right, now_s)
        if dl is not None and dr is not None:
            # Average of the two single-side estimates below; the track width cancels.
            y = (dr * SIN60 + ro - dl * SIN60 - lo) / 2
        elif dl is not None:
            y = self.half_width - lo - dl * SIN60
        elif dr is not None:
            y = dr * SIN60 + ro - self.half_width
        else:
            return None
        return y + self.t.side_bias_m

    # Direction (+1 left / -1 right) of the corner `offset` places ahead in the course order.
    def _expected(self, offset: int = 0) -> Optional[int]:
        if self.next_index is None:
            return None
        return self.order[(self.next_index + offset) % len(self.order)]

    # Clamp curvature and duty, remember them and package a Decision.
    def _decision(self, duty, curvature, now_s, event="", reason="", lateral=None):
        curvature = self.map.clamp_curvature(curvature)
        self.last_curvature = curvature
        duty = max(0.0, min(self.t.max_duty, duty))
        self.last_duty = duty
        return Decision(duty, self.map.curvature_to_steer(curvature), curvature, self.mode,
                        self.corner_number if self.mode == CORNER else 0,
                        0 if self.next_index is None else self.next_index + 1, lateral, event, reason)

    # Enter STOP with the given reason and output zero duty.
    def _stop(self, now_s, reason) -> Decision:
        self.mode = STOP
        self.stop_reason = reason
        return self._decision(0.0, self._stop_curvature(now_s), now_s, event="stop", reason=reason)

    def _stop_curvature(self, now_s) -> float:
        """Wheels straight when stopped, except when coasting out after the last lap:
        then keep the lane so leftover heading does not carry the car into a wall."""
        if self.stop_reason != "finished":
            return 0.0
        lateral = self.lateral_estimate(now_s)
        return 0.0 if lateral is None else self._lane_curvature(now_s, lateral)[0]

    # Switch to CORNER mode for a bend in `direction`; checks it against the course order.
    def _enter_corner(self, now_s, direction) -> str:
        self.pre_corner_index = self.next_index
        self.corner_turn = 0.0
        self.s_near_since = None
        self.launched = True
        expected = self._expected()
        event = "corner_enter"
        if expected is None:
            event += ":order_lost"
        elif expected != direction:
            event += ":order_mismatch"
            self.next_index = None
        if direction < 0:
            # The only right bend is C5: re-anchor the course order.
            if -1 in self.order:
                self.next_index = self.order.index(-1)
        self.mode = CORNER
        self.corner_dir = direction
        self.corner_started_s = now_s
        self.corner_number = 0 if self.next_index is None else self.next_index + 1
        return event

    # Motor duty for the current corner (per-corner override if configured).
    def _corner_duty(self) -> float:
        t = self.t
        if t.corner_duty_by_corner is not None and self.corner_number:
            return t.corner_duty_by_corner[self.corner_number - 1]
        return t.corner_duty

    def _handover_open(self, outer: SideTracker) -> bool:
        """The outer side of the current bend has opened (S handover).

        A streak that relies on TIMEOUT readings needs open_samples_timeout readings
        (dropped echoes come in pairs often enough at a 20 ms update), unless the last
        echo before the streak was already moving away from the wall: the real S
        opening shows the outer range growing just before the echo is lost."""
        t = self.t
        history = list(outer.history)
        streak = outer.streak(self._is_open, self.corner_started_s)
        need = t.open_samples
        if any(r.status == RangeStatus.TIMEOUT for r in history[-need:]):
            before = [r for r in history[:len(history) - streak] if r.status == RangeStatus.OK]
            if not before or before[-1].distance_m < t.handover_rising_m:
                need = max(need, t.open_samples_timeout)
        return streak >= need

    def _s_bend_follows(self, direction: int) -> bool:
        """True when the next corner turns the other way with (almost) no straight between."""
        if self.next_index is None:
            return False
        following = (self.next_index + 1) % len(self.order)
        return (self.order[following] == -direction
                and self.cfg.course.straight_before_m[following] <= self.t.s_bend_max_straight_m)

    def _expected_straight_m(self) -> Optional[float]:
        """Prior length of the current straight; None when unknown (first straight, lost order)."""
        if self.next_index is None:
            return None
        if self.corners_done == 0:
            return self.first_straight_m
        return self.cfg.course.straight_before_m[self.next_index]

    def _approaching(self) -> bool:
        """True near the dead-reckoned end of the straight (or when the order is lost)."""
        length = self._expected_straight_m()
        if length is None:
            return True
        margin = self.t.approach_margin_m + self.t.approach_margin_fraction * length
        return self.straight_distance >= length - margin

    def _straight_fraction(self) -> float:
        """Dead-reckoned share of the expected straight covered since the last exit."""
        length = self._expected_straight_m()
        if length is None or length <= 0:
            return 1.0          # lost order or no straight: no gating
        return self.straight_distance / length

    def _update_speed(self, now_s: float):
        """Open-loop speed estimate from the commanded duty (used for braking time only)."""
        if self.last_step_s is not None:
            dt = max(0.0, now_s - self.last_step_s)
            self.speed_est = self.cfg.speed.step(self.speed_est, self.last_duty, dt)
            if self.mode == STRAIGHT:
                self.straight_distance += self.speed_est * dt
                if self.launching(now_s) and not self.launch_turn_over:
                    self.launch_turned += abs(self.last_curvature) * self.speed_est * dt
            elif self.mode == CORNER:
                self.corner_turn += abs(self.last_curvature) * self.speed_est * dt
        self.last_step_s = now_s

    # Count a completed corner and advance to the next one in the course order.
    def _finish_corner(self):
        self.corners_done += 1
        if self.next_index is not None:
            self.next_index = (self.next_index + 1) % len(self.order)

    # --------------------------------------------------------------------- step
    # One control step: feed the new samples, update speed, then run the active mode.
    def step(self, now_s: float, left: Optional[RangeSample], right: Optional[RangeSample]) -> Decision:
        t = self.t
        if self.started_s is None:
            self.started_s = now_s
        self.left.update(left)
        self.right_new = self.right.update(right)
        self._update_speed(now_s)
        if self.mode == STOP:
            return self._decision(0.0, self._stop_curvature(now_s), now_s, reason=self.stop_reason)

        # ---- safety ----
        if t.contact_stop:
            for name, tracker in (("left", self.left), ("right", self.right)):
                d = tracker.fresh_distance(now_s, t.max_age_s)
                if d is not None and d < t.contact_m:
                    return self._stop(now_s, "contact_" + name)
        alive = [s for s in (self.left.last_valid_s, self.right.last_valid_s) if s is not None]
        last_alive = max(alive) if alive else self.started_s
        if now_s - last_alive > t.blind_stop_s:
            return self._stop(now_s, "blind")
        if (self.finish_after_corners is not None and self.mode == STRAIGHT
                and self.corners_done >= self.finish_after_corners
                and now_s - self.last_exit_s >= self.finish_straight_s):
            return self._stop(now_s, "finished")

        if self.mode == CORNER:
            return self._corner_step(now_s)
        return self._straight_step(now_s)

    def _lane_curvature(self, now_s: float, lateral: float):
        """Straight-line lane keeping: (curvature, lateral rate) from the look-ahead error."""
        t = self.t
        gain = t.lateral_gain / (1.0 + (self.speed_est / t.gain_rolloff_mps) ** 2)
        history = self.lateral_history
        if history and now_s - history[-1][0] > 0.15:
            history.clear()                     # stale: do not differentiate across a gap
        if not history or now_s > history[-1][0]:
            history.append((now_s, lateral))
        points = [p for p in history if p[0] >= now_s - t.rate_window_s]
        if len(points) < 2:
            points = list(history)[-2:]
        rate = (slope(points) or 0.0) if len(points) >= 2 else 0.0
        curvature = -gain * (lateral - t.straight_offset_m + t.lateral_rate_s * rate)
        return max(-t.straight_curvature_limit, min(t.straight_curvature_limit, curvature)), rate

    def lane_keep_step(self, now_s: float, left: Optional[RangeSample], right: Optional[RangeSample],
                       speed_mps: float):
        """Lane keeping only, no corner logic (bench E2 straight runs).

        Returns (Car.steer value, look-ahead lateral or None). Wheels straight without a wall.
        """
        self.left.update(left)
        self.right.update(right)
        self.speed_est = max(0.0, speed_mps)
        lateral = self.lateral_estimate(now_s)
        if lateral is None:
            self.lateral_history.clear()
            return 0.0, None
        curvature, _ = self._lane_curvature(now_s, lateral)
        return self.map.curvature_to_steer(self.map.clamp_curvature(curvature)), lateral

    # STRAIGHT mode: launch handling, lateral hold from both walls and
    # corner-entry detection when the expected inner wall opens.
    def _straight_step(self, now_s: float) -> Decision:
        t = self.t
        since = self.last_exit_s
        lateral = self.lateral_estimate(now_s)
        if self.launching(now_s):
            return self._launch_step(now_s)
        if now_s - self.last_exit_s >= t.min_straight_s:
            expected = self._expected()
            opened = {}
            for d in (1, -1):
                tracker = self._side(d)
                latest = tracker.latest()
                # One reading is enough only for a real far echo on the expected side;
                # a lone TIMEOUT can be a dropped echo, so it needs the full count.
                quick = (d == expected and latest is not None and latest.status == RangeStatus.OK
                         and latest.captured_at_s >= since and latest.distance_m > t.open_quick_m)
                streak = tracker.streak(self._is_open, since)
                if quick:
                    need = t.open_samples_expected
                else:
                    need = t.open_samples if expected in (None, d) else t.open_samples_unexpected
                    recent = list(tracker.history)[-max(need, t.open_samples_timeout):]
                    if any(r.status == RangeStatus.TIMEOUT for r in recent[-need:]):
                        need = max(need, t.open_samples_timeout)
                        if self._straight_fraction() < t.timeout_open_min_fraction:
                            streak = 0  # too early on this straight for a TIMEOUT-based corner
                opened[d] = streak >= need
            for direction in (1, -1):
                other = self._side(-direction)
                if opened[direction] and not opened[-direction] and self._fresh_wall(other, now_s) is not None:
                    event = self._enter_corner(now_s, direction)
                    self.entered_from_straight = True
                    corner_speed = self.cfg.speed.steady_speed(self._corner_duty())
                    self.brake_s = min(t.entry_brake_max_s, self.cfg.speed.coast_time(self.speed_est, corner_speed))
                    self.open_since_s = None
                    return self._corner_step(now_s, event)
            if opened[1] or opened[-1]:
                # Opening without a usable opposite wall: unexplained. Hold straight, slow down.
                if self.open_since_s is None:
                    self.open_since_s = now_s
                if t.one_side_open_stop_s is not None and now_s - self.open_since_s > t.one_side_open_stop_s:
                    return self._stop(now_s, "unexplained_opening")
            else:
                self.open_since_s = None
        if self.lateral_from_launch:
            self.lateral_history.clear()         # the two references differ: no rate across the switch
            self.lateral_from_launch = False
        if lateral is None:
            self.lateral_history.clear()
            return self._decision(t.corner_duty, 0.0, now_s, reason="no_wall", lateral=None)
        curvature, rate = self._lane_curvature(now_s, lateral)
        if now_s - self.last_exit_s < t.exit_hold_s or self.open_since_s:
            duty = t.corner_duty
        elif (self._approaching() or abs(lateral - t.straight_offset_m) > t.settle_error_m
              or abs(rate) > t.settle_rate_mps):
            duty = min(t.straight_duty, t.approach_duty)
        else:
            duty = t.straight_duty
        return self._decision(duty, curvature, now_s, lateral=lateral)

    def launching(self, now_s: float) -> bool:
        """In the launch phase (also True before the first step when launch_s > 0)."""
        if self.mode != STRAIGHT or self.launched:
            return False
        if self.started_s is None:
            return self.launch_s > 0
        return now_s - self.started_s < self.launch_s

    def _launch_step(self, now_s: float) -> Decision:
        """Max duty; first the heading turn left by the line stage, then hold the right wall.

        The turn ends at the dead-reckoned target, or earlier from the right wall:
        moving away (launch_away_m, launch_away_samples in a row) -> hold that reading;
        closing in (one reading launch_closer_m below the base) -> hold the base
        (mean of the first launch_init_samples right readings)."""
        t = self.t
        if self.launch_straight:
            self.lateral_from_launch = True
            self.lateral_history.clear()
            return self._decision(t.max_duty, 0.0, now_s, reason="launch_straight", lateral=None)
        latest = self.right.latest() if self.right_new else None
        reading = latest.distance_m if latest is not None and latest.status == RangeStatus.OK else None
        if reading is not None and len(self.launch_init) < t.launch_init_samples:
            self.launch_init.append(reading)
        base = sum(self.launch_init) / len(self.launch_init) if self.launch_init else None
        turning = not self.launch_turn_over and abs(self.launch_turn_rad) - self.launch_turned > 0
        if turning and reading is not None and base is not None:
            if reading < base - t.launch_closer_m:
                self.launch_turn_over, turning = True, False
                self.launch_right_m = None                       # hold the base
            else:
                self.launch_away_streak = self.launch_away_streak + 1 if reading >= base + t.launch_away_m else 0
                if self.launch_away_streak >= t.launch_away_samples:
                    self.launch_turn_over, turning = True, False
                    self.launch_right_m = reading
        if turning:
            curvature = math.copysign(math.tan(abs(self.launch_turn_rad)) / self.map.wheelbase_m,
                                      self.launch_turn_rad)
            return self._decision(t.max_duty, curvature, now_s, reason="launch_turn")
        if not self.launch_turn_over and self.launch_turn_rad != 0 and self.launch_right_m is None:
            # Turn done by dead reckoning: hold the reading at this moment.
            self.launch_turn_over = True
            self.launch_right_m = reading if reading is not None else self._fresh_wall(self.right, now_s)
        lateral = self._launch_lateral(now_s)
        self.lateral_from_launch = True
        if lateral is None:
            self.lateral_history.clear()
            return self._decision(t.max_duty, 0.0, now_s, reason="launch", lateral=None)
        curvature, _ = self._lane_curvature(now_s, lateral)
        return self._decision(t.max_duty, curvature, now_s, reason="launch_hold", lateral=lateral)

    def _launch_lateral(self, now_s: float) -> Optional[float]:
        """Lateral (positive left) that keeps the held right reading (default: the launch base)."""
        dr = self._fresh_wall(self.right, now_s)
        target = self.launch_right_m
        if target is None and self.launch_init:
            target = sum(self.launch_init) / len(self.launch_init)
        if dr is None or target is None:
            return None
        return (dr - target) * SIN60 + self.t.straight_offset_m

    # CORNER mode: feed-forward turn plus outer-wall correction; handles the
    # S-bend handover, the outer-close guard, cancel and exit back to STRAIGHT.
    def _corner_step(self, now_s: float, event: str = "") -> Decision:
        t = self.t
        s = self.corner_dir
        inner, outer = self._side(s), self._side(-s)
        elapsed = now_s - self.corner_started_s
        if elapsed > t.max_corner_s:
            return self._stop(now_s, "corner_timeout")
        # Not before an S bend: there the inner beam meets the next bend's outer wall early.
        if (t.cancel_max_turn_deg is not None and self.entered_from_straight
                and not self._s_bend_follows(s)
                and self.corner_turn < math.radians(t.cancel_max_turn_deg)
                and inner.streak(self._is_wall, self.corner_started_s) >= t.cancel_wall_samples):
            return self._cancel_corner(now_s, event)
        if elapsed >= t.min_corner_s:
            # S bend: the outer wall of this corner opens into the inner side of the next one.
            follow = self._expected(1)
            s_bend = self._s_bend_follows(s)
            early = False
            if s_bend and t.s_early_outer_m is not None:
                if (self.s_near_since is None
                        and self.corner_turn >= math.radians(t.s_early_min_turn_deg)
                        and inner.streak(self._near, self.corner_started_s) >= t.exit_samples):
                    self.s_near_since = now_s
                if self.s_near_since is not None:
                    # Outer wall falling away after the inner beam met the next outer wall.
                    away = lambda r: r.status == RangeStatus.OK and r.distance_m > t.s_early_outer_m
                    early = outer.streak(away, self.s_near_since) >= t.open_samples
            if ((follow is None or s_bend)
                    and (early or self._handover_open(outer))
                    and self._fresh_wall(inner, now_s) is not None):
                self._finish_corner()
                event = (event + " " if event else "") + "corner_exit " + self._enter_corner(now_s, -s)
                self.entered_from_straight = False
                return self._corner_step(now_s, event)
            # Before an S bend the inner beam sees the next corner's outer wall early;
            # do not leave to a straight then, wait for the outer opening (handover).
            s_bend_ahead = s_bend and elapsed < t.s_handover_max_s
            if not s_bend_ahead and inner.streak(self._near, self.corner_started_s) >= t.exit_samples:
                self._finish_corner()
                self.mode = STRAIGHT
                self.last_exit_s = now_s
                self.straight_distance = 0.0
                self.corner_dir = 0
                return self._straight_step_with_event(now_s, (event + " " if event else "") + "corner_exit")
        g = self._wall_distance(outer, now_s)
        if g is not None:
            magnitude = t.corner_feedforward + t.outer_gain * (t.outer_gap_ref_m - g)
            g_rate = outer.rate(now_s, t.max_age_s, t.rate_window_s)
            if g_rate is not None:
                magnitude -= t.outer_gain * t.outer_rate_s * g_rate
        elif event or self.corner_magnitude is None:
            magnitude = t.corner_feedforward
        else:
            magnitude = self.corner_magnitude    # outer echo dropped: hold the last value
        if self._outer_close(outer, now_s):
            magnitude = self.map.max_left_curvature if s > 0 else self.map.max_right_curvature
        i = self._wall_distance(inner, now_s)
        if i is not None and i < t.inner_gap_min_m:
            magnitude -= t.inner_gain * (t.inner_gap_min_m - i)
        limit = self.map.max_left_curvature if s > 0 else self.map.max_right_curvature
        if (t.s_unwind_curvature is not None and elapsed >= t.min_corner_s and self._s_bend_follows(s)
                and inner.streak(self._near, self.corner_started_s) >= t.exit_samples):
            # The inner beam already sees the next (opposite) bend's outer wall: start
            # unwinding before the handover, the servo needs ~0.2 s for a full reversal.
            limit = min(limit, t.s_unwind_curvature)
        if (t.exit_unwind_m is not None and elapsed >= t.min_corner_s and not self._s_bend_follows(s)):
            i_raw = inner.fresh_distance(now_s, t.max_age_s)
            if i_raw is not None and i_raw < t.exit_unwind_m:
                # The inner beam is closing on the next straight's wall: the exit is near.
                # Start unwinding now so a slow servo does not carry the turn past it.
                limit = min(limit, t.exit_unwind_curvature)
        floor = t.corner_curvature_min
        if not self.entered_from_straight and elapsed < t.handover_hold_s:
            # Just handed over inside the S bend: reverse the steering decisively.
            floor = max(floor, t.handover_curvature)
        magnitude = max(floor, min(limit, magnitude))
        self.corner_magnitude = magnitude
        duty = self._corner_duty()
        if self.entered_from_straight and elapsed < self.brake_s:
            duty = 0.0
        return self._decision(duty, s * magnitude, now_s, event=event)

    def _outer_close(self, outer: SideTracker, now_s: float) -> bool:
        """An outer echo at or below outer_close_m within the last outer_close_hold_s.

        Near contact the outer echo drops out or jumps far; those readings must not
        loosen the turn."""
        t = self.t
        if t.outer_close_m is None:
            return False
        since = max(self.corner_started_s, now_s - t.outer_close_hold_s)
        return any(r.status == RangeStatus.OK and r.distance_m <= t.outer_close_m
                   and since <= r.captured_at_s <= now_s for r in outer.history)

    def _cancel_corner(self, now_s: float, event: str) -> Decision:
        """The opening was a wall glitch: back to the same straight, corner not counted."""
        turned = math.degrees(self.corner_turn)
        self.mode = STRAIGHT
        self.next_index = self.pre_corner_index
        self.corner_dir = 0
        self.corner_number = 0
        self.brake_s = 0.0
        self.lateral_history.clear()
        return self._straight_step_with_event(
            now_s, (event + " " if event else "") + f"corner_cancel:{turned:.0f}deg")

    # Run a straight step and prefix an event tag (e.g. corner exit) to its log entry.
    def _straight_step_with_event(self, now_s: float, event: str) -> Decision:
        d = self._straight_step(now_s)
        return Decision(d.duty_pct, d.steer, d.curvature, d.mode, d.corner, d.next_corner,
                        d.lateral_m, (event + " " + d.event).strip(), d.reason)
