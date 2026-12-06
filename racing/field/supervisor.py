"""Safety supervisor around B's FusionController for practice runs (B's code unchanged).

B's controller turns every non-OK side reading (TIMEOUT, INVALID, stale) into
"no wall", i.e. an OPEN side, and with both side walls visible it keeps
creeping when the front has no echo. For practice runs this layer adds:

    S1 side TIMEOUT confirmation   one TIMEOUT right after an OK reading is not yet
                                   "open": the last OK sample is passed on with its
                                   ORIGINAL timestamp (B's own max_age still applies)
                                   until ``side_timeout_confirm`` TIMEOUTs in a row.
    S2 turn evidence               an ultrasonic turn towards a side needs evidence that
                                   the side is open (OK and wider, or confirmed TIMEOUT);
                                   otherwise the motor is held at 0 for that step.
    S3 front clearance bound       the front must be known clear: last OK front distance
                                   (or the MEASURED reliable range for a TIMEOUT of a
                                   healthy sensor) minus the worst-case travel since, must
                                   stay above the required stop distance. Side walls alone
                                   never count as "front clear".
    S4 sensor fault                ``fault_stop_count`` INVALID / MISSING in a row on any
                                   sensor latches a stop.
    S5 stale / loop delay          all sensors stale, or a control step later than
                                   ``loop_max_dt_s``: motor 0 for that step; repeated -> latch.
    S6 side contact                a side reading below ``side_contact_m`` (side sensors are
                                   flush with the 150 mm body, so this is the body gap at the
                                   sensor) holds the motor at 0.
    S7 end of run                  a supervisor stop that lasts ``end_after_s`` ends the run
                                   (``SupervisorStop``); race() then sets the motor to 0.

It also estimates the speed from the front ultrasonic only when that is
geometrically sound (straight corridor, no turn, front decreasing, motor on),
otherwise it reports None with the reason. The estimate is for the log only.

This layer can only REMOVE motor output (or keep B's steering); it never adds
speed or steering. Not tested on the real car.
"""
import math
from dataclasses import dataclass, field, fields
from typing import Dict, List, Optional, Tuple

from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData

SENSORS = ("left", "front", "right")


class SupervisorStop(Exception):
    """Raised from step() to end the run; race() sets the motor to 0 in its finally."""

    def __init__(self, reason: str):
        super().__init__(reason)
        self.reason = reason


@dataclass
class SupervisorParams:
    front_stop_m: float                       # required stop distance at the profile's max duty (front sensor)
    v_max_mps: float                          # worst-case speed for dead reckoning (measured speed x margin)
    front_reliable_range_m: Optional[float] = None   # MEASURED: a TIMEOUT of a healthy front sensor means farther
    side_timeout_confirm: int = 2
    fault_stop_count: int = 4
    loop_max_dt_s: float = 0.25
    loop_delay_latch: int = 3
    stale_s: float = 0.45                     # all three sensors older than this -> stop
    side_contact_m: float = 0.03
    end_after_s: float = 2.0
    turn_margin_m: float = 0.10               # side reading this much wider than the other = open evidence
    speed_window_s: float = 0.6

    def problems(self) -> List[str]:
        out = []
        if not (self.front_stop_m > 0 and math.isfinite(self.front_stop_m)):
            out.append("supervisor.front_stop_m must be positive")
        if not (self.v_max_mps > 0 and math.isfinite(self.v_max_mps)):
            out.append("supervisor.v_max_mps must be positive (measured speed at the max duty)")
        if self.front_reliable_range_m is not None and not self.front_reliable_range_m > self.front_stop_m:
            out.append("front_reliable_range_m must exceed front_stop_m")
        if self.side_timeout_confirm < 1 or self.fault_stop_count < 1 or self.loop_delay_latch < 1:
            out.append("supervisor counts must be >= 1")
        return out


@dataclass
class SupervisedDebug:
    """One step: B's decision, what the supervisor changed and why (control.csv detail)."""
    mode: str = "INIT"                 # B mode, or SUP_<reason> when the supervisor holds the motor
    b_mode: str = ""
    b_pwm: float = 0.0
    b_steering_rad: float = 0.0
    stop_reason: str = ""              # supervisor reason ("" = B's command passed)
    latched: str = ""
    turn_dir: int = 0
    turn_source: str = ""
    offset_m: Optional[float] = None
    opening_side: int = 0
    near_wall: int = 0
    left_ok: bool = False
    front_ok: bool = False
    right_ok: bool = False
    side_held: str = ""                # side whose TIMEOUT was not yet confirmed (S1)
    front_bound_m: Optional[float] = None
    front_bound_source: str = ""
    dt_s: Optional[float] = None
    lr_skew_s: Optional[float] = None
    front_age_s: Optional[float] = None
    bad_counts: str = ""
    speed_mps: Optional[float] = None
    speed_method: str = "none"
    speed_confidence: Optional[float] = None


class SupervisedController:
    """Duck-types FusionController for run_course.race (p, debug, reset, step)."""

    def __init__(self, inner, params: SupervisorParams):
        issues = params.problems()
        if issues:
            raise ValueError("supervisor parameters: " + "; ".join(issues))
        self.inner, self.sp = inner, params
        self.p = inner.p
        self.reset()

    # ------------------------------------------------------------------
    def reset(self) -> None:
        self.inner.reset()
        self.debug = SupervisedDebug()
        self._last_ok: Dict[str, Optional[RangeSample]] = {n: None for n in SENSORS}
        self._timeouts = {n: 0 for n in SENSORS}
        self._faults = {n: 0 for n in SENSORS}
        self._last_seen: Dict[str, Optional[float]] = {n: None for n in SENSORS}
        self._last_status: Dict[str, Optional[RangeStatus]] = {n: None for n in SENSORS}
        self._bound: Optional[Tuple[float, float, str]] = None     # (distance, at time, source)
        self._prev_now: Optional[float] = None
        self._delays = 0
        self._latched = ""
        self._stop_since: Optional[float] = None
        self._front_hist: List[Tuple[float, float]] = []
        self._motor_on_since: Optional[float] = None
        self.counts: Dict[str, int] = {}

    # ------------------------------------------------------------------
    def _observe(self, sensors: SensorData) -> None:
        """Count consecutive TIMEOUT / fault per sensor, once per NEW sample."""
        for name in SENSORS:
            s = getattr(sensors, name)
            if self._last_seen[name] == s.captured_at_s and self._last_status[name] == s.status:
                continue
            self._last_seen[name], self._last_status[name] = s.captured_at_s, s.status
            if s.status == RangeStatus.OK:
                self._last_ok[name] = s
                self._timeouts[name] = self._faults[name] = 0
            elif s.status == RangeStatus.TIMEOUT:
                self._timeouts[name] += 1
                self._faults[name] = 0
            elif s.status in (RangeStatus.INVALID, RangeStatus.MISSING) and s.captured_at_s > 0:
                self._faults[name] += 1
            if name == "front":
                self._update_bound(s)

    def _filtered(self, sensors: SensorData) -> Tuple[SensorData, str]:
        """S1: hold the last OK side sample (original timestamp) until a TIMEOUT is confirmed."""
        held = []
        out = {}
        for name in SENSORS:
            s = getattr(sensors, name)
            last = self._last_ok[name]
            if (name != "front" and s.status == RangeStatus.TIMEOUT and last is not None
                    and self._timeouts[name] < self.sp.side_timeout_confirm):
                out[name] = last
                held.append(name)
            else:
                out[name] = s
        return SensorData(out["left"], out["front"], out["right"]), ",".join(held)

    def _update_bound(self, s: RangeSample) -> None:
        if s.status == RangeStatus.OK:
            self._bound = (s.distance_m, s.captured_at_s, "ok")
        elif (s.status == RangeStatus.TIMEOUT and self.sp.front_reliable_range_m is not None
              and self._faults["front"] == 0):
            self._bound = (self.sp.front_reliable_range_m, s.captured_at_s, "timeout=beyond measured range")
        # INVALID / MISSING: keep the old bound; it shrinks with the worst-case travel.

    def _front_bound(self, now: float) -> Tuple[Optional[float], str]:
        if self._bound is None:
            return None, "no front reading yet"
        distance, at, source = self._bound
        return distance - self.sp.v_max_mps * max(0.0, now - at), source

    def _open_evidence(self, side: str) -> bool:
        other = "right" if side == "left" else "left"
        if self._timeouts[side] >= self.sp.side_timeout_confirm:
            return True
        mine, theirs = self._last_ok[side], self._last_ok[other]
        if self._last_status[side] != RangeStatus.OK or mine is None:
            return False
        widest = (self.p.track.width_max_m - 2 * self.p.ultrasonic.side_sensor_offset_m
                  + self.p.corner.opening_margin_m)
        if mine.distance_m > widest:
            return True
        return theirs is not None and mine.distance_m > theirs.distance_m + self.sp.turn_margin_m

    # ------------------------------------------------------------------
    def step(self, sensors: SensorData, track, now_s: float) -> ControlCommand:
        sp = self.sp
        dbg = SupervisedDebug()
        dt = None if self._prev_now is None else now_s - self._prev_now
        self._prev_now = now_s
        dbg.dt_s = dt
        self._observe(sensors)
        filtered, dbg.side_held = self._filtered(sensors)
        cmd = self.inner.step(filtered, track, now_s)
        b = self.inner.debug
        dbg.b_mode, dbg.b_pwm, dbg.b_steering_rad = b.mode, cmd.motor_pwm, cmd.steering_rad
        for key in ("turn_dir", "turn_source", "offset_m", "opening_side", "near_wall", "left_ok", "front_ok",
                    "right_ok"):
            setattr(dbg, key, getattr(b, key))
        left, right, front = sensors.left, sensors.right, sensors.front
        if left.status == RangeStatus.OK and right.status == RangeStatus.OK:
            dbg.lr_skew_s = abs(left.captured_at_s - right.captured_at_s)
        dbg.front_age_s = now_s - front.captured_at_s if front.captured_at_s > 0 else None
        dbg.bad_counts = ",".join(f"{n}:t{self._timeouts[n]}/f{self._faults[n]}" for n in SENSORS)
        bound, source = self._front_bound(now_s)
        dbg.front_bound_m, dbg.front_bound_source = bound, source

        reason = ""
        # S4 sensor fault (latched)
        for name in SENSORS:
            if self._faults[name] >= sp.fault_stop_count:
                self._latched = self._latched or f"SENSOR_FAULT_{name.upper()}"
        # S5 loop delay
        if dt is not None and dt > sp.loop_max_dt_s:
            self._delays += 1
            reason = "LOOP_DELAY"
            if self._delays >= sp.loop_delay_latch:
                self._latched = self._latched or "LOOP_DELAY_REPEATED"
        else:
            self._delays = 0
        ages = [now_s - getattr(sensors, n).captured_at_s for n in SENSORS
                if getattr(sensors, n).captured_at_s > 0]
        if not reason and len(ages) == 3 and min(ages) > sp.stale_s:
            reason = "ALL_STALE"
        # S6 side contact
        if not reason:
            for name in ("left", "right"):
                s = getattr(sensors, name)
                if s.status == RangeStatus.OK and s.distance_m < sp.side_contact_m:
                    reason = f"SIDE_CONTACT_{name.upper()}"
        # S3 front clearance
        if not reason and cmd.motor_pwm > 0:
            if bound is None:
                reason = "FRONT_UNKNOWN"
            elif bound <= sp.front_stop_m:
                reason = "FRONT_CLEARANCE" if source == "ok" else "FRONT_UNKNOWN"
        # S2 turn evidence
        if not reason and cmd.motor_pwm > 0 and b.turn_dir and b.turn_source == "ultrasonic":
            side = "left" if b.turn_dir > 0 else "right"
            if not self._open_evidence(side):
                reason = f"TURN_{side.upper()}_UNCONFIRMED"
        if self._latched:
            reason = self._latched
        dbg.latched = self._latched

        if reason:
            self.counts[reason] = self.counts.get(reason, 0) + 1
            dbg.stop_reason = reason
            dbg.mode = "SUP_" + reason
            out = ControlCommand(0.0, cmd.steering_rad)
            if self._stop_since is None:
                self._stop_since = now_s
        else:
            dbg.mode = b.mode
            out = cmd
            if out.motor_pwm > 0:
                self._stop_since = None
        # B's own stop (FRONT_STOP, NO_GUIDANCE ...) also counts towards the end of the run.
        if out.motor_pwm <= 0 and self._stop_since is None:
            self._stop_since = now_s
        self._speed(dbg, sensors, now_s, out)
        self.debug = dbg
        if self._latched or (self._stop_since is not None and now_s - self._stop_since >= sp.end_after_s):
            final = self._latched or (dbg.stop_reason or dbg.b_mode)
            raise SupervisorStop(f"{final} for {now_s - (self._stop_since or now_s):.1f} s")
        return out

    # ------------------------------------------------------------------
    def _speed(self, dbg: SupervisedDebug, sensors: SensorData, now: float, out: ControlCommand) -> None:
        """Front-ultrasonic speed, only on a straight with the motor on; else None + reason."""
        if out.motor_pwm > 0:
            self._motor_on_since = self._motor_on_since if self._motor_on_since is not None else now
        else:
            self._motor_on_since = None
            self._front_hist.clear()
        f = sensors.front
        if f.status == RangeStatus.OK and (not self._front_hist or self._front_hist[-1][0] != f.captured_at_s):
            self._front_hist.append((f.captured_at_s, f.distance_m))
        self._front_hist = [p for p in self._front_hist if p[0] >= now - self.sp.speed_window_s]
        why = ""
        if self._motor_on_since is None:
            why = "motor off"
        elif dbg.turn_dir:
            why = "turning"
        elif not (dbg.left_ok and dbg.right_ok) or dbg.opening_side:
            why = "not a straight corridor"
        elif self.sp.front_reliable_range_m and any(d > self.sp.front_reliable_range_m
                                                    for _, d in self._front_hist):
            why = "front beyond the measured range"
        elif len(self._front_hist) < 3:
            why = "too few front readings"
        if why:
            dbg.speed_method = "none: " + why
            return
        n = len(self._front_hist)
        mt = sum(t for t, _ in self._front_hist) / n
        md = sum(d for _, d in self._front_hist) / n
        stt = sum((t - mt) ** 2 for t, _ in self._front_hist)
        if stt <= 0:
            dbg.speed_method = "none: no time spread"
            return
        slope = sum((t - mt) * (d - md) for t, d in self._front_hist) / stt
        resid = math.sqrt(sum((d - (md + slope * (t - mt))) ** 2 for t, d in self._front_hist) / n)
        if slope >= 0:
            dbg.speed_method = "none: front not decreasing"
            return
        dbg.speed_mps = -slope
        dbg.speed_method = f"front_fit_{n}"
        dbg.speed_confidence = round(max(0.0, min(1.0, (n - 2) / 4)) * max(0.0, 1 - resid / 0.02), 3)


def debug_fields() -> List[str]:
    return [f.name for f in fields(SupervisedDebug)]
