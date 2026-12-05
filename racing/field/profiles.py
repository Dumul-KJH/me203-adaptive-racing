"""Practice-run profiles: one steering limit + one duty cap, checked against the measurements.

A profile never invents a number. It picks
    * the |Car.steer| limit       (0.8 = measured 12/03; 1.0 needs its own circle tests),
    * the motor duty cap          (the SAME duty whose coast / stop distance was measured),
and derives from the measurement file:
    * max_steering_rad            weaker side at the limit (measured / interpolated only),
    * asymmetric Car.steer map    per side (racing.field.steering_map),
    * front stop distance         coast + speed x sensor delay + margin at the cap (only grows),
    * supervisor limits           worst-case speed for dead reckoning, measured front range.

``resolve()`` returns the parameters and a list of BLOCKERS; a run with blockers
is refused. B's racing parameters (gains, corner logic, speeds) are kept; only
duties above the cap are limited by HardwareParams.max_duty and noted.
"""
import math
from dataclasses import asdict, dataclass, field, replace
from typing import Dict, List, Optional

from racing.field import measurements as M

SPEED_MARGIN = 1.25          # worst-case speed = measured speed at the cap x this (dead reckoning only)
DUTY_HARD_MAX = 40.0         # never above B's HardwareParams.max_duty default


@dataclass(frozen=True)
class Profile:
    name: str
    steer_limit: float
    duty: str                 # "slow": lowest measured coast duty >= max(30, min moving + 2); or a number
    description: str


PROFILES: Dict[str, Profile] = {p.name: p for p in (
    Profile("slow-08", 0.8, "slow", "first runs: measured +/-0.8 steering, lowest measured safe duty"),
    Profile("base-08", 0.8, "34", "measured +/-0.8 steering, B's straight duty 34 %"),
    Profile("slow-10", 1.0, "slow", "full servo range (B 12/03); needs circle tests at +/-1.0"),
    Profile("base-10", 1.0, "34", "full servo range at 34 %; needs circle tests at +/-1.0"),
    Profile("fast-10", 1.0, "40", "40 % measured cap; V3 straight boost only on confirmed corridor"),
    Profile("target-60", 1.0, "60", "target controller only; exact measured 60% speed/coast required"),
    Profile("target-80", 1.0, "80", "target controller only; exact measured 80% speed/coast required"),
    Profile("target-100", 1.0, "100", "target controller only; exact measured 100% speed/coast required"),
)}
DEFAULT_PROFILE = "slow-08"


@dataclass
class Resolved:
    profile: Profile
    fusion: object = None
    hw: object = None
    steering_map: object = None
    supervisor: object = None
    duty_cap: Optional[float] = None
    stop_needed_m: Optional[float] = None
    blockers: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)
    speed_table: List[dict] = field(default_factory=list)

    def summary(self) -> dict:
        out = {"profile": asdict(self.profile), "duty_cap_pct": self.duty_cap,
               "stop_needed_m": self.stop_needed_m, "blockers": self.blockers, "warnings": self.warnings,
               "notes": self.notes}
        if self.steering_map is not None:
            out["steering_map"] = self.steering_map.describe()
        if self.supervisor is not None:
            out["supervisor"] = asdict(self.supervisor)
        return out


def slow_duty(data: dict) -> Optional[float]:
    """Lowest measured coast duty that is >= max(30, min moving duty + 2)."""
    min_duty = M.get(data, "motor.min_moving_duty_pct")
    if min_duty is None:
        return None
    floor = max(30.0, float(min_duty) + 2.0)
    rows = sorted(r["duty_pct"] for r in (M.get(data, "motor.speed_table") or [])
                  if r.get("coast_stop_m") and r.get("speed_mps") and r["duty_pct"] >= floor - 1e-9)
    return rows[0] if rows else None


def duties_to_measure(data: dict, profile: Profile) -> List[float]:
    """Constant-duty runs this profile still needs (coast + speed at the cap)."""
    if profile.name.startswith("target-"):
        return []  # high-duty values are entered from an explicit separate probe
    if profile.duty == "slow":
        min_duty = M.get(data, "motor.min_moving_duty_pct")
        if min_duty is None:
            return []                                  # min duty first
        target = float(math.ceil(max(30.0, float(min_duty) + 2.0)))
    else:
        target = float(profile.duty)
    have = M.coast_row_at(M.get(data, "motor.speed_table") or [], target)
    if have is not None and have.get("speed_mps") and abs(have["duty_pct"] - target) < 1e-9:
        return []
    return [min(target, DUTY_HARD_MAX)]


def resolve(data: dict, name: str = DEFAULT_PROFILE, base_fusion=None, base_hw=None) -> Resolved:
    from racing.field.supervisor import SupervisorParams
    from racing.fusion.params import FusionParams, HardwareParams
    if name not in PROFILES:
        raise KeyError(f"unknown profile {name!r}; choose one of {', '.join(PROFILES)}")
    prof = PROFILES[name]
    res = Resolved(prof)
    target = name.startswith("target-")
    res.speed_table = M.get(data, "motor.speed_table") or []
    if data.get("target_pilot"):
        res.notes.append("PILOT: speed/coast rows are post-repair estimates, not measurements")
    fusion = base_fusion or FusionParams()
    hw = base_hw or HardwareParams()

    # ---- steering ------------------------------------------------------------
    smap = M.steering_map(data, prof.steer_limit)
    res.steering_map = smap
    max_steer = smap.max_steering_rad()
    prov = smap.limit_provenance()
    if max_steer is None:
        res.blockers.append(f"steering at Car.steer +/-{prof.steer_limit:g}: {prov} - drive the circle tests "
                            f"(experiment step 'circle') first; estimate "
                            f"{smap.max_steering_rad(allow_extrapolated=True)} rad is not used")
    for side in ("left", "right"):
        cmd = -prof.steer_limit if side == "left" else prof.steer_limit
        if smap.servo.clipped(cmd):
            res.notes.append(f"{side}: Car.steer {cmd:+g} asks servo {smap.servo.requested(cmd):g} deg, "
                             f"SERVO_LIMIT gives {smap.servo.applied(cmd):g} deg (effective "
                             f"{smap.servo.effective_steer(cmd):+.3f})")

    # ---- duty cap ----------------------------------------------------------------
    min_duty = M.get(data, "motor.min_moving_duty_pct")
    cap = slow_duty(data) if prof.duty == "slow" else float(prof.duty)
    if min_duty is None:
        res.blockers.append("motor.min_moving_duty_pct not measured (experiment step 'min-duty')")
    if cap is None:
        res.blockers.append("no measured coast/speed at a duty >= max(30, min moving + 2) (step 'speed')")
    else:
        cap = min(cap, 100.0) if target else min(cap, DUTY_HARD_MAX, hw.max_duty)
        if min_duty is not None and min_duty > cap:
            res.blockers.append(f"minimum moving duty {min_duty} % is above the profile cap {cap:g} %: the car "
                                "could not move within the limit, so it does not start")
    res.duty_cap = cap
    if target:
        from racing.field.target_race import DutyCurve
        try:
            DutyCurve(res.speed_table, cap)
        except (ValueError, TypeError, KeyError) as error:
            res.blockers.append(str(error) + "; use target_probe record after measuring")

    # ---- stop distance at the cap (the same duty) -------------------------------
    stop_needed = None
    if cap is not None:
        stop_needed, why = M.stop_distance_needed(data, cap)
        if stop_needed is None:
            res.blockers.append(f"stop distance at {cap:g} % unknown: {why}")
        else:
            res.notes.append(f"stop distance at {cap:g} %: {stop_needed} m ({why})")
    res.stop_needed_m = stop_needed

    # ---- B parameters with the measured values ----------------------------------
    overrides, notes = M.fusion_overrides(data, prof.steer_limit)
    # fusion_overrides judges front_stop_m at B's highest duty; the profile does it at its own cap below.
    res.notes += [n for n in notes if not n.startswith("speed.front_stop_m")]
    for group in ("vehicle", "ultrasonic", "track"):
        if overrides.get(group):
            setattr(fusion, group, replace(getattr(fusion, group), **overrides[group]))
    if max_steer is not None:
        fusion.vehicle = replace(fusion.vehicle, max_steering_rad=max_steer)
    front_stop = max(fusion.speed.front_stop_m, stop_needed or 0.0)
    if front_stop != fusion.speed.front_stop_m:
        res.notes.append(f"speed.front_stop_m {fusion.speed.front_stop_m} -> {front_stop} (measured, only grows)")
        fusion.speed = replace(fusion.speed, front_stop_m=front_stop)
    if target and stop_needed is not None:
        # High-cap front clearance is conservative across all speed modes.
        row = M.coast_row_at(res.speed_table, cap)
        if row and row.get("speed_mps"):
            delay = (M.get(data, "ultrasonic.cycle_period_s") or 0.) + (M.get(data, "ultrasonic.read_ms_p95") or 0.) / 1000.
            front_stop = max(front_stop, 1.25 * (row["coast_stop_m"] + row["speed_mps"] * delay) + .05)
            fusion.speed = replace(fusion.speed, front_stop_m=front_stop,
                                   front_slow_m=max(fusion.speed.front_slow_m, front_stop+.15))
            if fusion.speed.front_slow_m >= fusion.ultrasonic.max_range_m:
                res.blockers.append("high-cap stopping/slow distance exceeds reliable front range")
    if front_stop >= fusion.speed.front_slow_m:
        res.blockers.append(f"stop distance {front_stop} m >= front_slow_m {fusion.speed.front_slow_m} m: "
                            "too fast for B's speed logic, use a lower duty profile")
    if front_stop >= fusion.corner.front_turn_m:
        res.warnings.append(f"stop distance {front_stop} m >= corner.front_turn_m {fusion.corner.front_turn_m} m: "
                            "ultrasonic-only corners will end in FRONT_STOP before turning")
    hw_changes = {"steer_at_max": prof.steer_limit}
    if cap is not None:
        hw_changes["max_duty"] = cap
    if min_duty is not None:
        hw_changes["min_moving_duty"] = float(min_duty)
    if cap is not None and min_duty is not None and min_duty > cap:
        hw_changes.pop("min_moving_duty")             # blocked anyway; keep HardwareParams valid
    hw = replace(hw, **hw_changes)
    sp = fusion.speed
    above = [k for k in ("straight_pwm", "corner_pwm", "fallback_pwm", "blind_front_pwm", "creep_pwm")
             if cap is not None and getattr(sp, k) * hw.duty_per_command > cap + 1e-9]
    if above:
        res.notes.append(f"B speed commands above the {cap:g} % cap are limited by max_duty: {', '.join(above)}")
    below = [k for k in ("corner_pwm", "fallback_pwm", "blind_front_pwm", "creep_pwm")
             if min_duty is not None and 0 < getattr(sp, k) * hw.duty_per_command < float(min_duty)]
    if below:
        res.warnings.append(f"B commands below the minimum moving duty are raised to {min_duty} % (no real "
                            f"slow-down): {', '.join(below)}")
    issues = fusion.problems() + hw.problems(require_front=True)
    res.blockers += [f"params: {i}" for i in issues]
    res.fusion, res.hw = fusion, hw

    # ---- supervisor ------------------------------------------------------------
    speed_row = M.coast_row_at(M.get(data, "motor.speed_table") or [], cap) if cap is not None else None
    # ultrasonic.max_range_m = longest distance with a stable echo, MEASURED (step 'sonar-range').
    # fusion_overrides also sets it as the reader's range, so a TIMEOUT means "beyond it".
    reliable = M.get(data, "ultrasonic.max_range_m")
    if reliable is None:
        res.warnings.append("front reliable range not measured: a front TIMEOUT counts as UNKNOWN, so the car "
                            "stops on straights longer than the last front reading allows (step 'sonar-range')")
    elif reliable > fusion.ultrasonic.max_range_m + 1e-9:
        res.notes.append(f"reliable range {reliable} m capped at the reader's max_range {fusion.ultrasonic.max_range_m} m")
        reliable = fusion.ultrasonic.max_range_m
    if speed_row is not None and speed_row.get("speed_mps") and stop_needed is not None:
        res.supervisor = SupervisorParams(front_stop_m=front_stop,
                                          v_max_mps=round(speed_row["speed_mps"] * SPEED_MARGIN, 4),
                                          front_reliable_range_m=reliable)
        res.blockers += [f"supervisor: {i}" for i in res.supervisor.problems()]
    elif not any("stop distance" in b for b in res.blockers):
        res.blockers.append("speed at the duty cap not measured (needed for the supervisor's dead reckoning)")
    return res


def availability(data: dict) -> Dict[str, Resolved]:
    return {name: resolve(data, name) for name in PROFILES}


def param_diff(fusion, hw) -> Dict[str, dict]:
    """Values that differ from B's defaults in params.py (logged as 'before -> after')."""
    from racing.fusion.params import FusionParams, HardwareParams
    out = {}
    base_f, base_h = asdict(FusionParams()), asdict(HardwareParams())
    for group, values in asdict(fusion).items():
        for key, value in values.items():
            if base_f[group][key] != value:
                out[f"fusion.{group}.{key}"] = {"b_default": base_f[group][key], "run": value}
    for key, value in asdict(hw).items():
        if base_h[key] != value:
            out[f"hardware.{key}"] = {"b_default": base_h[key], "run": value}
    return out
