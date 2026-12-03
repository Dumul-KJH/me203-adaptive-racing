"""One measurement file -> A2 config, fusion parameters and simulator suite.

    python3 -m racing.field.measurements check  config/field_measurements.json
    python3 -m racing.field.measurements export config/field_measurements.json --out logs/field/export

``check`` lists missing values, derived (unverified) values, open safety
checks and warnings. ``export`` writes, into a NEW folder:
    a2_controller.json      racing.control ControllerConfig (always offline-only)
    fusion_overrides.json   values to set in racing/fusion/params.py (B reviews/commits)
    simulation_suite.json   synthetic suite with the measured plant (measured-offline)
    export_report.md        what was taken from where, what is still synthetic

Rules: never invent a value. A missing value either blocks the export of the
file that needs it or (only with --allow-synthetic) keeps the synthetic value
and says so. Safety distances may only grow, never shrink.
"""
import argparse
import json
import math
import tempfile
from dataclasses import replace
from pathlib import Path
from typing import Dict, List, Optional, Tuple

ROOT = Path(__file__).resolve().parents[2]
A2_BASE = ROOT / "tests" / "fixtures" / "a2_simulation.json"
SIM_BASE = ROOT / "racing" / "simulation" / "synthetic_suite.json"
CHECKS = ("steering_direction_verified", "motor_direction_verified", "min_moving_duty_measured",
          "stop_distance_measured", "sensor_wiring_verified", "safety_stop_verified")
STOP_MARGIN_M = 0.05     # added to the measured coast distance; [TUNE], never subtracted


def load(path) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("schema") != "me203-field-measurements/1":
        raise ValueError("not a me203-field-measurements/1 file")
    return data


def get(data: dict, dotted: str):
    value = data
    for key in dotted.split("."):
        if not isinstance(value, dict) or key not in value:
            return None
        value = value[key]
    return value


# ---------------------------------------------------------------------------
# Derived values
# ---------------------------------------------------------------------------

def wheel_angle(radius_m: float, wheelbase_m: float) -> float:
    """Kinematic bicycle: front wheel angle for a rear-axle circle of radius R."""
    return math.atan(wheelbase_m / radius_m)


def car_steer_for(data: dict, servo_deg: float) -> float:
    """Car.steer value for a servo angle (Car.steer: angle = centre + dir * range * steer)."""
    centre = get(data, "steering.servo_center_deg")
    direction = get(data, "steering.steer_dir")
    span = get(data, "steering.steer_range_deg")
    return (servo_deg - centre) / (direction * span)


def racing_steer_limit() -> float:
    """B's HardwareParams.steer_at_max (1.0 since 12/03; 0.8 before)."""
    from racing.fusion.params import HardwareParams
    return HardwareParams().steer_at_max


def servo_mapping(data: dict):
    """ServoMapping of this file (centre / range / direction) with B's SERVO_LIMIT."""
    from racing.field.steering_map import ServoMapping, line_servo_mapping
    code = line_servo_mapping()
    return ServoMapping(float(get(data, "steering.servo_center_deg")), float(get(data, "steering.steer_range_deg")),
                        int(get(data, "steering.steer_dir")), code.limit_deg)


def circle_test_angles(data: dict, magnitudes=(0.8, 0.4, 1.0)) -> Dict[str, dict]:
    """Requested / applied servo angle for Car.steer -/+m with this file's mapping (SERVO_LIMIT clipping)."""
    servo = servo_mapping(data)
    out = {}
    for m in magnitudes:
        for s in (-m, m):
            out[f"{s:+.2f}"] = {"requested": round(servo.requested(s), 3), "applied": round(servo.applied(s), 3)}
    return out


def measured_steer_limit(data: dict) -> Optional[float]:
    """Largest |Car.steer| with a usable circle on BOTH sides (None if none)."""
    sides = {"left": set(), "right": set()}
    for t in get(data, "steering.circle_tests") or []:
        if not t.get("rear_axle_radius_m") or t.get("observed_turn") not in sides:
            continue
        cmd = t.get("car_steer_cmd")
        cmd = car_steer_for(data, t["servo_deg"]) if cmd is None else cmd
        if t["observed_turn"] == ("right" if cmd > 0 else "left"):
            sides[t["observed_turn"]].add(round(abs(cmd), 4))
    both = sides["left"] & sides["right"]
    return max(both) if both else None


def steering_map(data: dict, steer_limit: Optional[float] = None):
    """SteeringMap from the circle tests; steer_limit defaults to the measured limit."""
    from racing.field.steering_map import map_from_circle_tests
    limit = steer_limit if steer_limit is not None else (measured_steer_limit(data) or racing_steer_limit())
    return map_from_circle_tests(get(data, "steering.circle_tests") or [], get(data, "vehicle.wheelbase_m"),
                                 servo_mapping(data), limit)


def steering_summary(data: dict, steer_limit: Optional[float] = None) -> dict:
    """Circle tests, per-side map and the steering limit at |Car.steer| = steer_limit.

    ``max_steering_rad`` is the weaker side at the limit and only if both sides
    are MEASURED or INTERPOLATED there (never extrapolated). Default limit: the
    largest |Car.steer| measured on both sides (12/03: 0.8).
    """
    wb = get(data, "vehicle.wheelbase_m")
    servo = servo_mapping(data)
    tests = []
    for t in get(data, "steering.circle_tests") or []:
        r = t.get("rear_axle_radius_m")
        steer = car_steer_for(data, t["servo_deg"])
        tests.append({**t, "car_steer": round(steer, 4),
                      "expected_turn": "right" if steer > 0 else "left",
                      "servo_applied_deg": servo.applied(steer), "servo_clipped": servo.clipped(steer),
                      "wheel_angle_rad": wheel_angle(r, wb) if (r and wb) else None})
    smap = steering_map(data, steer_limit)
    max_steer = smap.max_steering_rad()
    linearity = None
    half = [t for t in tests if t["wheel_angle_rad"] is not None
            and abs(abs(t["car_steer"]) - smap.steer_limit / 2) < 1e-6]
    if max_steer and half:
        # Wheel angle at half the limit relative to the limit; 0.5 means proportional.
        linearity = sum(t["wheel_angle_rad"] for t in half) / len(half) / max_steer
    return {"tests": tests, "max_steering_rad": max_steer, "half_to_full_ratio": linearity,
            "limit": smap.steer_limit, "limit_provenance": smap.limit_provenance(),
            "max_steering_rad_estimate": smap.max_steering_rad(allow_extrapolated=True),
            "measured_limit": measured_steer_limit(data), "map": smap.describe()}


def speed_fit(table: List[dict]) -> Optional[Tuple[float, float]]:
    """Least squares v = k * (duty/100 - deadzone). Returns (k m/s per unit, deadzone) or None."""
    pts = [(row["duty_pct"] / 100.0, row["speed_mps"]) for row in table
           if row.get("speed_mps") is not None and row.get("duty_pct") is not None]
    if len({u for u, _ in pts}) < 2:
        return None
    n = len(pts)
    mu = sum(u for u, _ in pts) / n
    mv = sum(v for _, v in pts) / n
    sxx = sum((u - mu) ** 2 for u, _ in pts)
    k = sum((u - mu) * (v - mv) for u, v in pts) / sxx
    if k <= 0:
        return None
    deadzone = mu - mv / k
    if not 0 <= deadzone < 1:
        return None
    return k, deadzone


def coast_row_at(table: List[dict], duty_pct: float) -> Optional[dict]:
    """Measured row (coast distance and speed) at this duty, else the next FASTER measured duty.

    Returns None when nothing at or above the duty was measured: a slower row
    would underestimate the stop distance.
    """
    rows = sorted((r for r in table if r.get("coast_stop_m") is not None and r.get("duty_pct") is not None),
                  key=lambda r: r["duty_pct"])
    for row in rows:
        if row["duty_pct"] >= duty_pct - 1e-9:
            return row
    return None


def coast_stop_at(table: List[dict], duty_pct: float) -> Optional[float]:
    row = coast_row_at(table, duty_pct)
    return None if row is None else row["coast_stop_m"]


def stop_distance_needed(data: dict, duty_pct: float) -> Tuple[Optional[float], str]:
    """Front clearance needed at a duty: coast + travel until the next front reading + margin.

    The front sensor is read once per cycle (run_course reads one sensor per
    step), so the car may travel speed x (cycle + read time) before it sees the
    wall at the stop distance. None when any of these is not measured.
    """
    row = coast_row_at(get(data, "motor.speed_table") or [], duty_pct)
    cycle = get(data, "ultrasonic.cycle_period_s")
    read_ms = get(data, "ultrasonic.read_ms_p95") or 0.0
    if row is None:
        return None, f"no coast distance measured at >= {duty_pct:.0f} %"
    if row.get("speed_mps") is None or cycle is None:
        return None, "speed at that duty or ultrasonic.cycle_period_s not measured"
    delay = cycle + read_ms / 1000.0
    needed = row["coast_stop_m"] + row["speed_mps"] * delay + STOP_MARGIN_M
    return round(needed, 3), (f"coast {row['coast_stop_m']} m at {row['duty_pct']} % + {row['speed_mps']} m/s x "
                              f"{delay:.3f} s sensor delay + {STOP_MARGIN_M} m margin")


def fusion_max_duty(data: dict) -> float:
    """Highest duty run_course.to_car_command can apply with B's speed params and the measured minimum."""
    from racing.fusion.params import FusionParams, HardwareParams
    sp, hw = FusionParams().speed, HardwareParams()
    commanded = max(sp.straight_pwm, sp.corner_pwm, sp.fallback_pwm, sp.blind_front_pwm, sp.creep_pwm)
    duty = commanded * hw.duty_per_command
    min_duty = get(data, "motor.min_moving_duty_pct")
    if min_duty is not None:
        duty = max(duty, min_duty)
    return min(duty, hw.max_duty)


LINE_FILE = ROOT / "racing" / "course" / "line_tracing_low_mount.py"


STEERING_NAMES = ("STEER_DIR", "SERVO_CENTER", "STEER_RANGE")
CAMERA_NAMES = ("CAMERA_X_CM", "CAMERA_HEIGHT_CM", "CAMERA_TILT_DEG", "CAMERA_VFOV_DEG", "LENS_TO_REAR_AXLE_CM")


def line_constants(path: Path = LINE_FILE, names=STEERING_NAMES) -> dict:
    """Constants as written in B's line code (parsed, not imported: no cv2 needed)."""
    import ast
    wanted = set(names)
    found = {}
    try:
        tree = ast.parse(Path(path).read_text())
    except (OSError, SyntaxError):
        return found
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            name = node.targets[0].id
            if name in wanted:
                try:
                    found[name] = ast.literal_eval(node.value)
                except ValueError:
                    pass
    return found


# ---------------------------------------------------------------------------
# Camera: line code (cm, x to the RIGHT) vs racing PerceptionParams (m, y to the LEFT)
# ---------------------------------------------------------------------------

LENS_Y_TOL_M = 0.002     # 2 mm: lens_y_m must match the line code's CAMERA_X_CM (sign flipped)
LENS_X_TOL_M = 0.005
GEOMETRY_TOL = {"height_m": 0.003, "tilt_deg": 1.0, "vfov_deg": 1.0}


def lens_y_from_line_x_cm(camera_x_cm: float) -> float:
    """Line GroundView offset (cm, + = right of the centreline) -> racing lens_y_m (m, + = left)."""
    return -camera_x_cm / 100.0


def camera_check(data: dict, line_values: Optional[dict] = None) -> dict:
    """Compare the racing camera values with B's line code. Issues block --camera-params only.

    The line code (racing/course/line_tracing_low_mount.py) measures the lens
    offset with x positive to the RIGHT (CAMERA_X_CM); racing PerceptionParams
    and racing/interfaces.py use y positive to the LEFT. The same lens therefore
    has opposite signs: CAMERA_X_CM = -0.75 (7.5 mm left) <-> lens_y_m = +0.0075.
    """
    line = line_constants(names=CAMERA_NAMES) if line_values is None else line_values
    cam = data.get("camera", {})
    issues = []
    expected_y = lens_y_from_line_x_cm(line["CAMERA_X_CM"]) if "CAMERA_X_CM" in line else None
    expected_x = line["LENS_TO_REAR_AXLE_CM"] / 100 if "LENS_TO_REAR_AXLE_CM" in line else None
    lens_y, lens_x = cam.get("lens_y_m"), cam.get("lens_x_m")
    if lens_y is None:
        issues.append("camera.lens_y_m is not confirmed (left/right offset of the lens; + = LEFT in racing)")
    elif expected_y is not None and abs(lens_y - expected_y) > LENS_Y_TOL_M:
        issues.append(f"camera.lens_y_m {lens_y:+.4f} m (+ = left) does not match line CAMERA_X_CM "
                      f"{line['CAMERA_X_CM']:+g} cm (+ = right) -> expected {expected_y:+.4f} m; "
                      "check the sign, or B updates CAMERA_X_CM after measuring")
    if lens_x is None:
        issues.append("camera.lens_x_m is not set (lens forward of the rear axle)")
    elif expected_x is not None and abs(lens_x - expected_x) > LENS_X_TOL_M:
        issues.append(f"camera.lens_x_m {lens_x} m differs from line LENS_TO_REAR_AXLE_CM {expected_x * 100:g} cm")
    for key, name, scale in (("height_m", "CAMERA_HEIGHT_CM", 0.01), ("tilt_deg", "CAMERA_TILT_DEG", 1.0),
                             ("vfov_deg", "CAMERA_VFOV_DEG", 1.0)):
        if cam.get(key) is not None and name in line and abs(cam[key] - line[name] * scale) > GEOMETRY_TOL[key]:
            issues.append(f"camera.{key} {cam[key]} differs from line {name} {line[name]}")
    return {"issues": issues, "line": line, "expected_lens_y_m": expected_y, "expected_lens_x_m": expected_x}


# ---------------------------------------------------------------------------
# Check
# ---------------------------------------------------------------------------

REQUIRED = ("vehicle.wheelbase_m", "vehicle.max_width_m", "vehicle.bumper_length_m",
            "vehicle.rear_axle_to_front_bumper_m", "motor.min_moving_duty_pct",
            "ultrasonic.max_range_m", "ultrasonic.cycle_period_s", "camera.lens_x_m")


def check(data: dict, steer_limit: Optional[float] = None) -> dict:
    missing = [k for k in REQUIRED if get(data, k) is None]
    steering = steering_summary(data, steer_limit)
    if steering["max_steering_rad"] is None:
        lim = steering["limit"]
        missing.append(f"steering.circle_tests (left and right at Car.steer +/-{lim:g}: "
                       f"{steering['limit_provenance']}; servo {circle_test_angles(data, (lim,))})")
    table = get(data, "motor.speed_table") or []
    if speed_fit(table) is None:
        missing.append("motor.speed_table (speed at >= 2 duties)")
    if not any(r.get("coast_stop_m") is not None for r in table):
        missing.append("motor.speed_table coast_stop_m")
    sources = data.get("sources", {})
    unverified = sorted(k for k, v in sources.items() if "VERIFY" in v or "derived" in v or "estimate" in v
                        or "not verified" in v)
    # Only the JSON value true counts as checked ("false", "no", 1 ... do not).
    open_checks = [k for k in CHECKS if get(data, "checks." + k) is not True]
    warnings, blocking = [], []
    v = data.get("vehicle", {})
    if v.get("bumper_length_m") and v.get("body_length_m") and v["bumper_length_m"] < v["body_length_m"]:
        warnings.append("bumper_length_m is shorter than body_length_m")
    if v.get("rear_axle_to_front_bumper_m") and v.get("rear_axle_to_rear_bumper_m") and v.get("bumper_length_m"):
        total = v["rear_axle_to_front_bumper_m"] + v["rear_axle_to_rear_bumper_m"]
        if abs(total - v["bumper_length_m"]) > 0.01:
            warnings.append(f"front {v['rear_axle_to_front_bumper_m']} + rear {v['rear_axle_to_rear_bumper_m']} "
                            f"!= bumper_length_m {v['bumper_length_m']} (check which points were measured)")
    if v.get("wheelbase_m") and v.get("rear_axle_to_front_bumper_m") and v["wheelbase_m"] > v["rear_axle_to_front_bumper_m"]:
        warnings.append("wheelbase longer than rear axle -> front bumper")
    tests = steering["tests"]
    for t in tests:
        # Convention of the line and racing code: Car.steer > 0 turns right. Report, never fix.
        if t.get("observed_turn") and t["observed_turn"] != t["expected_turn"]:
            blocking.append(f"servo {t['servo_deg']} (Car.steer {t['car_steer']:+.2f}): observed "
                            f"{t['observed_turn']}, convention expects {t['expected_turn']}; "
                            "fix STEER_DIR in line_tracing_low_mount.py and measure again")
    for t in tests:
        cmd = t.get("car_steer_cmd")
        if cmd is not None and abs(cmd - t["car_steer"]) > 1e-6:
            blocking.append(f"circle test servo {t['servo_deg']} is Car.steer {t['car_steer']:+.3f} with this "
                            f"mapping, not car_steer_cmd {cmd:+g}: update servo_deg after a SERVO_CENTER change "
                            "(steering_circle --dry prints the angles)")
    code = line_constants()
    for key, name in (("steering.steer_dir", "STEER_DIR"), ("steering.servo_center_deg", "SERVO_CENTER"),
                      ("steering.steer_range_deg", "STEER_RANGE")):
        if name in code and get(data, key) != code[name]:
            blocking.append(f"{key} = {get(data, key)} but line_tracing_low_mount.{name} = {code[name]}: "
                            "the measurements were taken with a different servo mapping")
    for row in table:
        for key in ("coast_stop_m", "speed_mps"):
            if row.get(key) is not None and not row[key] > 0:
                blocking.append(f"speed_table duty {row.get('duty_pct')}: {key} {row[key]} must be positive")
    if steering["half_to_full_ratio"] is not None and not 0.35 <= steering["half_to_full_ratio"] <= 0.65:
        warnings.append(f"wheel angle at steer 0.4 is {steering['half_to_full_ratio']:.2f} of steer 0.8; "
                        "servo->wheel mapping is not proportional (to_car_command assumes it is)")
    min_duty = get(data, "motor.min_moving_duty_pct")
    for row in table:
        if min_duty is not None and row.get("duty_pct") is not None and row["duty_pct"] < min_duty:
            warnings.append(f"speed_table duty {row['duty_pct']} is below min_moving_duty_pct {min_duty}")
    return {"missing": missing, "unverified": unverified, "open_checks": open_checks, "warnings": warnings,
            "blocking": blocking, "steering": steering, "speed_fit": speed_fit(table),
            "camera": camera_check(data)}


def drive_allowed(data: dict, steer_limit: Optional[float] = None) -> Tuple[bool, List[str]]:
    """All six on-car checks must be ticked by the team before a recorded driving run.

    ``steer_limit`` is the |Car.steer| the run will use; its wheel angle must be
    measured (or interpolated) on both sides, never extrapolated.
    """
    report = check(data, steer_limit)
    reasons = [f"checks.{k} is not true" for k in report["open_checks"]]
    if report["steering"]["max_steering_rad"] is None:
        reasons.append(f"max steering angle at Car.steer +/-{report['steering']['limit']:g} not measured on both "
                       f"sides ({report['steering']['limit_provenance']}; steering_circle)")
    if get(data, "motor.min_moving_duty_pct") is None:
        reasons.append("motor.min_moving_duty_pct not measured")
    duty = fusion_max_duty(data)
    needed, why = stop_distance_needed(data, duty)
    if needed is None:
        reasons.append(f"stop distance at the highest applicable duty {duty:.0f} % unknown: {why}")
    reasons += report["blocking"]
    return (not reasons), reasons


# ---------------------------------------------------------------------------
# Exports
# ---------------------------------------------------------------------------

def export_a2(data: dict, allow_synthetic: bool) -> Tuple[Optional[dict], List[str]]:
    from racing.control.config import ControllerConfig
    base = json.loads(A2_BASE.read_text())
    notes, missing = [], []
    steering = steering_summary(data)
    us = data.get("ultrasonic", {})
    mapping = {
        "wheelbase_m": get(data, "vehicle.wheelbase_m"),
        "width_m": get(data, "vehicle.max_width_m"),
        "length_m": get(data, "vehicle.bumper_length_m"),
        "front_overhang_m": get(data, "vehicle.rear_axle_to_front_bumper_m"),
        "left_sensor_y_m": get(us, "left.y_m"),
        "right_sensor_y_m": get(us, "right.y_m"),
        "front_sensor_x_m": get(us, "front.x_m"),
        "max_steering_rad": steering["max_steering_rad"],
    }
    out = dict(base)
    for key, value in mapping.items():
        if value is None:
            missing.append(key)
            notes.append(f"{key}: not measured, synthetic {base[key]} kept" if allow_synthetic
                         else f"{key}: not measured")
        else:
            out[key] = value
            notes.append(f"{key} = {value} (field measurement)")
    if missing and not allow_synthetic:
        return None, notes
    a2_duty = out["max_pwm"] * 100          # A2 may command up to max_pwm
    needed, why = stop_distance_needed(data, a2_duty)
    if needed is not None:
        if needed > out["front_stop_m"]:
            out["front_stop_m"] = needed
            out["front_slow_m"] = max(out["front_slow_m"], round(needed + 0.15, 3))
            out["wall_front_clear_m"] = max(out["wall_front_clear_m"], out["front_slow_m"])
            notes.append(f"front_stop_m raised to {needed} m: {why}")
    else:
        notes.append(f"front_stop_m {out['front_stop_m']} is synthetic: {why}")
    max_range = get(data, "ultrasonic.max_range_m")
    if max_range is not None:
        notes.append(f"front ultrasonic max range {max_range} m: A2 stops on a front TIMEOUT (policy kept until "
                     "measured), so it can not start where the wall ahead is farther than this")
    min_duty = get(data, "motor.min_moving_duty_pct")
    if min_duty is not None and out["cautious_pwm"] * 100 < min_duty:
        notes.append(f"WARNING cautious_pwm {out['cautious_pwm']} = {out['cautious_pwm'] * 100:.0f} % is below the "
                     f"measured minimum moving duty {min_duty} % (A2 PWM policy is still synthetic)")
    period = get(data, "ultrasonic.cycle_period_s")
    if period is not None:
        # run_course reads left, front, right one after another: left/right are ~2/3 cycle apart.
        if out["max_pair_skew_s"] < period * 2 / 3:
            notes.append(f"WARNING max_pair_skew_s {out['max_pair_skew_s']} s < left/right spacing "
                         f"~{period * 2 / 3:.3f} s of the sequential read order: A2 would stop on "
                         "side_timestamp_skew almost every step (tuning decision, not changed)")
        for key in ("left_max_age_s", "front_max_age_s", "right_max_age_s"):
            if out[key] < 1.5 * period:
                notes.append(f"WARNING {key} {out[key]} s < 1.5 x measured cycle {period} s: "
                             "A2 would treat most samples as stale (tuning decision, not changed)")
    sources = data.get("sources", {})
    used = ("vehicle.wheelbase_m", "vehicle.max_width_m", "vehicle.bumper_length_m",
            "vehicle.rear_axle_to_front_bumper_m", "ultrasonic.left", "ultrasonic.right", "ultrasonic.front")
    derived = [k for k in used if any(w in sources.get(k, "") for w in ("derived", "VERIFY", "estimate"))]
    if derived:
        notes.append("provenance 'simulation': derived / unverified geometry " + ", ".join(derived))
    out["provenance"] = "simulation" if (missing or derived) else "measured"
    ControllerConfig(**out)        # validation; hardware stays disabled regardless of provenance
    notes.append("A2 gains, thresholds and PWM policy are the synthetic fixture values; "
                 "RacingController(execution='offline') still refuses hardware.")
    return out, notes


def fusion_overrides(data: dict, steer_limit: Optional[float] = None) -> Tuple[Dict[str, dict], List[str]]:
    """Values for FusionParams / HardwareParams / PerceptionParams (None entries are left unchanged).

    max_steering_rad and HardwareParams.steer_at_max are set TOGETHER (the
    wheel angle measured at that |Car.steer|): B's default since 12/03 is
    steer_at_max 1.0 with an extrapolated 0.40 rad, so overriding only the
    angle would map 0.318 rad onto servo 139 -> 135 deg.
    """
    from racing.fusion.params import FusionParams, HardwareParams
    steering = steering_summary(data, steer_limit)
    us, cam, v = data.get("ultrasonic", {}), data.get("camera", {}), data.get("vehicle", {})
    notes = []
    body_front = v.get("rear_axle_to_body_front_m")
    front_x = get(us, "front.x_m")
    side_x = get(us, "left.x_m")
    groups = {
        "vehicle": {"wheelbase_m": v.get("wheelbase_m"), "max_steering_rad": steering["max_steering_rad"],
                    "length_m": v.get("body_length_m"), "width_m": v.get("body_width_m")},
        "ultrasonic": {"side_sensor_offset_m": get(us, "left.y_m"), "max_range_m": us.get("max_range_m"),
                       "side_sensor_behind_front_m": (round(body_front - side_x, 4)
                                                      if body_front is not None and side_x is not None else None),
                       "front_sensor_ahead_of_front_m": (round(front_x - body_front, 4)
                                                         if body_front is not None and front_x is not None else None)},
        "track": {k: get(data, "track." + k) for k in ("width_m", "width_min_m", "width_max_m")},
        "hardware": {"min_moving_duty": get(data, "motor.min_moving_duty_pct"),
                     "min_range_m": us.get("min_range_m"),
                     "steer_at_max": steering["limit"] if steering["max_steering_rad"] is not None else None},
        "perception": {"lens_x_m": cam.get("lens_x_m"), "lens_y_m": cam.get("lens_y_m"),
                       "height_m": cam.get("height_m"),
                       "tilt_rad": math.radians(cam["tilt_deg"]) if cam.get("tilt_deg") is not None else None,
                       "vfov_rad": math.radians(cam["vfov_deg"]) if cam.get("vfov_deg") is not None else None,
                       "front_sensor_ahead_of_lens_m": (round(front_x - cam["lens_x_m"], 4)
                                                        if front_x is not None and cam.get("lens_x_m") is not None
                                                        else None)},
    }
    if steering["max_steering_rad"] is not None:
        notes.append(f"steering: Car.steer +/-{steering['limit']:g} -> max_steering_rad "
                     f"{steering['max_steering_rad']:.3f} rad ({steering['limit_provenance']}); B default "
                     f"steer_at_max {HardwareParams().steer_at_max:g} / {FusionParams().vehicle.max_steering_rad} rad "
                     "replaced for this run")
    else:
        notes.append(f"steering at +/-{steering['limit']:g} not measured on both sides: B defaults kept "
                     f"(estimate {FusionParams().vehicle.max_steering_rad} rad); driving stays blocked")
    base_stop = FusionParams().speed.front_stop_m
    duty = fusion_max_duty(data)
    needed, why = stop_distance_needed(data, duty)
    groups["speed"] = {"front_stop_m": None}
    if needed is not None and needed > base_stop:
        groups["speed"]["front_stop_m"] = needed
        notes.append(f"speed.front_stop_m {base_stop} -> {needed} at {duty:.0f} %: {why}")
    elif needed is None:
        notes.append(f"speed.front_stop_m unchanged ({base_stop}): {why}; driving stays blocked")
    else:
        notes.append(f"speed.front_stop_m kept at {base_stop} (needed {needed} at {duty:.0f} %: {why})")
    cleaned = {g: {k: val for k, val in items.items() if val is not None} for g, items in groups.items()}
    return cleaned, notes


def apply_fusion(overrides: Dict[str, dict]):
    """Build (FusionParams, HardwareParams, PerceptionParams) with the overrides applied."""
    from racing.fusion.params import FusionParams, HardwareParams, PerceptionParams
    fusion, hw, perception = FusionParams(), HardwareParams(), PerceptionParams()
    for group in ("vehicle", "ultrasonic", "track", "speed"):
        if overrides.get(group):
            setattr(fusion, group, replace(getattr(fusion, group), **overrides[group]))
    if overrides.get("hardware"):
        hw = replace(hw, **overrides["hardware"])
    if overrides.get("perception"):
        perception = replace(perception, **overrides["perception"])
    return fusion, hw, perception


def export_simulation(data: dict, allow_synthetic: bool) -> Tuple[Optional[dict], List[str]]:
    from racing.simulation.config import load_suite
    suite = json.loads(SIM_BASE.read_text())
    env = suite["environment"]
    dt = env["dt_s"]
    plant = env["vehicle"]
    notes, missing = [], []
    steering = steering_summary(data)
    table = get(data, "motor.speed_table") or []
    fit = speed_fit(table)
    accels = [r["accel_mps2"] for r in table if r.get("accel_mps2")]
    decels = [r["speed_mps"] ** 2 / (2 * r["coast_stop_m"]) for r in table
              if (r.get("speed_mps") or 0) > 0 and (r.get("coast_stop_m") or 0) > 0]
    speeds = [r["speed_mps"] for r in table if r.get("speed_mps")]
    values = {
        "wheelbase_m": get(data, "vehicle.wheelbase_m"), "width_m": get(data, "vehicle.max_width_m"),
        "length_m": get(data, "vehicle.bumper_length_m"),
        "front_extent_m": get(data, "vehicle.rear_axle_to_front_bumper_m"),
        "max_steering_rad": steering["max_steering_rad"],
        "speed_per_pwm_mps": fit[0] if fit else None, "pwm_deadzone": fit[1] if fit else None,
        "max_speed_mps": max(speeds) if speeds else None,
        # Conservative: the slowest measured acceleration and the weakest coast deceleration.
        "acceleration_mps2": min(accels) if accels else None,
        "deceleration_mps2": min(decels) if decels else None,
    }
    for key, value in values.items():
        if value is None:
            missing.append(key)
            notes.append(f"vehicle.{key}: not measured, synthetic {plant[key]} kept")
        else:
            plant[key] = round(value, 5)
            notes.append(f"vehicle.{key} = {plant[key]}")
    if values["max_speed_mps"] is not None:
        notes.append("max_speed_mps is the fastest MEASURED speed; faster duties are outside the measured model")
    for name in ("left", "front", "right"):
        mount = get(data, "ultrasonic." + name)
        if mount:
            env["sensors"][name].update(x_m=mount["x_m"], y_m=mount["y_m"], yaw_rad=math.radians(mount["yaw_deg"]))
        max_range = get(data, "ultrasonic.max_range_m")
        if max_range is not None:
            env["sensors"][name]["max_range_m"] = max_range
    period = get(data, "ultrasonic.cycle_period_s")
    if period is not None:
        rounded = max(dt, math.ceil(period / dt - 1e-9) * dt)     # never faster than measured
        for name in ("left", "front", "right"):
            env["sensors"][name]["period_s"] = round(rounded, 6)
        notes.append(f"ultrasonic period {period} s -> {rounded:.3f} s (simulator needs a multiple of dt {dt})")
    else:
        missing.append("ultrasonic.cycle_period_s")
    for key in ("timeout_rate", "invalid_rate"):
        rate = get(data, "ultrasonic." + key)
        if rate is not None:
            notes.append(f"measured {key} {rate} recorded only; scenarios keep their own fault settings")
    if missing and not allow_synthetic:
        return None, notes
    suite["provenance"] = "measured-offline"
    suite["description"] = ("Synthetic scenarios with the field-measured plant. Still synthetic: track shapes, "
                            "fault models" + (", " + ", ".join(missing) if missing else "") + ". Offline only.")
    with tempfile.TemporaryDirectory() as tmp:
        check_path = Path(tmp) / "suite.json"
        check_path.write_text(json.dumps(suite))
        load_suite(check_path)      # same validation as python3 -m racing.simulation --suite
    return suite, notes


def export(path, out: Path, allow_synthetic: bool = False) -> dict:
    data = load(path)
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError("output folder must be new or empty")
    out.mkdir(parents=True, exist_ok=True)
    report = check(data)
    lines = [f"# Field measurement export", "", f"Source: {path}", ""]
    a2, a2_notes = export_a2(data, allow_synthetic)
    if a2 is not None:
        (out / "a2_controller.json").write_text(json.dumps(a2, indent=2) + "\n")
    overrides, fusion_notes = fusion_overrides(data)
    (out / "fusion_overrides.json").write_text(json.dumps(overrides, indent=2) + "\n")
    suite, sim_notes = export_simulation(data, allow_synthetic)
    if suite is not None:
        (out / "simulation_suite.json").write_text(json.dumps(suite, indent=2) + "\n")
    for title, notes, ok in (("A2 controller", a2_notes, a2 is not None),
                             ("Fusion parameters", fusion_notes, True),
                             ("Simulator", sim_notes, suite is not None)):
        lines += [f"## {title}: {'written' if ok else 'NOT written (missing values, use --allow-synthetic)'}", ""]
        lines += [f"- {n}" for n in notes] + [""]
    lines += ["## Open items", ""] + [f"- missing: {m}" for m in report["missing"]]
    lines += [f"- not verified: {u}" for u in report["unverified"]]
    lines += [f"- open check: {c}" for c in report["open_checks"]]
    lines += [f"- BLOCKING: {b}" for b in report["blocking"]]
    lines += [f"- warning: {w}" for w in report["warnings"]]
    lines += [f"- racing camera (--camera-params blocked): {c}" for c in report["camera"]["issues"]]
    (out / "export_report.md").write_text("\n".join(lines) + "\n")
    return {"a2": a2 is not None, "simulation": suite is not None, "report": report}


def _print_check(report: dict) -> None:
    s = report["steering"]
    print("Steering:", "max_steering_rad =", None if s["max_steering_rad"] is None
          else f"{s['max_steering_rad']:.3f} rad ({math.degrees(s['max_steering_rad']):.1f} deg)")
    for t in s["tests"]:
        if t["wheel_angle_rad"] is not None:
            print(f"  servo {t['servo_deg']} -> R {t['rear_axle_radius_m']} m -> "
                  f"{math.degrees(t['wheel_angle_rad']):.1f} deg ({t.get('observed_turn')})")
    cam = report["camera"]
    print("Racing camera (--camera-params):", "OK" if not cam["issues"] else "NOT ready",
          f"(line code: {cam['line']}; expected lens_y_m {cam['expected_lens_y_m']}, + = left)")
    for item in cam["issues"]:
        print("  -", item)
    fit = report["speed_fit"]
    print("Speed fit:", None if fit is None else f"v = {fit[0]:.3f} * (duty/100 - {fit[1]:.3f}) m/s")
    for title, key in (("Missing", "missing"), ("Not verified (derived/estimate)", "unverified"),
                       ("Open safety checks", "open_checks"), ("BLOCKING problems", "blocking"),
                       ("Warnings", "warnings")):
        print(f"{title}: {len(report[key])}")
        for item in report[key]:
            print("  -", item)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Check / export field measurements (offline only)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check")
    c.add_argument("file", type=Path)
    e = sub.add_parser("export")
    e.add_argument("file", type=Path)
    e.add_argument("--out", type=Path, required=True)
    e.add_argument("--allow-synthetic", action="store_true",
                   help="keep synthetic values for missing measurements (marked in the report)")
    args = ap.parse_args(argv)
    if args.cmd == "check":
        report = check(load(args.file))
        _print_check(report)
        ok, reasons = drive_allowed(load(args.file))
        print("Recorded driving runs (racing.field.run_logged):", "ALLOWED" if ok else "BLOCKED")
        for r in reasons:
            print("  -", r)
        return 0
    result = export(args.file, args.out, args.allow_synthetic)
    print(f"A2 config: {'written' if result['a2'] else 'not written'}; simulator suite: "
          f"{'written' if result['simulation'] else 'not written'}; see {args.out / 'export_report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
