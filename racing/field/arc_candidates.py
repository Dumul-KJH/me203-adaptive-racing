"""Offline-only candidate arc evaluator for the field recordings.

Rear axle frame: x forward, y left. Positive steering turns left.
An observed return is a nominal point on the sensor axis, NOT a mapped wall.
Clearance to these points is diagnostic; unobserved space is never certified.
This module is not imported by the actuator or the live race runner.
"""
import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Geometry:
    wheelbase: float
    front: float
    rear: float
    half_width: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in
                   (self.wheelbase, self.front, self.rear, self.half_width)):
            raise ValueError("positive finite vehicle geometry required")


def pose_on_arc(s, curvature):
    if abs(curvature) < 1e-9:
        return s, 0.0, 0.0
    yaw = s * curvature
    return math.sin(yaw) / curvature, (1 - math.cos(yaw)) / curvature, yaw


def point_clearance(point, pose, geometry):
    """Signed distance to conservative rectangular vehicle envelope."""
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    u = math.cos(yaw) * dx + math.sin(yaw) * dy
    v = -math.sin(yaw) * dx + math.cos(yaw) * dy
    a = max(u - geometry.front, -geometry.rear - u)
    b = abs(v) - geometry.half_width
    return math.hypot(max(a, 0), max(b, 0)) + min(max(a, b), 0)


def evaluate(geometry, curvature, observed, reference=(), horizon=0.35, step=0.02):
    """Conservative sampled clearance to observed points only; no safety claim."""
    if not all(math.isfinite(v) for v in (curvature, horizon, step)) or horizon <= 0 or step <= 0:
        raise ValueError("invalid arc")
    observed, reference = tuple(observed), tuple(reference)
    if any(not all(math.isfinite(v) for v in point) for point in observed + reference):
        raise ValueError("nonfinite observation")
    n = math.ceil(horizon / step)
    poses = [pose_on_arc(horizon * i / n, curvature) for i in range(n + 1)]
    # A point on the footprint moves at most (1 + |k| * radius) per metre
    # of rear-axle travel. Subtract half a sampling interval for missed minima.
    radius = math.hypot(max(geometry.front, geometry.rear), geometry.half_width)
    sampling_margin = (1 + abs(curvature) * radius) * horizon / (2 * n)
    clearance = min((point_clearance(p, q, geometry) for p in observed for q in poses),
                    default=None)
    if clearance is not None:
        clearance -= sampling_margin
    target = min(reference, key=lambda p: abs(math.hypot(*p) - horizon), default=None)
    error = math.dist(poses[-1][:2], target) if target is not None else None
    return {"curvature_inv_m": curvature,
            "steering_rad": math.atan(geometry.wheelbase * curvature),
            "observed_clearance_m": clearance, "reference_error_m": error,
            "observations": len(observed), "coverage_verified": False}


def observed_hits(row, mounts, max_age, max_range):
    """Use only fresh OK returns. TIMEOUT and missing are unknown, never free."""
    now = float(row["now_s"])
    points = []
    for name in ("left", "front", "right"):
        if row[name + "_status"] != "ok":
            continue
        try:
            d = float(row[name + "_m"])
            age = now - float(row[name + "_captured_at_s"])
        except (ValueError, TypeError):
            continue
        if not (0 < d <= max_range and 0 <= age <= max_age):
            continue
        mount = mounts[name]
        yaw = math.radians(mount["yaw_deg"])
        points.append((mount["x_m"] + d * math.cos(yaw),
                       mount["y_m"] + d * math.sin(yaw)))
    return tuple(points)


def replay(run_dir, horizon=0.35):
    """Yield candidate diagnostics for each recorded control step, not commands."""
    cfg = json.loads((run_dir / "config.json").read_text())
    m, p = cfg["measurements"], cfg["fusion_params"]
    v = m["vehicle"]
    g = Geometry(v["wheelbase_m"], v["rear_axle_to_front_bumper_m"],
                 v["rear_axle_to_rear_bumper_m"], v["max_width_m"] / 2)
    kmax = math.tan(p["vehicle"]["max_steering_rad"]) / g.wheelbase
    curvatures = [kmax * i / 4 for i in range(-4, 5)]
    with (run_dir / "control.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            hits = observed_hits(row, m["ultrasonic"], p["ultrasonic"]["max_age_s"],
                                 p["ultrasonic"]["max_range_m"])
            ref = json.loads(row["track_centerline"] or "[]") if row["track_valid"] == "1" else []
            ref = tuple(tuple(q) for q in ref if q[0] > 0)
            results = [evaluate(g, k, hits, ref, horizon=horizon) for k in curvatures]
            yield {"t": float(row["t"]), "recorded_steer_rad": float(row["steering_rad"]),
                   "candidates": results}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--horizon", type=float, default=0.35)
    args = ap.parse_args()
    for row in replay(args.run_dir, args.horizon):
        print(json.dumps(row, allow_nan=False))


if __name__ == "__main__":
    main()
