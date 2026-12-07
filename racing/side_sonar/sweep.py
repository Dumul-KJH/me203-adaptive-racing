"""Parameter sweep for the side-sonar simulator (model results, not field results).

Runs every geometry x seed case for each stress condition and prints the failure
count, the mean lap time of the passing cases and the worst clearance.

    PYTHONPATH=. python3 -m racing.side_sonar.sweep
    PYTHONPATH=. python3 -m racing.side_sonar.sweep --corner-duty 80 --s-duty 60 --approach-duty 85 \\
        --stress base fast20 to10
    PYTHONPATH=. python3 -m racing.side_sonar.sweep --tune '{"s_unwind_curvature": null}' --stress base
    PYTHONPATH=. python3 -m racing.side_sonar.sweep --opt timeout_probability=0.05 --stress base

Windows (PowerShell): $env:PYTHONPATH="."; python -m racing.side_sonar.sweep
Standard library only. Uses one process per CPU unless --workers is given.
"""
import argparse
import csv
import json
import os
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

from racing.side_sonar.config import SideSonarConfig
from racing.side_sonar.sim import SimOptions, simulate
from racing.side_sonar.track import CourseGeometry

# (corner_radius_m, s_radius_m, width_m): nominal and 12/04 sketch radii x widths.
GEOMETRIES = tuple((r, rs, w) for r in (0.345, 0.38) for rs in (0.345, 0.39) for w in (0.42, 0.45, 0.48))

# Named SimOptions changes. "base" is the default model (E3 servo, E1 10 ms sonar).
STRESS = {
    "base": {},
    "fast20": {"speed_scale": 1.2},                         # real speed 20 % above the E2 model
    "slow20": {"speed_scale": 0.8},
    "coast2x": {"coast_tau_s": 0.30},                       # duty-0 slowing half as strong
    "coast0.5x": {"coast_tau_s": 0.075},
    "accel2x": {"accel_tau_s": 0.48},                       # slower take-off
    "to10": {"timeout_probability": 0.10},                  # 10 % dropped echoes
    "spike2": {"spike_probability": 0.02},
    "noise1cm": {"noise_std_m": 0.01},
    "ping36": {"ping_period_s": 0.036},                     # old 32 ms ping interval
    "servo300": {"servo_rate_deg_s": 300.0, "steer_lag_s": 0.03},
    "grip2.5": {"lateral_grip_mps2": 2.5},
    "start_off": {"start_lateral_m": 0.06, "start_heading_deg": 8.0},
}


def _tuple_lists(changes):
    return {k: tuple(v) if isinstance(v, list) else v for k, v in changes.items()}


def run_case(job):
    """One simulation. Module-level so that it can be sent to worker processes."""
    tune, opts, geo, seed, laps = job
    cfg = SideSonarConfig()
    cfg = replace(cfg, tuning=replace(cfg.tuning, **tune))
    geometry = CourseGeometry(corner_radius_m=geo[0], s_radius_m=geo[1], width_m=geo[2])
    r = simulate(cfg, geometry, SimOptions(seed=seed, laps=laps, **opts))
    worst = min(r.clearance_by_segment.items(), key=lambda kv: kv[1]) if r.clearance_by_segment else ("", 0.0)
    passed = r.completed_laps >= laps and not r.collided
    # lap_times_s holds the cumulative time at each completed lap (standing start).
    lap = r.lap_times_s[laps - 1] / laps if passed else None
    return {"geometry": geo, "seed": seed, "passed": passed, "lap_s": lap, "stop": r.stop_reason,
            "collided": r.collided, "min_clearance_m": r.min_clearance_m, "worst_segment": worst[0]}


def evaluate(tune, opts, geometries=GEOMETRIES, seeds=(1, 2, 3), laps=1, workers=None):
    jobs = [(tune, opts, g, s, laps) for g in geometries for s in seeds]
    if workers == 1:
        return [run_case(j) for j in jobs]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(run_case, jobs))


def summarize(results):
    ok = [r for r in results if r["passed"]]
    return {"cases": len(results), "failed": len(results) - len(ok),
            "mean_lap_s": round(sum(r["lap_s"] for r in ok) / len(ok), 2) if ok else None,
            "worst_clearance_m": round(min(r["min_clearance_m"] for r in results), 3) if results else None}


def build_tune(args):
    tune = _tuple_lists(json.loads(args.tune)) if args.tune else {}
    for key, value in (("straight_duty", args.straight_duty), ("approach_duty", args.approach_duty)):
        if value is not None:
            tune[key] = value
    if args.corner_duty is not None or args.s_duty is not None:
        base = SideSonarConfig().tuning.corner_duty_by_corner
        corner = base[0] if args.corner_duty is None else args.corner_duty
        s_duty = base[3] if args.s_duty is None else args.s_duty
        tune["corner_duty"] = corner
        tune["corner_duty_by_corner"] = (corner, corner, corner, s_duty, s_duty, corner)
    return tune


def build_opts(args, stress):
    opts = dict(STRESS[stress])
    for item in args.opt:
        key, _, value = item.partition("=")
        opts[key] = json.loads(value)
    return opts


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Side-sonar simulation sweep (model only).")
    ap.add_argument("--stress", nargs="+", default=["base"], choices=sorted(STRESS))
    ap.add_argument("--straight-duty", type=float)
    ap.add_argument("--approach-duty", type=float)
    ap.add_argument("--corner-duty", type=float, help="C1, C2, C3, C6")
    ap.add_argument("--s-duty", type=float, help="C4 and C5")
    ap.add_argument("--tune", help="JSON object of other Tuning fields")
    ap.add_argument("--opt", action="append", default=[], help="extra SimOptions field=value (JSON value)")
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--laps", type=int, default=1)
    ap.add_argument("--workers", type=int, default=None, help="default: one per CPU")
    ap.add_argument("--csv", help="write one row per case to this file")
    args = ap.parse_args(argv)
    if args.laps < 1 or (args.workers is not None and args.workers < 1):
        ap.error("laps and workers must be >= 1")
    if any("=" not in item for item in args.opt):
        ap.error("--opt needs field=value")
    return args


def main(argv=None):
    args = parse_args(argv)
    tune = build_tune(args)
    workers = args.workers or os.cpu_count() or 1
    print(f"tune {json.dumps(tune)}  laps {args.laps}  seeds {args.seeds}  workers {workers}", flush=True)
    rows = []
    for stress in args.stress:
        opts = build_opts(args, stress)
        start = time.monotonic()
        results = evaluate(tune, opts, seeds=tuple(args.seeds), laps=args.laps, workers=workers)
        s = summarize(results)
        fails = [(r["stop"], r["geometry"], r["seed"], r["worst_segment"]) for r in results if not r["passed"]]
        print(f"{stress:10s} fail {s['failed']}/{s['cases']}  lap {s['mean_lap_s']}  "
              f"worst {s['worst_clearance_m']}  ({time.monotonic() - start:.0f} s)  {fails[:3]}", flush=True)
        rows += [dict(r, stress=stress, tune=json.dumps(tune), geometry=list(r["geometry"])) for r in results]
    if args.csv:
        with open(args.csv, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
