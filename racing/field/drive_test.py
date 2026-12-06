"""A1 drive measurements: motor/steering direction, minimum duty, speed, PWM-0 stop distance.

Motor and servo go through line_tracing_low_mount.Car, the front ultrasonic
through fusion.sonar.UltrasonicReader. Every reading and output is recorded
(racing.field.recorder) under logs/field/.

    # 1. Wheels OFF the floor: motor direction, no-load spin, PWM 0 stop
    python3 -m racing.field.drive_test bench --duties 20 25 30 35
    # 2. Wheels OFF the floor: Car.steer sign and centre
    python3 -m racing.field.drive_test steer-check
    # 3. On the floor, flat wall >= 1.5 m ahead: lowest duty that starts the car
    python3 -m racing.field.drive_test min-duty --start 18 --stop 36
    # 4. On the floor, wall >= cut + 1.0 m ahead: constant duty, PWM 0 at --cut-m
    python3 -m racing.field.drive_test run --duty 30 --cut-m 0.8
    # 5. Offline: speed / acceleration / coast distance from recorded runs
    python3 -m racing.field.drive_test analyze logs/field/2026*_run-d30*

Add --pc-fake to rehearse any command on a PC (fake 1-D world, no hardware).
Add --dry to read the sensors without moving the motor or servo.

Safety limits that this tool never lifts: duty 10-40 % (and <= HardwareParams.max_duty),
cut distance >= 0.3 m, start distance >= cut + 0.6 m, a drive time limit, motor
off after 4 bad front readings, motor off in every exit path (finally / Ctrl+C).
Coast distance is measured with PWM 0 (DIR pin unchanged): whether the driver
coasts or brakes is part of what is being measured. No reverse braking here.
"""
import argparse
import json
import math
import statistics
import time
from pathlib import Path
from typing import Callable, List, Optional

from racing.field.hardware import open_hardware, percentile
from racing.field.hooks import RecordingCarProxy, RecordingSonar, servo_duty_fn
from racing.field.recorder import RunRecorder, new_run_dir, read_csv
from racing.interfaces import RangeStatus

DUTY_LIMITS = (10.0, 40.0)
MIN_CUT_M = 0.3
START_MARGIN_M = 0.6
BAD_READINGS_STOP = 4
DEFAULT_BASE = Path("logs/field")


class Abort(Exception):
    pass


def _ask(question: str, pc_fake: bool, input_fn: Callable = input) -> str:
    if pc_fake:
        print(question + " [pc-fake: y]")
        return "y"
    return input_fn(question + " ").strip().lower()


def _front_baseline(sonar, n: int = 10):
    values = []
    for _ in range(n):
        s = sonar.read("front")
        if s.status == RangeStatus.OK:
            values.append(s.distance_m)
    if len(values) < n * 0.8:
        raise Abort(f"front sensor unreliable before start: {len(values)}/{n} OK readings")
    return statistics.median(values)


def _duty_ok(duty: float, hw_params) -> bool:
    return DUTY_LIMITS[0] <= duty <= min(DUTY_LIMITS[1], hw_params.max_duty)


# ---------------------------------------------------------------------------
# Field procedures
# ---------------------------------------------------------------------------

def bench(hw, rec, duties: List[float], hold_s: float, pc_fake: bool, input_fn=input) -> dict:
    car = hw.car
    results = []
    car.steer(0)
    _ask("Lift the drive wheels OFF the floor, then press Enter.", pc_fake, input_fn)
    for duty in duties:
        _ask(f"Next: {duty:.0f} % for {hold_s:.1f} s. Enter to run, Ctrl+C to stop.", pc_fake, input_fn)
        rec.event("bench_drive", {"duty": duty})
        try:
            car.drive(duty)
            hw.sleep(hold_s)
        finally:
            car.drive(0)
        rec.event("bench_zero", {"duty": duty})
        spin = _ask("Did the wheels spin FORWARD (car would move forward)? [y/n/none]", pc_fake, input_fn)
        stop_s = _ask("After PWM 0, roughly how many seconds until the wheels stopped? (number)", pc_fake, input_fn)
        results.append({"duty": duty, "spin_forward": spin, "stop_after_zero_s": stop_s})
        rec.event("bench_answer", results[-1])
    return {"bench": results}


def steer_check(hw, rec, pc_fake: bool, input_fn=input, limit: float = 0.8) -> dict:
    """Wheels lifted: centre, sign at +/-0.5 and binding at +/-limit (servo requested -> applied shown)."""
    from racing.field.steering_map import line_servo_mapping
    servo = line_servo_mapping()
    car = hw.car
    answers = {}
    _ask("Lift the front wheels OFF the floor (or make sure they can turn freely). Enter.", pc_fake, input_fn)
    for steer, question in ((0.0, "Car.steer(0): are the front wheels straight? [y/n]"),
                            (0.5, "Car.steer(+0.5): do the front wheels point to the car's RIGHT? [y/n]"),
                            (-0.5, "Car.steer(-0.5): do the front wheels point to the car's LEFT? [y/n]"),
                            (limit, f"Car.steer(+{limit:g}) (racing limit): moves freely, no binding or buzzing? [y/n]"),
                            (-limit, f"Car.steer(-{limit:g}) (racing limit): moves freely, no binding or buzzing? [y/n]")):
        angle = car.steer(steer)
        hw.sleep(0.6)
        print(f"  Car.steer {steer:+.2f}: servo requested {servo.requested(steer):g} deg, applied "
              f"{servo.applied(steer):g} deg" + (" (clipped by SERVO_LIMIT)" if servo.clipped(steer) else ""))
        answer = _ask(question, pc_fake, input_fn)
        key = f"{steer:+.1f}" if abs(steer) in (0.0, 0.5) else ("+limit" if steer > 0 else "-limit")
        answers[key] = {"car_steer": steer, "servo_angle_deg": angle, "servo_requested_deg": servo.requested(steer),
                        "servo_applied_deg": servo.applied(steer), "answer": answer}
        rec.event("steer_check", answers[key])
    car.steer(0)
    right_ok = answers["+0.5"]["answer"] == "y" and answers["-0.5"]["answer"] == "y"
    centre_ok = answers["+0.0"]["answer"] == "y"
    binding = [k for k in ("+limit", "-limit") if answers[k]["answer"] != "y"]
    print("Steering sign:", "matches the code convention (Car.steer > 0 = right)" if right_ok else
          "DOES NOT match: set STEER_DIR = -1 in line_tracing_low_mount.py (B) and repeat")
    if not centre_ok:
        print("Centre: adjust SERVO_CENTER in line_tracing_low_mount.py (B) and repeat")
    if binding:
        print("Binding/noise at the racing limit:", ", ".join(binding), "- use a smaller limit (profile *-08)")
    return {"steer_check": answers, "steering_direction_ok": right_ok, "centre_ok": centre_ok,
            "limit": limit, "binding": binding}


def min_duty(hw, rec, hw_params, start: float, stop: float, step: float, hold_s: float,
             cut_m: float, move_m: float, pc_fake: bool, input_fn=input) -> dict:
    car, sonar = hw.car, hw.sonar
    car.steer(0)
    hw.sleep(0.3)
    baseline = _front_baseline(sonar)
    if baseline < cut_m + START_MARGIN_M:
        raise Abort(f"front {baseline:.2f} m: need >= {cut_m + START_MARGIN_M:.2f} m to the wall")
    _ask(f"Front wall {baseline:.2f} m. Car on the floor, path clear. Enter to ramp {start}->{stop} %.",
         pc_fake, input_fn)
    rec.event("ramp_start", {"baseline_m": baseline})
    duty, moved_at, bad, below = start, None, 0, 0
    try:
        while duty <= stop + 1e-9 and moved_at is None:
            car.drive(duty)
            rec.event("ramp_duty", {"duty": duty})
            t_end = hw.clock() + hold_s
            while hw.clock() < t_end:
                s = sonar.read("front")
                if s.status != RangeStatus.OK:
                    bad += 1
                    if bad >= BAD_READINGS_STOP:
                        raise Abort("front sensor lost during ramp")
                    continue
                bad = 0
                if s.distance_m <= cut_m:
                    raise Abort("reached the cut distance during the ramp")
                below = below + 1 if s.distance_m <= baseline - move_m else 0
                if below >= 2:
                    moved_at = duty
                    break
            duty = round(duty + step, 3)
    finally:
        car.drive(0)
        rec.event("ramp_end", {"moved_at_duty": moved_at})
    print("Car started moving at", f"{moved_at} %" if moved_at else f"no motion up to {stop} %")
    return {"min_duty": {"moved_at_duty": moved_at, "baseline_m": baseline, "move_threshold_m": move_m,
                         "step": step, "hold_s": hold_s}}


def constant_run(hw, rec, duty: float, cut_m: float, max_drive_s: float, coast_s: float,
                 pc_fake: bool, input_fn=input) -> dict:
    car, sonar = hw.car, hw.sonar
    car.steer(0)
    hw.sleep(0.3)
    baseline = _front_baseline(sonar)
    if baseline < cut_m + START_MARGIN_M:
        raise Abort(f"front {baseline:.2f} m: need >= {cut_m + START_MARGIN_M:.2f} m (cut {cut_m} m + margin)")
    _ask(f"Front wall {baseline:.2f} m, PWM 0 at {cut_m:.2f} m. Soft stop block in place? Enter to drive "
         f"{duty:.0f} %.", pc_fake, input_fn)
    bad = 0
    cut_t = None
    reason = "interrupted"            # stays so on Ctrl+C / exceptions: run is not used
    try:
        start = hw.clock()
        rec.event("drive_start", {"duty": duty, "baseline_m": baseline, "cut_m": cut_m})
        car.drive(duty)
        while True:
            s = sonar.read("front")
            if hw.clock() - start > max_drive_s:
                reason = "drive_time_limit"
                break
            if s.status != RangeStatus.OK:
                bad += 1
                if bad >= BAD_READINGS_STOP:
                    reason = "front_sensor_lost"
                    break
                continue
            bad = 0
            if s.distance_m <= cut_m:
                reason = "cut_distance"
                break
    finally:
        car.drive(0)
        cut_t = hw.clock()
        rec.event("cut", {"reason": reason})
    # Keep reading while the car coasts (motor already off).
    last = []
    end = cut_t + coast_s
    while hw.clock() < end:
        s = sonar.read("front")
        if s.status == RangeStatus.OK:
            last.append((s.captured_at_s, s.distance_m))
            recent = [d for t, d in last if t >= hw.clock() - 0.5]
            if len(recent) >= 8 and max(recent) - min(recent) < 0.01 and hw.clock() - cut_t > 0.5:
                break
    rec.event("coast_end")
    print(f"Motor off ({reason}).")
    if reason != "cut_distance":
        print("Run aborted: do not use it for the speed table.")
    return {"run": {"duty": duty, "cut_m": cut_m, "baseline_m": baseline, "stop_reason": reason}}


# ---------------------------------------------------------------------------
# Offline analysis
# ---------------------------------------------------------------------------

def _fit_line(points):
    n = len(points)
    mt = sum(t for t, _ in points) / n
    md = sum(d for _, d in points) / n
    stt = sum((t - mt) ** 2 for t, _ in points)
    if stt == 0:
        return None
    slope = sum((t - mt) * (d - md) for t, d in points) / stt
    resid = [d - (md + slope * (t - mt)) for t, d in points]
    return slope, md - slope * mt, (statistics.pstdev(resid) if n > 1 else 0.0)


def analyze_run(run_dir: Path) -> dict:
    """Speed, acceleration and PWM-0 coast distance of one constant-duty run."""
    run_dir = Path(run_dir)
    events = read_csv(run_dir / "events.csv")
    start = next((e for e in events if e["event"] == "drive_start"), None)
    cut = next((e for e in events if e["event"] == "cut"), None)
    if start is None or cut is None:
        return {"run_dir": str(run_dir), "error": "not a constant-duty run"}
    detail = json.loads(start["detail"])
    cut_reason = json.loads(cut["detail"]).get("reason")
    if any(e["event"] == "abort" for e in events):
        cut_reason = "aborted"
    t0, tc = float(start["t"]), float(cut["t"])
    rows = [r for r in read_csv(run_dir / "ultrasonic.csv") if r["sensor"] == "front"]
    ok = [(float(r["captured_at_s"]), float(r["distance_m"])) for r in rows if r["status"] == "ok"]
    bad = sum(1 for r in rows if r["status"] != "ok" and t0 <= float(r["captured_at_s"]) <= tc)
    before = [(t, d) for t, d in ok if t0 <= t <= tc]
    after = [(t, d) for t, d in ok if t > tc]
    out = {"run_dir": str(run_dir), "duty": detail["duty"], "cut_reason": cut_reason,
           "drive_s": tc - t0, "front_readings": len(before), "bad_readings": bad}
    if len(before) < 8:
        out["error"] = "too few readings while driving"
        return out
    # Steady speed: second half of the driving window.
    half = [(t, d) for t, d in before if t >= t0 + (tc - t0) / 2]
    fit = _fit_line(half if len(half) >= 5 else before[-5:])
    if fit is None:
        out["error"] = "no time spread"
        return out
    slope, icpt, resid = fit
    speed = -slope
    out.update(speed_mps=speed, speed_fit_residual_m=resid, steady_points=len(half))
    # Acceleration: 5-point sliding slope until 90 % of the steady speed.
    t90 = None
    for i in range(len(before) - 4):
        local = _fit_line(before[i:i + 5])
        if local and -local[0] >= 0.9 * speed:
            t90 = before[i + 2][0] - t0
            break
    out["t90_s"] = t90
    out["accel_mps2"] = (0.9 * speed / t90) if t90 else None
    # Coast: distance at the cut from the steady fit, final distance = median when stationary.
    if len(after) >= 5 and speed > 0:
        d_cut = icpt + slope * tc
        tail = [d for _, d in after[-5:]]
        final = statistics.median(tail)
        moving = [t for t, d in after if d > final + 0.01]
        out.update(d_at_cut_m=d_cut, final_m=final, coast_stop_m=d_cut - final,
                   coast_time_s=(max(moving) - tc) if moving else 0.0)
        if max(tail) - min(tail) > 0.01:
            out["error"] = "car was still moving at the end of the recording (coast distance unknown)"
        elif out["coast_stop_m"] <= 0:
            out["error"] = "non-positive coast distance (noise or no motion)"
        else:
            out["coast_decel_mps2"] = speed ** 2 / (2 * out["coast_stop_m"])
    else:
        out["error"] = "too few readings after PWM 0 (coast distance unknown)"
    if cut_reason != "cut_distance":
        out["warning"] = "aborted run, do not use"
    return out


def summarize(results: List[dict]) -> List[dict]:
    """Group valid runs per duty: mean values for the measurement file's speed_table."""
    table = {}
    for r in results:
        if r.get("error") or r.get("warning"):
            continue
        table.setdefault(r["duty"], []).append(r)
    rows = []
    for duty, runs in sorted(table.items()):
        def mean(key):
            vals = [x[key] for x in runs if x.get(key) is not None]
            return round(statistics.mean(vals), 4) if vals else None

        def spread(key):
            vals = [x[key] for x in runs if x.get(key) is not None]
            return round(statistics.stdev(vals), 4) if len(vals) > 1 else None
        rows.append({"duty_pct": duty, "speed_mps": mean("speed_mps"), "speed_std": spread("speed_mps"),
                     "accel_mps2": mean("accel_mps2"),
                     # Conservative: the LONGEST measured coast distance at this duty.
                     "coast_stop_m": (round(max(x["coast_stop_m"] for x in runs if (x.get("coast_stop_m") or 0) > 0), 4)
                                      if any((x.get("coast_stop_m") or 0) > 0 for x in runs) else None),
                     "coast_stop_std": spread("coast_stop_m"), "runs": len(runs)})
    return rows


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv=None, input_fn=input) -> int:
    from racing.fusion.params import HardwareParams
    ap = argparse.ArgumentParser(description="A1 drive measurements (see module docstring)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--pc-fake", action="store_true", help="rehearse on a PC with a fake world")
    common.add_argument("--dry", action="store_true", help="do not drive the motor or servo")
    common.add_argument("--label", default="")
    common.add_argument("--out-base", type=Path, default=DEFAULT_BASE)
    common.add_argument("--battery-v", type=float, help="battery voltage before the test")
    common.add_argument("--surface", default="", help="floor / track id")
    b = sub.add_parser("bench", parents=[common])
    b.add_argument("--duties", type=float, nargs="+", default=[20, 25, 30, 35])
    b.add_argument("--hold-s", type=float, default=2.0)
    sub.add_parser("steer-check", parents=[common])
    m = sub.add_parser("min-duty", parents=[common])
    m.add_argument("--start", type=float, default=18)
    m.add_argument("--stop", type=float, default=36)
    m.add_argument("--step", type=float, default=1.0)
    m.add_argument("--hold-s", type=float, default=0.5)
    m.add_argument("--cut-m", type=float, default=0.6)
    m.add_argument("--move-m", type=float, default=0.03)
    r = sub.add_parser("run", parents=[common])
    r.add_argument("--duty", type=float, required=True)
    r.add_argument("--cut-m", type=float, default=0.8)
    r.add_argument("--max-drive-s", type=float, default=5.0)
    r.add_argument("--coast-s", type=float, default=3.0)
    r.add_argument("--front-m", type=float, default=2.5, help="pc-fake only: start distance to the wall")
    a = sub.add_parser("analyze")
    a.add_argument("runs", type=Path, nargs="+")
    a.add_argument("--json", type=Path, help="write the analysis to this file")
    args = ap.parse_args(argv)

    if args.cmd == "analyze":
        results = [analyze_run(p) for p in args.runs]
        for res in results:
            print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in res.items()}))
        rows = summarize(results)
        print("speed_table rows (paste into the measurement file after review):")
        print(json.dumps(rows, indent=2))
        if args.json:
            args.json.write_text(json.dumps({"runs": results, "speed_table": rows}, indent=2) + "\n")
        return 0

    hw_params = HardwareParams()
    duties = {"bench": lambda: args.duties, "run": lambda: [args.duty],
              "min-duty": lambda: [args.start, args.stop]}.get(args.cmd, lambda: [])()
    if not all(_duty_ok(d, hw_params) for d in duties):
        ap.error(f"duty must be within {DUTY_LIMITS[0]:g}-{min(DUTY_LIMITS[1], hw_params.max_duty):g} %")
    if args.cmd in ("min-duty", "run") and args.cut_m < MIN_CUT_M:
        ap.error(f"--cut-m must be >= {MIN_CUT_M} m")
    if args.cmd == "run" and not 0 < args.max_drive_s <= 8:
        ap.error("--max-drive-s must be in (0, 8]")
    if args.cmd == "min-duty" and not (args.step > 0 and args.hold_s > 0 and args.move_m > 0):
        ap.error("--step, --hold-s and --move-m must be positive")
    if args.cmd in ("min-duty", "run") and args.dry:
        ap.error("min-duty / run measure motion; use bench --dry or sonar_test to check sensors without motion")

    sensors = ("front",) if args.cmd in ("min-duty", "run") else ()
    label = args.label or f"{args.cmd}" + (f"-d{args.duty:g}" if args.cmd == "run" else "")
    run_dir = new_run_dir(args.out_base, label)
    kwargs = dict(dry=args.dry, sensors=sensors, camera=False, max_range_m=3.0)
    if args.pc_fake and args.cmd == "run":
        kwargs["front_m"] = args.front_m
    hw = open_hardware(args.pc_fake, **kwargs)
    rec = RunRecorder(run_dir, clock=hw.clock, video=False,
                      metadata={"tool": "drive_test", "command": args.cmd, "args": vars(args),
                                "pc_fake": args.pc_fake, "hardware_params": vars(hw_params)})
    if hw.sonar is not None:
        hw.sonar = RecordingSonar(hw.sonar, rec)
    if hw.car is not None:
        hw.car = RecordingCarProxy(hw.car, rec, servo_duty_fn(args.pc_fake))
    result = {}
    try:
        if args.cmd == "bench":
            result = bench(hw, rec, args.duties, args.hold_s, args.pc_fake, input_fn)
        elif args.cmd == "steer-check":
            result = steer_check(hw, rec, args.pc_fake, input_fn)
        elif args.cmd == "min-duty":
            result = min_duty(hw, rec, hw_params, args.start, args.stop, args.step, args.hold_s, args.cut_m,
                              args.move_m, args.pc_fake, input_fn)
        else:
            result = constant_run(hw, rec, args.duty, args.cut_m, args.max_drive_s, args.coast_s,
                                  args.pc_fake, input_fn)
    except Abort as exc:
        print("ABORTED:", exc)
        rec.event("abort", str(exc))
        result = {"aborted": str(exc)}
    except KeyboardInterrupt:
        print("\nCtrl+C: motor off")
        rec.event("abort", "ctrl-c")
        result = {"aborted": "ctrl-c"}
    finally:
        hw.close()
        rec.close({"result": result})
    if args.cmd == "run" and "aborted" not in result:
        res = analyze_run(run_dir)
        print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in res.items()}, indent=2))
    print("log:", run_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
