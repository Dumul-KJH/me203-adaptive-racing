"""Bench measurements for side-sonar racing (servo centre 91 deg).

    # E3: servo response. Wheels OFF the floor. The motor is held at duty 0.
    python3 -m racing.side_sonar.bench servo            # dry: prints the schedule only
    python3 -m racing.side_sonar.bench servo --live     # moves the servo

    # E1: side ultrasonic ping interval and pattern. Car standing still, motor off.
    python3 -m racing.side_sonar.bench sonar --label straight
    python3 -m racing.side_sonar.bench sonar --label open_left

    # E2: speed, acceleration and duty-0 stopping on the long straight (lane keeping only).
    python3 -m racing.side_sonar.bench speed --duty 100 --run-s 1.0           # dry: sensors only
    python3 -m racing.side_sonar.bench speed --duty 100 --run-s 1.0 --live    # drives

    # E4a: partial-lock turning radius. Open floor (about 2 x 2 m), no walls needed.
    python3 -m racing.side_sonar.bench circle --steer -0.5 --duty 60          # dry: prints the plan
    python3 -m racing.side_sonar.bench circle --steer -0.5 --duty 60 --live   # drives in a circle

The servo step schedule runs automatically with fixed holds so one slow-motion
video covers all steps. The sonar test pings the left/right sensors with every
interval x pattern combination and prints the status rates per combination.
Everything is written to logs/side_sonar_bench/<time>/ (git-ignored).
"""
import argparse
import csv
import json
import math
import statistics
import time
from collections import defaultdict
from pathlib import Path

from racing.side_sonar.config import SideSonarConfig
from racing.side_sonar.steering import SteeringMap

# (label, Car.steer value). u < 0 = left. +0.92 -> 132.4 deg (right limit 135 at u = 0.98).
SERVO_STEPS = (
    ("centre", 0.0),
    ("centre -> right 0.7", 0.7),
    ("right 0.7 -> centre", 0.0),
    ("centre -> left 0.7", -0.7),
    ("left 0.7 -> right 0.7 (reversal)", 0.7),
    ("right 0.7 -> left 0.7 (reversal)", -0.7),
    ("left 0.7 -> centre", 0.0),
    ("centre -> left full", -1.0),
    ("left full -> right full (reversal)", 0.92),
    ("right full -> centre", 0.0),
)


def servo_schedule(cfg: SideSonarConfig, repeats: int, hold_s: float):
    """[(t_offset_s, label, steer, servo_deg, wheel_deg)] for the whole run."""
    smap = SteeringMap(cfg.servo, cfg.vehicle.wheelbase_m)
    out, t = [], 0.0
    for r in range(repeats):
        for label, steer in SERVO_STEPS:
            wheel = smap.steer_to_wheel(steer)
            out.append((round(t, 3), f"[{r + 1}] {label}", steer, smap.steer_to_servo(steer),
                        round(wheel * 57.29578, 1)))
            t += hold_s
    return out


def run_servo(args) -> Path:
    cfg = bench_config(args)
    schedule = servo_schedule(cfg, args.repeats, args.hold_s)
    folder = Path(args.log_dir) / time.strftime("%Y%m%d-%H%M%S")
    folder.mkdir(parents=True, exist_ok=True)
    print(f"servo centre {cfg.servo.center_deg} deg, hold {args.hold_s} s, {len(schedule)} steps, "
          f"{'LIVE' if args.live else 'dry'}; log {folder}", flush=True)
    car = None
    rows = []
    try:
        if args.live:
            from racing.course import line_tracing_low_mount as line
            car = line.Car(False, cfg.servo.center_deg, cfg.servo.range_deg)
            car.drive(0)
            car.steer(0.0)
            print(f"start video now; first step in {args.start_delay:.0f} s", flush=True)
            time.sleep(args.start_delay)
        start = time.monotonic()
        for offset, label, steer, servo, wheel in schedule:
            target = start + offset
            while time.monotonic() < target:
                time.sleep(0.001)
            now = time.monotonic()
            applied = car.steer(steer) if car is not None else servo
            if car is not None:
                car.drive(0)
            rows.append({"t_s": round(now - start, 4), "step": label, "steer": steer,
                         "servo_deg": applied, "expected_wheel_deg": wheel})
            print(f"{now - start:7.3f} s  {label:38s} steer {steer:+.2f}  servo {applied:6.1f} deg  "
                  f"(expected wheel {wheel:+.1f} deg)", flush=True)
    except KeyboardInterrupt:
        print("ctrl-c", flush=True)
    finally:
        if car is not None:
            try:
                car.drive(0)
                car.steer(0.0)
                time.sleep(0.3)
            finally:
                car.close()
        with (folder / "servo.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=("t_s", "step", "steer", "servo_deg", "expected_wheel_deg"))
            writer.writeheader()
            writer.writerows(rows)
    return folder


# Ping patterns for E1. L = left, R = right; the pattern repeats.
SONAR_PATTERNS = ("LR", "LLR", "RRL")
SONAR_INTERVALS_S = (0.032, 0.025, 0.020, 0.015, 0.010)
SONAR_FIELDS = ("interval_s", "pattern", "k", "sensor", "t_s", "status", "distance_m", "read_s")


def sonar_plan(intervals, patterns, pings):
    """[(interval_s, pattern, [sensor names])] with `pings` pings per combination."""
    names = {"L": "left", "R": "right"}
    return [(iv, pat, [names[pat[k % len(pat)]] for k in range(pings)])
            for iv in intervals for pat in patterns]


def sonar_summary(rows, outlier_m=0.02):
    """Per (interval, pattern, sensor): counts, OK distance spread and update period."""
    groups = defaultdict(list)
    for r in rows:
        groups[(r["interval_s"], r["pattern"], r["sensor"])].append(r)
    out = []
    for (iv, pat, sensor), rs in sorted(groups.items(), key=lambda kv: (-kv[0][0], kv[0][1], kv[0][2])):
        n = len(rs)
        count = lambda status: sum(r["status"] == status for r in rs)
        ok = [r["distance_m"] for r in rs if r["status"] == "ok"]
        med = statistics.median(ok) if ok else None
        times = [r["t_s"] for r in rs]
        gaps = [b - a for a, b in zip(times, times[1:])]
        out.append({
            "interval_s": iv, "pattern": pat, "sensor": sensor, "n": n,
            "ok_pct": round(100 * count("ok") / n, 1),
            "timeout_pct": round(100 * count("timeout") / n, 1),
            "invalid_pct": round(100 * count("invalid") / n, 1),
            "median_m": None if med is None else round(med, 4),
            "std_m": round(statistics.pstdev(ok), 4) if len(ok) > 1 else None,
            "outlier_pct": round(100 * sum(abs(d - med) > outlier_m for d in ok) / len(ok), 1) if ok else None,
            "period_ms": round(1000 * statistics.mean(gaps), 1) if gaps else None,
            "read_ms": round(1000 * statistics.mean(r["read_s"] for r in rs), 2),
        })
    return out


def run_sonar(args) -> Path:
    from dataclasses import replace
    import RPi.GPIO as GPIO
    from racing.fusion.params import HardwareParams
    from racing.fusion.sonar import UltrasonicReader
    cfg = SideSonarConfig()
    plan = sonar_plan(args.intervals, args.patterns, args.pings)
    folder = Path(args.log_dir) / (time.strftime("%Y%m%d-%H%M%S") + "-sonar-" + args.label)
    folder.mkdir(parents=True, exist_ok=True)
    print(f"E1 sonar '{args.label}': {len(plan)} combinations x {args.pings} pings; log {folder}", flush=True)
    rows = []
    GPIO.setmode(GPIO.BCM)
    base = HardwareParams()
    try:
        for iv, pat, sensors in plan:
            reader = UltrasonicReader(GPIO, {"left": base.left_pins, "right": base.right_pins},
                                      replace(base, ping_interval_s=iv), cfg.sensors.max_range_m)
            time.sleep(0.1)                      # let any echo from the previous run die out
            start = time.monotonic()
            for k, name in enumerate(sensors):
                t0 = time.monotonic()
                sample = reader.read(name)
                rows.append({"interval_s": iv, "pattern": pat, "k": k, "sensor": name,
                             "t_s": round(sample.captured_at_s - start, 5), "status": sample.status.value,
                             "distance_m": sample.distance_m, "read_s": round(time.monotonic() - t0, 5)})
            for d in sonar_summary([r for r in rows if r["interval_s"] == iv and r["pattern"] == pat]):
                print(f"  {iv * 1000:4.0f} ms {pat:4s} {d['sensor']:5s} ok {d['ok_pct']:5.1f}% "
                      f"timeout {d['timeout_pct']:5.1f}% invalid {d['invalid_pct']:5.1f}% "
                      f"median {d['median_m']} std {d['std_m']} outlier {d['outlier_pct']}% "
                      f"period {d['period_ms']} ms", flush=True)
    except KeyboardInterrupt:
        print("ctrl-c", flush=True)
    finally:
        GPIO.cleanup([pin for pair in (base.left_pins, base.right_pins) for pin in pair])
        with (folder / "sonar.csv").open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=SONAR_FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        summary = sonar_summary(rows)
        if summary:
            with (folder / "summary.csv").open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=tuple(summary[0]))
                writer.writeheader()
                writer.writerows(summary)
    return folder


# E2 speed runs: duty for run_s, then duty 0 while the lane keeping continues.
SPEED_FIELDS = ("t_s", "phase", "duty_pct", "sensor", "status", "distance_m", "left_m", "right_m",
                "lateral_m", "steer", "servo_deg", "model_speed_mps")


def speed_plan(cfg: SideSonarConfig, duty: float, run_s: float) -> dict:
    """Rough distances from the CURRENT speed model (not measured) so the run fits the straight."""
    v, tau = cfg.speed.steady_speed(duty), cfg.speed.accel_tau_s
    decay = math.exp(-run_s / tau)
    v_end = v * (1 - decay)
    run_m = v * (run_s - tau * (1 - decay))
    brake_m = v_end * cfg.speed.coast_tau_s
    return {"model_speed_mps": round(v, 3), "run_m": round(run_m, 2), "brake_m": round(brake_m, 2),
            "total_m": round(run_m + brake_m, 2)}


def run_speed(args) -> Path:
    from dataclasses import asdict, replace
    import RPi.GPIO as GPIO
    from racing.course import line_tracing_low_mount as line
    from racing.fusion.params import HardwareParams
    from racing.fusion.sonar import UltrasonicReader
    from racing.side_sonar.controller import SideSonarController
    from racing.side_sonar.run import check_line_constants, git_sha
    cfg = bench_config(args)
    cfg = replace(cfg, tuning=replace(cfg.tuning, straight_offset_m=args.offset))
    problems = check_line_constants(cfg, line)
    if problems:
        raise SystemExit("config does not match the Car code: " + "; ".join(problems))
    plan = speed_plan(cfg, args.duty, args.run_s)
    hw = replace(HardwareParams(), ping_interval_s=args.ping_interval)
    folder = Path(args.log_dir) / (time.strftime("%Y%m%d-%H%M%S") + f"-speed-d{args.duty:g}-t{args.run_s:g}")
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "meta.json").write_text(json.dumps({
        "tool": "side_sonar.bench speed", "live": args.live, "args": vars(args), "git_sha": git_sha(),
        "model_plan": plan, "config": asdict(cfg), "validated_on_car": False}, indent=1, default=str))
    print(f"E2 speed: duty {args.duty:g} % for {args.run_s} s, then duty 0 for {args.coast_s} s, "
          f"{'LIVE' if args.live else 'dry (no motor, no servo)'}; log {folder}", flush=True)
    print(f"model guess (not measured): {plan['model_speed_mps']} m/s, ~{plan['run_m']} m driving "
          f"+ ~{plan['brake_m']} m stopping = ~{plan['total_m']} m. Leave more room than this.", flush=True)
    controller = SideSonarController(cfg)
    rows = []
    car = sonar = None
    GPIO.setmode(GPIO.BCM)
    duty_off_s = None
    blind_since = None
    run_s = args.run_s
    try:
        car = line.Car(not args.live, cfg.servo.center_deg, cfg.servo.range_deg)
        sonar = UltrasonicReader(GPIO, {"left": hw.left_pins, "right": hw.right_pins}, hw, cfg.sensors.max_range_m)
        car.steer(0.0)
        car.drive(0)
        print(f"start video now; motor starts in {args.start_delay:.0f} s", flush=True)
        time.sleep(args.start_delay)
        latest = {"left": None, "right": None}
        names = ("left", "right")
        speed = 0.0
        start = last = time.monotonic()
        k = 0
        while True:
            name = names[k % 2]
            k += 1
            sample = sonar.read(name)
            latest[name] = sample
            now = time.monotonic()
            t = now - start
            if t > run_s + args.coast_s:
                break
            steer, lateral = controller.lane_keep_step(now, latest["left"], latest["right"], speed)
            if lateral is None:
                blind_since = now if blind_since is None else blind_since
            else:
                blind_since = None
            phase = "run" if t < run_s else "coast"
            if phase == "run" and blind_since is not None and now - blind_since > args.blind_s:
                phase = "blind"                   # no wall for too long: stop driving early
            duty = args.duty if phase == "run" else 0
            if duty == 0 and duty_off_s is None:
                duty_off_s = t
                print(f"{t:6.3f} s duty 0 ({phase})", flush=True)
            if phase == "blind":
                run_s = t                         # the coast phase starts now
            servo = car.steer(steer)
            car.drive(duty)
            speed = cfg.speed.step(speed, duty, now - last)
            last = now
            left, right = latest["left"], latest["right"]
            rows.append({"t_s": round(t, 4), "phase": phase, "duty_pct": duty, "sensor": name,
                         "status": sample.status.value, "distance_m": sample.distance_m,
                         "left_m": left.distance_m if left else None, "right_m": right.distance_m if right else None,
                         "lateral_m": None if lateral is None else round(lateral, 4), "steer": round(steer, 4),
                         "servo_deg": servo, "model_speed_mps": round(speed, 3)})
    except KeyboardInterrupt:
        print("ctrl-c", flush=True)
    finally:
        try:
            if car is not None:
                car.drive(0)
                car.steer(0.0)
                time.sleep(0.2)
        finally:
            with (folder / "speed.csv").open("w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=SPEED_FIELDS)
                writer.writeheader()
                writer.writerows(rows)
            if car is not None:
                car.close()               # GPIO.cleanup() for a live car
            if sonar is not None and not args.live:
                sonar.close()
    from racing.side_sonar.run import loop_period_message, loop_period_summary
    lats = [r["lateral_m"] for r in rows if r["lateral_m"] is not None]
    print(f"duty 0 at {duty_off_s} s; lateral range {min(lats, default=None)} .. {max(lats, default=None)} m",
          flush=True)
    print(loop_period_message(loop_period_summary([r["t_s"] for r in rows])), flush=True)
    print("now measure the start-to-stop distance (rear axle) with a tape", flush=True)
    return folder


def run_circle(args) -> Path:
    """Fixed steer and duty for a few seconds so the circle can be measured on the floor."""
    from racing.side_sonar.run import git_sha
    cfg = bench_config(args)
    smap = SteeringMap(cfg.servo, cfg.vehicle.wheelbase_m)
    servo = smap.steer_to_servo(args.steer)
    predicted = smap.steer_to_curvature(args.steer)
    folder = Path(args.log_dir) / (time.strftime("%Y%m%d-%H%M%S") + f"-circle-s{args.steer:+g}-d{args.duty:g}")
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "meta.json").write_text(json.dumps({
        "tool": "side_sonar.bench circle", "live": args.live, "args": vars(args), "git_sha": git_sha(),
        "servo_deg": servo, "deflection_deg": servo - cfg.servo.center_deg,
        "model_radius_m": None if predicted == 0 else 1 / abs(predicted)}, indent=1))
    print(f"circle: steer {args.steer:+.2f} -> servo {servo:.1f} deg (deflection {servo - cfg.servo.center_deg:+.1f}), "
          f"duty {args.duty:g} % for {args.seconds} s, {'LIVE' if args.live else 'dry'}; log {folder}", flush=True)
    if predicted:
        print(f"current model (not measured): rear-axle radius {1 / abs(predicted):.3f} m", flush=True)
    if not args.live:
        return folder
    from racing.course import line_tracing_low_mount as line
    car = line.Car(False, cfg.servo.center_deg, cfg.servo.range_deg)
    try:
        car.drive(0)
        car.steer(args.steer)
        print(f"wheels set; driving in {args.start_delay:.0f} s", flush=True)
        time.sleep(args.start_delay)
        car.drive(args.duty)
        time.sleep(args.seconds)
    except KeyboardInterrupt:
        print("ctrl-c", flush=True)
    finally:
        try:
            car.drive(0)
            time.sleep(0.5)
            car.steer(0.0)
            time.sleep(0.2)
        finally:
            car.close()
    print("measure the rear-axle circle: diameter between the rear-axle centre marks, / 2 = radius", flush=True)
    return folder


def bench_config(args) -> SideSonarConfig:
    """Default config with the optional --servo-center override."""
    from racing.side_sonar.run import with_servo_center
    return with_servo_center(SideSonarConfig(), getattr(args, "servo_center", None))


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Side-sonar bench measurements.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("servo", help="E3 servo step response (wheels off the floor)")
    s.add_argument("--live", action="store_true", help="actually move the servo (motor stays at 0)")
    s.add_argument("--hold-s", type=float, default=1.0, help="time between steps")
    s.add_argument("--repeats", type=int, default=3)
    s.add_argument("--start-delay", type=float, default=3.0)
    s.add_argument("--log-dir", default="logs/side_sonar_bench")
    u = sub.add_parser("sonar", help="E1 side ultrasonic interval/pattern test (car standing still)")
    u.add_argument("--label", default="straight", help="position name for the log folder")
    u.add_argument("--pings", type=int, default=150, help="pings per interval x pattern combination")
    u.add_argument("--intervals", type=float, nargs="+", default=list(SONAR_INTERVALS_S))
    u.add_argument("--patterns", nargs="+", default=list(SONAR_PATTERNS))
    u.add_argument("--log-dir", default="logs/side_sonar_bench")
    e = sub.add_parser("speed", help="E2 duty -> speed / duty-0 stopping on a straight (lane keeping only)")
    e.add_argument("--duty", type=float, required=True)
    e.add_argument("--run-s", type=float, required=True, help="seconds at the duty before duty 0")
    e.add_argument("--coast-s", type=float, default=2.5, help="seconds at duty 0 (lane keeping) afterwards")
    e.add_argument("--offset", type=float, default=0.0, help="lane target (m, + = left)")
    e.add_argument("--blind-s", type=float, default=0.3, help="duty 0 after this long without a wall")
    e.add_argument("--ping-interval", type=float, default=0.010)
    e.add_argument("--start-delay", type=float, default=3.0)
    e.add_argument("--live", action="store_true", help="drive the motor and servo")
    e.add_argument("--log-dir", default="logs/side_sonar_bench")
    c = sub.add_parser("circle", help="E4a partial-lock turning radius (open floor)")
    c.add_argument("--steer", type=float, required=True, help="Car.steer value, < 0 = left")
    c.add_argument("--duty", type=float, default=60.0)
    c.add_argument("--seconds", type=float, default=5.0)
    c.add_argument("--start-delay", type=float, default=2.0)
    c.add_argument("--live", action="store_true", help="drive the motor and servo")
    c.add_argument("--log-dir", default="logs/side_sonar_bench")
    for p in (s, e, c):
        p.add_argument("--servo-center", type=float, default=None,
                       help="straight-ahead servo angle (deg), default 91 (config); allowed 80..100")
    args = ap.parse_args(argv)
    from racing.side_sonar.run import SERVO_CENTER_RANGE
    centre = getattr(args, "servo_center", None)
    if centre is not None and not SERVO_CENTER_RANGE[0] <= centre <= SERVO_CENTER_RANGE[1]:
        ap.error("servo-center must be within %g..%g deg" % SERVO_CENTER_RANGE)
    if args.cmd == "circle" and (not -1 <= args.steer <= 1 or not 10 <= args.duty <= 100
                                 or not 0.5 <= args.seconds <= 15):
        ap.error("steer -1..1, duty 10..100, seconds 0.5..15")
    if args.cmd == "speed" and (not 10 <= args.duty <= 100 or not 0.2 <= args.run_s <= 3.0
                                or not 0.5 <= args.coast_s <= 5.0 or args.ping_interval < 0.005):
        ap.error("duty 10..100, run-s 0.2..3, coast-s 0.5..5, ping-interval >= 0.005")
    if args.cmd == "sonar" and (not 10 <= args.pings <= 2000 or min(args.intervals) < 0.005
                                or any(set(p) - {"L", "R"} or not p for p in args.patterns)):
        ap.error("pings 10..2000, intervals >= 0.005 s, patterns made of L and R")
    if args.cmd == "servo" and (not 0.3 <= args.hold_s <= 5 or not 1 <= args.repeats <= 10):
        ap.error("hold-s must be 0.3..5 and repeats 1..10")
    return args


def main(argv=None):
    args = parse_args(argv)
    if args.cmd == "servo":
        run_servo(args)
    elif args.cmd == "sonar":
        run_sonar(args)
    elif args.cmd == "speed":
        run_speed(args)
    elif args.cmd == "circle":
        run_circle(args)


if __name__ == "__main__":
    main()
