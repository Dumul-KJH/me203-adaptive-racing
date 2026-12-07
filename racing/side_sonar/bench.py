"""Bench measurements for side-sonar racing (servo centre 93.2 deg).

    # E3: servo response. Wheels OFF the floor. The motor is held at duty 0.
    python3 -m racing.side_sonar.bench servo            # dry: prints the schedule only
    python3 -m racing.side_sonar.bench servo --live     # moves the servo

    # E1: side ultrasonic ping interval and pattern. Car standing still, motor off.
    python3 -m racing.side_sonar.bench sonar --label straight
    python3 -m racing.side_sonar.bench sonar --label open_left

The servo step schedule runs automatically with fixed holds so one slow-motion
video covers all steps. The sonar test pings the left/right sensors with every
interval x pattern combination and prints the status rates per combination.
Everything is written to logs/side_sonar_bench/<time>/ (git-ignored).
"""
import argparse
import csv
import statistics
import time
from collections import defaultdict
from pathlib import Path

from racing.side_sonar.config import SideSonarConfig
from racing.side_sonar.steering import SteeringMap

# (label, Car.steer value). u < 0 = left. +0.92 is the right servo limit (135 deg).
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
    cfg = SideSonarConfig()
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
    args = ap.parse_args(argv)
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


if __name__ == "__main__":
    main()
