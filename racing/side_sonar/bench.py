"""Bench measurements for side-sonar racing (servo centre 93.4 deg).

    # E3: servo response. Wheels OFF the floor. The motor is held at duty 0.
    python3 -m racing.side_sonar.bench servo            # dry: prints the schedule only
    python3 -m racing.side_sonar.bench servo --live     # moves the servo

The servo step schedule runs automatically with fixed holds so one slow-motion
video covers all steps. Every command time is printed and written to
logs/side_sonar_bench/<time>/servo.csv (git-ignored).
"""
import argparse
import csv
import time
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


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Side-sonar bench measurements.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("servo", help="E3 servo step response (wheels off the floor)")
    s.add_argument("--live", action="store_true", help="actually move the servo (motor stays at 0)")
    s.add_argument("--hold-s", type=float, default=1.0, help="time between steps")
    s.add_argument("--repeats", type=int, default=3)
    s.add_argument("--start-delay", type=float, default=3.0)
    s.add_argument("--log-dir", default="logs/side_sonar_bench")
    args = ap.parse_args(argv)
    if args.cmd == "servo" and (not 0.3 <= args.hold_s <= 5 or not 1 <= args.repeats <= 10):
        ap.error("hold-s must be 0.3..5 and repeats 1..10")
    return args


def main(argv=None):
    args = parse_args(argv)
    if args.cmd == "servo":
        run_servo(args)


if __name__ == "__main__":
    main()
