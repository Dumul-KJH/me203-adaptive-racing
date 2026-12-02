"""Ultrasonic recorder: distance, send time, status, read time, timeouts, cross-talk.

Uses fusion.sonar.UltrasonicReader (pins / timing from fusion HardwareParams).
Every read goes to ultrasonic.csv; a per-sensor summary is printed and saved.

    # Fixed target: 30 cm flat board straight in front of the front sensor
    python3 -m racing.field.sonar_test record --sensors front --seconds 10 --label front-30cm
    # All three in the race order (as run_course reads them)
    python3 -m racing.field.sonar_test record --sensors left front right --seconds 20 --label all-track
    # One sensor alone vs all three: cross-talk / cycle time
    python3 -m racing.field.sonar_test record --sensors left --seconds 10 --label left-alone
    # Other ping spacing (default HardwareParams.ping_interval_s 0.032 s)
    python3 -m racing.field.sonar_test record --sensors left front right --ping-interval 0.06 --label all-60ms
    # Motor on with the wheels OFF the floor (electrical noise), max 40 %
    python3 -m racing.field.sonar_test record --sensors left front right --motor-duty 30 --label motor-on
    # Offline summary of recorded runs (also any run_logged / camera_record --with-sonar run)
    python3 -m racing.field.sonar_test analyze logs/field/2026*_front-30cm

--truth-m records the tape-measured distance so the analysis reports the error.
"""
import argparse
import json
import statistics
from dataclasses import replace
from pathlib import Path
from typing import Dict, List, Optional

from racing.field.hardware import open_hardware, percentile
from racing.field.hooks import RecordingCarProxy, RecordingSonar, servo_duty_fn
from racing.field.recorder import RunRecorder, new_run_dir, read_csv

DEFAULT_BASE = Path("logs/field")
MAX_MOTOR_DUTY = 40.0


def analyze_rows(rows: List[dict], truth: Optional[Dict[str, float]] = None) -> Dict[str, dict]:
    out = {}
    for name in ("left", "front", "right"):
        mine = [r for r in rows if r["sensor"] == name]
        if not mine:
            continue
        status = [r["status"] for r in mine]
        dist = [float(r["distance_m"]) for r in mine if r["status"] == "ok"]
        sent = [float(r["captured_at_s"]) for r in mine]
        read_ms = [float(r["read_ms"]) for r in mine if r.get("read_ms") not in ("", None)]
        periods = [b - a for a, b in zip(sent, sent[1:])]
        worst_run = run = 0
        for s in status:
            run = run + 1 if s != "ok" else 0
            worst_run = max(worst_run, run)
        n = len(mine)
        res = {"n": n, "ok_rate": status.count("ok") / n, "timeout_rate": status.count("timeout") / n,
               "invalid_rate": status.count("invalid") / n, "max_consecutive_bad": worst_run,
               "period_mean_s": statistics.mean(periods) if periods else None,
               "period_p95_s": percentile(periods, 0.95), "read_ms_p50": percentile(read_ms, 0.5),
               "read_ms_p95": percentile(read_ms, 0.95), "read_ms_max": max(read_ms) if read_ms else None}
        if dist:
            res.update(mean_m=statistics.mean(dist), median_m=statistics.median(dist),
                       std_m=statistics.pstdev(dist), min_m=min(dist), max_m=max(dist))
            if truth and name in truth:
                res["truth_m"] = truth[name]
                res["bias_m"] = res["median_m"] - truth[name]
        out[name] = res
    return out


def _print(stats: Dict[str, dict]) -> None:
    for name, s in stats.items():
        text = " ".join(f"{k}={v:.4g}" if isinstance(v, float) else f"{k}={v}" for k, v in s.items())
        print(f"{name:5s} {text}")


def record(hw, rec, names, seconds: float, motor_duty: float) -> None:
    clock = hw.clock
    if motor_duty:
        hw.car.steer(0)
        hw.car.drive(motor_duty)
        rec.event("motor_on", {"duty": motor_duty})
    try:
        end = clock() + seconds
        i = 0
        while clock() < end:
            hw.sonar.read(names[i % len(names)])
            i += 1
    finally:
        if hw.car is not None:
            hw.car.drive(0)


def main(argv=None, input_fn=input) -> int:
    from racing.fusion.params import HardwareParams
    ap = argparse.ArgumentParser(description="Ultrasonic recorder (see module docstring)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("--sensors", nargs="+", choices=("left", "front", "right"), default=["left", "front", "right"])
    r.add_argument("--seconds", type=float, default=10.0)
    r.add_argument("--ping-interval", type=float, help="override HardwareParams.ping_interval_s")
    r.add_argument("--max-range-m", type=float, default=3.0, help="readings beyond this are TIMEOUT")
    r.add_argument("--motor-duty", type=float, default=0.0, help="motor on during the test (wheels lifted!)")
    r.add_argument("--truth-m", nargs="*", default=[], help="tape distances, e.g. front=0.30 left=0.20")
    r.add_argument("--label", default="sonar")
    r.add_argument("--out-base", type=Path, default=DEFAULT_BASE)
    r.add_argument("--pc-fake", action="store_true")
    a = sub.add_parser("analyze")
    a.add_argument("runs", type=Path, nargs="+")
    args = ap.parse_args(argv)

    if args.cmd == "analyze":
        for run in args.runs:
            cfg = json.loads((run / "config.json").read_text()) if (run / "config.json").exists() else {}
            stats = analyze_rows(read_csv(run / "ultrasonic.csv"), cfg.get("truth_m"))
            print(f"== {run}")
            _print(stats)
        return 0

    truth = {}
    for item in args.truth_m:
        name, _, value = item.partition("=")
        if name not in ("left", "front", "right") or not value:
            ap.error("--truth-m entries look like front=0.30")
        truth[name] = float(value)
    if not 0 < args.seconds <= 120:
        ap.error("--seconds must be in (0, 120]")
    if args.motor_duty and not 10 <= args.motor_duty <= MAX_MOTOR_DUTY:
        ap.error(f"--motor-duty must be 0 or 10-{MAX_MOTOR_DUTY:g} %")
    hw_params = HardwareParams()
    if args.ping_interval is not None:
        if not 0.01 <= args.ping_interval <= 0.2:
            ap.error("--ping-interval must be 0.01-0.2 s")
        hw_params = replace(hw_params, ping_interval_s=args.ping_interval)
    if args.motor_duty and not args.pc_fake:
        if input_fn("Motor will run: drive wheels OFF the floor? type yes: ").strip().lower() != "yes":
            print("Not confirmed; nothing driven.")
            return 1
    run_dir = new_run_dir(args.out_base, args.label)
    hw = open_hardware(args.pc_fake, dry=not args.motor_duty, sensors=tuple(args.sensors), camera=False,
                       max_range_m=args.max_range_m, motor=bool(args.motor_duty), hw=hw_params)
    rec = RunRecorder(run_dir, clock=hw.clock, video=False,
                      metadata={"tool": "sonar_test", "args": vars(args), "truth_m": truth,
                                "hardware_params": vars(hw_params), "pc_fake": args.pc_fake,
                                "timestamp": "captured_at_s = time the ping was sent (sonar.py)"})
    hw.sonar = RecordingSonar(hw.sonar, rec)
    if hw.car is not None:
        hw.car = RecordingCarProxy(hw.car, rec, servo_duty_fn(args.pc_fake))
    try:
        record(hw, rec, list(args.sensors), args.seconds, args.motor_duty)
    except KeyboardInterrupt:
        print("\nCtrl+C")
    finally:
        hw.close()
        summary = rec.close()
    stats = analyze_rows(read_csv(run_dir / "ultrasonic.csv"), truth)
    (run_dir / "analysis.json").write_text(json.dumps(stats, indent=2) + "\n")
    _print(stats)
    print("dropped log rows:", summary.get("rows_dropped", {}).get("ultrasonic"))
    print("log:", run_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
