"""Offline sprint PID tuning on the repository's measured-track hypothesis."""
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path

from racing.fusion import sprint_wall_pd as profile
from racing.fusion.params import FusionParams, HardwareParams
from racing.fusion.sim import Arc, SimParams, Simulator, Straight


def track_segments():
    # feat/d2-local-raceline-v2:racing/simulation/measured_track.py
    top, side, bottom = .780, 3.128, 1.560
    lower_right, upper_right = .782, 1.564
    dx, dy = bottom - top, side - lower_right - upper_right
    angle = min(math.pi / 2, 2 * math.atan2(dx, dy))
    radius = dy / (2 * math.sin(angle))
    quarter = Arc(.380, math.pi / 2)
    connector = [Straight(dx - dy)] if dx > dy else []
    return [Straight(top), quarter, Straight(side), quarter, Straight(bottom),
            quarter, Straight(lower_right), Arc(radius, angle), *connector,
            Arc(radius, -angle), Straight(upper_right), quarter]


def tuning():
    return {name: value for name, value in vars(profile).items()
            if name.isupper() and type(value) in (float, int)}


def apply_tuning(parser, assignments):
    defaults = tuning()
    changes = {}
    for assignment in assignments:
        key, separator, value = assignment.partition("=")
        key = key.upper()
        if not separator or key not in defaults:
            parser.error(f"unknown tuning assignment {assignment!r}; use --list")
        try:
            number = type(defaults[key])(value)
        except ValueError:
            parser.error(f"invalid number in {assignment!r}")
        if not math.isfinite(number):
            parser.error(f"number must be finite in {assignment!r}")
        changes[key] = number
    return changes


DEFAULT_STEERING_DEG = math.degrees(FusionParams().vehicle.max_steering_rad)


def simulate(args, changes, trace=None):
    if not (30 <= args.width_cm <= 60 and 0 < args.side_angle_deg <= 90
            and 0 < args.max_steer_deg <= 60 and 0 < args.speed_mps <= 5 and abs(args.offset_cm) <= 40
            and abs(args.yaw_deg) <= 90 and 0 <= args.noise_cm <= 10
            and 0 < args.seconds <= 600 and 1 <= args.laps <= 20):
        raise ValueError("simulator parameters outside supported range")

    original = tuning()
    try:
        for key, value in changes.items():
            setattr(profile, key, value)
        p = profile.sprint_params()
        width = args.width_cm / 100
        p = replace(p, track=replace(p.track, width_m=width,
                    width_min_m=min(p.track.width_min_m, width),
                    width_max_m=max(p.track.width_max_m, width)))
        sim = SimParams(
            camera_enabled=False, seed=args.seed, max_speed_mps=args.speed_mps,
            max_steering_rad=math.radians(args.max_steer_deg),
            us_max_range_m=p.ultrasonic.max_range_m,
            us_cycle_s=3 * HardwareParams().ping_interval_s,
            min_moving_pwm=HardwareParams().min_moving_duty / 100,
            side_sensor_yaw_rad=math.radians(args.side_angle_deg),
            initial_lateral_m=args.offset_cm / 100, initial_yaw_rad=math.radians(args.yaw_deg),
            us_noise_m=args.noise_cm / 100,
        )
        runner = Simulator(sim, p, track_segments(), track_width_m=width)
        runner.controller = profile.SprintWallPD(runner.params)
        result = runner.run(laps=args.laps, max_time_s=args.seconds, trace=trace)
        settings = tuning()
    finally:
        for key in changes:
            setattr(profile, key, original[key])

    return result, settings, sim, runner.track


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="show editable sprint profile constants")
    parser.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    parser.add_argument("--width-cm", type=float, default=45)
    parser.add_argument("--side-angle-deg", type=float, default=60)
    parser.add_argument("--speed-mps", type=float, default=1.45, help="estimated speed at full PWM")
    parser.add_argument("--max-steer-deg", type=float, default=DEFAULT_STEERING_DEG)
    parser.add_argument("--offset-cm", type=float, default=0, help="initial offset, positive to the left")
    parser.add_argument("--yaw-deg", type=float, default=0, help="initial heading error, positive left")
    parser.add_argument("--noise-cm", type=float, default=.3)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--laps", type=int, default=3)
    parser.add_argument("--seconds", type=float, default=120)
    parser.add_argument("--json", type=Path, help="save result and effective settings")
    args = parser.parse_args(argv)
    if args.list:
        for key, value in tuning().items():
            print(f"{key}={value}")
        return
    changes = apply_tuning(parser, args.set)
    try:
        result, settings, sim, track = simulate(args, changes)
    except ValueError as exc:
        parser.error(str(exc))

    print(f"{result.stop_reason} | laps {result.laps_completed}/{args.laps} | "
          f"time {result.total_time_s:.2f} s | collisions {result.collisions} | "
          f"minimum clearance {100 * result.min_clearance_m:.1f} cm")
    print("lap times:", ", ".join(f"{lap:.2f} s" for lap in result.lap_times_s) or "-")
    print("control ticks:", ", ".join(f"{key}={value}" for key, value in result.mode_counts.items()))
    if args.json:
        args.json.write_text(json.dumps({
            "result": asdict(result), "tuning": settings, "simulation": asdict(sim),
            "track_width_m": track.width_m, "target_laps": args.laps, "timeout_s": args.seconds,
        }, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
