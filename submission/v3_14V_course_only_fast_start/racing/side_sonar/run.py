# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v3 - 14 V supply: course only v2, fast start on green (commit 24acb23, 2026-12-08)
# File    : racing/side_sonar/run.py
# Role    : Raspberry Pi entry point: sensors, motor, logging and the start sequence.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Raspberry Pi runner for side-sonar racing (left/right ultrasonic only).

    python3 -m racing.side_sonar.run                 # dry: sensors and decisions only, no motion
    python3 -m racing.side_sonar.run --drive --laps 3
    python3 -m racing.side_sonar.run --drive --from-line   # line -> red/green light -> racing

--from-line runs racing/course/line_tracing.main (B's downward line tracing, its own
servo centre 94 and its own options: anything this parser does not know is passed to it,
e.g. --curve-follow --recover-line). At the red light it sets the wheels along the tape;
on green it closes its camera and calls on_green(car, dry, tape_heading_rad) at once (no
blind GO sprint, motor stopped); racing then starts with the same Car, steered around this
config's servo centre (RecenteredCar), on the straight before C1 (first straight length
unknown). The racing launch (--launch-s, default 0.5 s here) replaces the sprint: max duty,
no corner detection, first turning by half the line stage's heading (cap 10 deg, the wheels
as set at the red light), ended early by the right wall, then holding a right-wall reading;
the first 5 pings are right only, then right, right, left.
Then normal course driving. Racing options are checked before the line stage starts.

Course only (the line stage already passed once): --from-green. The car is placed at the
light, aligned straight ahead. The racing set-up (imports, log files, sonar) is done first,
then line_tracing --wait-green only watches the light (no line following); on the first green
frame it hands the car over at once without stopping the camera (closed after the race), and
the motor goes to max duty before the first ping. Then the same 0.5 s launch at max duty
with no corner detection, but with the wheels centred (no turn, no right-wall holding), then
normal course driving. Pings alternate left/right. Without --from-line / --from-green the
launch is the same and starts after --start-delay.

Hardware comes from the existing team code (not redefined here):
    motor / servo  racing.course.line_tracing_low_mount.Car, opened with centre 85 deg
                   (--from-line: racing.course.line_tracing.Car from the line stage)
    ultrasonics    racing.fusion.sonar.UltrasonicReader, left (5, 6) and right (17, 27) only
Dry mode never drives the motor or the servo. --drive is required for motion.

Logs (git-ignored): logs/side_sonar/<time>/control.csv and meta.json.
Not validated on the real car.
"""
import argparse
import csv
import json
import math
import subprocess
import time
import types
from dataclasses import asdict, replace
from pathlib import Path

from racing.side_sonar.config import SideSonarConfig
from racing.side_sonar.controller import STOP, SideSonarController

CSV_FIELDS = ("t_s", "sensor", "status", "distance_m", "left_m", "right_m", "mode", "corner", "next_corner",
              "duty_pct", "steer", "servo_deg", "curvature", "lateral_m", "speed_est_mps", "event", "reason")


# Supply voltages accepted by --battery-v (12 V: the setup everything was tuned on, d9a8222).
BATTERY_V_RANGE = (11.0, 14.0)
DEFAULT_BATTERY_V = 14.0                 # 14 V course-only version (13 V version 6702a65: 13.0)
                                         # this copy of 4e2c3f8: faster start on green
TUNED_V = 12.0
# From this supply on (14 V) the straights are faster, so the S handover also comes earlier
# (operator's step 2, on top of s_unwind_curvature 0.7): the outer wall only has to pass
# 0.15 m (was 0.17) after a 40 deg (was 45) turn in C4. --tune still overrides these.
# Sim, S 80, 8 seeds: no difference to the default (the sim opens the outer side at once).
FAST_SUPPLY_V = 13.5
FAST_SUPPLY_TUNING = {"s_early_outer_m": 0.15, "s_early_min_turn_deg": 40.0}


def with_battery(cfg: SideSonarConfig, battery_v) -> SideSonarConfig:
    """Adapt a config tuned at TUNED_V to battery_v.

    The motor sees the mean voltage duty x supply. Corner, S and approach duties keep the
    speed they had at 12 V (duty x 12 / battery_v); straight_duty and max_duty stay as given
    (the extra voltage is for the straights). The speed model is told the supply.
    """
    if battery_v is None or battery_v == TUNED_V:
        return cfg
    k = TUNED_V / battery_v
    t = cfg.tuning
    tuning = replace(
        t, corner_duty=t.corner_duty * k, approach_duty=t.approach_duty * k,
        corner_duty_by_corner=(None if t.corner_duty_by_corner is None
                               else tuple(d * k for d in t.corner_duty_by_corner)))
    return replace(cfg, tuning=tuning, speed=replace(cfg.speed, battery_v=battery_v))


# Build the racing config from the options: duty overrides (--s-duty sets C4/C5, the S bend),
# --tune JSON fields, supply-voltage scaling (--battery-v;
# from 13.5 V also the earlier S handover) and the servo centre.
def build_config(args) -> SideSonarConfig:
    cfg = SideSonarConfig()
    t = cfg.tuning
    changes = {}
    if args.straight_duty is not None:
        changes["straight_duty"] = args.straight_duty
    if args.approach_duty is not None:
        changes["approach_duty"] = args.approach_duty
    if args.corner_duty is not None or args.s_duty is not None:
        corner = t.corner_duty if args.corner_duty is None else args.corner_duty
        base = t.corner_duty_by_corner or (t.corner_duty,) * len(cfg.course.order)
        s_duty = base[3] if args.s_duty is None else args.s_duty
        changes["corner_duty"] = corner
        changes["corner_duty_by_corner"] = tuple(
            s_duty if i in (3, 4) else (corner if args.corner_duty is not None else d) for i, d in enumerate(base))
    if args.max_duty is not None:
        changes["max_duty"] = args.max_duty
    if getattr(args, "battery_v", None) is not None and args.battery_v >= FAST_SUPPLY_V:
        changes.update(FAST_SUPPLY_TUNING)
    if args.tune:
        extra = json.loads(args.tune)
        unknown = sorted(set(extra) - set(asdict(t)))
        if unknown:
            raise SystemExit("unknown Tuning field(s): " + ", ".join(unknown))
        changes.update({k: tuple(v) if isinstance(v, list) else v for k, v in extra.items()})
    if changes:
        cfg = replace(cfg, tuning=replace(t, **changes))
    cfg = with_battery(cfg, getattr(args, "battery_v", None))
    return with_servo_center(cfg, args.servo_center)


# Model boundary (12/07 sweep, duties 80/60/85): 0/36 failures up to a 15 ms step, C5
# collisions from 20 ms. A slower real loop needs lower corner duties (70/50/80 holds to 20 ms).
LOOP_PERIOD_LIMIT_S = 0.015


def loop_period_summary(times):
    """Median and 95th-percentile step period of the control loop (seconds)."""
    steps = sorted(b - a for a, b in zip(times, times[1:]))
    if not steps:
        return None
    pick = lambda q: steps[min(len(steps) - 1, int(q * len(steps)))]
    return {"steps": len(steps), "median_s": pick(0.5), "p95_s": pick(0.95), "max_s": steps[-1]}


# Human-readable control-loop timing summary; warns when the median period is too long.
def loop_period_message(summary, limit_s=LOOP_PERIOD_LIMIT_S):
    if summary is None:
        return "loop period: no steps"
    text = (f"loop period: median {summary['median_s'] * 1000:.1f} ms, p95 {summary['p95_s'] * 1000:.1f} ms, "
            f"max {summary['max_s'] * 1000:.1f} ms over {summary['steps']} steps")
    if summary["median_s"] > limit_s:
        text += f"  WARNING: above {limit_s * 1000:.0f} ms, lower the corner duties (sim: 70/50/80)"
    return text


class LapTimer:
    """Lap times from the controller events of one run.

    A cancelled corner entry is dropped. Per lap it reports the start corner entry to
    the exit of the corner before it in the order (a flying, comparable segment) and,
    between consecutive laps, start corner entry to start corner entry."""

    # Lap timing from corner events; a lap starts at `start_corner` entry.
    def __init__(self, n_corners: int, start_corner: int = 1):
        self.start_corner = start_corner
        self.last_corner = (start_corner - 2) % n_corners + 1
        self.entries, self.exits = [], []     # (t, corner)
        self.current = None
        self.end_s = None

    # Record corner enter / exit / cancel events of one controller step.
    def update(self, t: float, event: str, corner: int) -> None:
        for token in event.split():
            if token.startswith("corner_cancel"):
                if self.entries:
                    self.entries.pop()
                self.current = None
            elif token == "corner_exit":
                if self.current is not None:
                    self.exits.append((t, self.current))
                self.current = None
            elif token == "corner_enter":
                self.entries.append((t, corner))
                self.current = corner

    # Per-lap times: first corner entry -> last corner exit, and entry -> next entry.
    def summary(self) -> dict:
        starts = [t for t, c in self.entries if c == self.start_corner]
        laps = []
        for i, t0 in enumerate(starts):
            closing = [t for t, c in self.exits if c == self.last_corner and t > t0]
            nxt = starts[i + 1] if i + 1 < len(starts) else None
            laps.append({
                "lap": i + 1,
                "corners_s": round(closing[0] - t0, 3) if closing and (nxt is None or closing[0] < nxt) else None,
                "lap_s": round(nxt - t0, 3) if nxt is not None else None})
        return {"laps": laps, "run_s": None if self.end_s is None else round(self.end_s, 3),
                "corners": [{"corner": c, "enter_s": round(t, 3)} for t, c in self.entries]}

    # Lap times formatted for the console.
    def message(self) -> str:
        s = self.summary()
        f = lambda v: "-" if v is None else f"{v:.2f}"
        first, last = self.start_corner, self.last_corner
        lines = [f"lap {x['lap']}: C{first} enter -> C{last} exit {f(x['corners_s'])} s, "
                 f"C{first} -> next C{first} {f(x['lap_s'])} s" for x in s["laps"]]
        lines.append(f"run (start -> end): {f(s['run_s'])} s")
        return "\n".join(lines)


# Commit hash of the running code for the log header (None outside a git checkout).
def git_sha():
    try:
        return subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, timeout=2).stdout.strip()
    except Exception:
        return None


LAUNCH_PING_PATTERN = ("right", "right", "left")
LAUNCH_RIGHT_ONLY_PINGS = 5              # the very first pings of the launch: right sensor only
# Same scale and cap as line_tracing.STOP_WHEEL_SCALE / STOP_WHEEL_MAX_DEG (wheels set at the red light).
# 2026-12-08: the full tape heading (17 deg) overshot; the tape still curves at the light.
LAUNCH_TURN_SCALE = 0.5
LAUNCH_TURN_MAX_RAD = math.radians(10)


def launch_turn(tape_heading_rad):
    """Launch turn (left positive) from the line stage's tape heading (positive: tape leans right)."""
    if tape_heading_rad is None or not math.isfinite(tape_heading_rad):
        return 0.0
    turn = -LAUNCH_TURN_SCALE * tape_heading_rad
    return max(-LAUNCH_TURN_MAX_RAD, min(LAUNCH_TURN_MAX_RAD, turn))

# Sanity window for --servo-center: wider than any centre used so far (85..94), narrow enough
# to catch a typo such as 9.1 or 910.
SERVO_CENTER_RANGE = (80.0, 100.0)


def with_servo_center(cfg: SideSonarConfig, center_deg) -> SideSonarConfig:
    """Return cfg with the servo centre replaced (None keeps the config value)."""
    if center_deg is None:
        return cfg
    return replace(cfg, servo=replace(cfg.servo, center_deg=center_deg))


def check_line_constants(cfg: SideSonarConfig, line):
    """The Car class clips and maps with its own constants; they must match this config."""
    problems = []
    if line.STEER_DIR != cfg.servo.direction:
        problems.append(f"STEER_DIR {line.STEER_DIR} != config {cfg.servo.direction}")
    if tuple(line.SERVO_LIMIT) != tuple(cfg.servo.limit_deg):
        problems.append(f"SERVO_LIMIT {line.SERVO_LIMIT} != config {cfg.servo.limit_deg}")
    return problems


class RecenteredCar:
    """A line-stage Car (fixed module centre) steered around this config's servo centre.

    line_tracing.Car maps steer s to SERVO_CENTER + STEER_DIR * STEER_RANGE * s with module
    constants; racing wants center_deg + direction * range_deg * u. Solve for s.
    """

    # Wrap the line stage's Car so that racing steer values are re-mapped from
    # this config's servo centre and range to the line stage's own.
    def __init__(self, car, line, servo):
        self.car = car
        if hasattr(car, "duty_scale"):
            car.duty_scale = 1.0        # racing duties are already adapted to the supply (with_battery)
        self.scale = (servo.direction * servo.range_deg) / (line.STEER_DIR * line.STEER_RANGE)
        self.shift = (servo.center_deg - line.SERVO_CENTER) / (line.STEER_DIR * line.STEER_RANGE)

    # Steer with racing units, converted to the wrapped Car's units.
    def steer(self, u):
        return self.car.steer(self.scale * u + self.shift)

    # Pass motor duty through unchanged.
    def drive(self, duty):
        return self.car.drive(duty)


def preflight(args):
    """Config, controller and Car-constant checks (raises SystemExit); returns the config."""
    cfg = build_config(args)
    try:
        SideSonarController(cfg, start_corner=args.start_corner)     # validates the config
    except ValueError as exc:
        raise SystemExit(f"racing config: {exc}")
    from racing.course import line_tracing as line
    problems = check_line_constants(cfg, line)
    if problems:
        raise SystemExit("config does not match the line-stage Car code: " + "; ".join(problems))
    return cfg


def prepare(args, handed: bool, tape_heading_rad=None) -> types.SimpleNamespace:
    """The slow part of the racing start: imports, Car-constant checks, git, log files, sonar.

    --from-green calls this before waiting at the light, so green only starts the loop."""
    cfg = build_config(args)
    from racing.fusion.params import HardwareParams
    from racing.fusion.sonar import UltrasonicReader
    if handed:
        from racing.course import line_tracing as line
    else:
        from racing.course import line_tracing_low_mount as line
    problems = check_line_constants(cfg, line)
    if problems:
        raise SystemExit("config does not match the Car code: " + "; ".join(problems))
    hw = replace(HardwareParams(), ping_interval_s=args.ping_interval)
    folder = Path(args.log_dir) / time.strftime("%Y%m%d-%H%M%S")
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "meta.json").write_text(json.dumps({
        "tool": "side_sonar.run", "dry": not args.drive, "args": vars(args), "git_sha": git_sha(),
        "config": asdict(cfg), "ping_interval_s": hw.ping_interval_s, "from_line": args.from_line,
        "from_green": args.from_green,
        "tape_heading_deg": None if tape_heading_rad is None else math.degrees(tape_heading_rad),
        "validated_on_car": False}, indent=1, default=str))
    print("log:", folder, "dry:", not args.drive, "servo centre:", cfg.servo.center_deg, "deg", flush=True)
    t = cfg.tuning
    print(f"supply {cfg.speed.battery_v:g} V: duty straight {t.straight_duty:.1f} approach {t.approach_duty:.1f} "
          f"corners {', '.join(f'{d:.1f}' for d in (t.corner_duty_by_corner or (t.corner_duty,)))} "
          f"max {t.max_duty:.1f}", flush=True)
    import RPi.GPIO as GPIO
    log_file = (folder / "control.csv").open("w", newline="")
    writer = csv.DictWriter(log_file, fieldnames=CSV_FIELDS)
    writer.writeheader()
    try:
        GPIO.setmode(GPIO.BCM)
        sonar = UltrasonicReader(GPIO, {"left": hw.left_pins, "right": hw.right_pins}, hw, cfg.sensors.max_range_m)
    except BaseException:
        log_file.close()
        raise
    return types.SimpleNamespace(cfg=cfg, line=line, hw=hw, folder=folder, log_file=log_file,
                                 writer=writer, sonar=sonar)


def release(prep, dry):
    """Close what prepare() opened when racing never started (no green)."""
    prep.log_file.close()
    if dry:
        prep.sonar.close()      # a real car's GPIO.cleanup() (line stage) also frees the sonar pins


def run(args, car=None, line_dry=None, tape_heading_rad=None, prep=None) -> str:
    """Race. car: the open Car from the line stage (on_green hand-off), not closed here.
    prep: from prepare(), done before the light (--from-green); otherwise prepared here."""
    own_car = car is None
    dry = not args.drive
    if not own_car and bool(line_dry) != dry:
        raise RuntimeError(f"line stage dry={line_dry} but racing dry={dry}")
    if prep is None:
        prep = prepare(args, not own_car, tape_heading_rad)
    cfg, line, folder, log_file, writer = prep.cfg, prep.line, prep.folder, prep.log_file, prep.writer
    controller = SideSonarController(cfg, start_corner=args.start_corner,
                                     finish_after_corners=len(cfg.course.order) * args.laps if args.laps else None,
                                     finish_straight_s=args.finish_straight_s,
                                     first_straight_m=args.first_straight_m, launch_s=args.launch_s,
                                     launch_turn_rad=launch_turn(tape_heading_rad),
                                     launch_straight=not args.from_line)   # course only: straight
    sonar = prep.sonar
    step_times = []
    timer = LapTimer(len(cfg.course.order), args.start_corner)
    end = "exception"
    try:
        if own_car:
            car = line.Car(dry, cfg.servo.center_deg, cfg.servo.range_deg)
        else:
            # The line stage steers around its own centre; racing uses this config's.
            car = RecenteredCar(car, line, cfg.servo)
        if own_car:
            car.steer(0.0)                        # a handed Car keeps the line stage's wheel angle
            car.drive(0)
            if args.start_delay > 0:              # after GO: start at once
                time.sleep(args.start_delay)
        elif args.from_green and args.launch_s > 0:
            car.steer(0.0)                        # straight launch: go now, before the first ping
            car.drive(cfg.tuning.max_duty)
        latest = {"left": None, "right": None}
        start = time.monotonic()
        names = ("left", "right")
        k = 0
        while True:
            # Launch holds the right wall: right only for the first pings, then right, right,
            # left; otherwise alternate.
            if args.from_line and controller.launching(time.monotonic()):
                if k < LAUNCH_RIGHT_ONLY_PINGS:
                    name = "right"
                else:
                    name = LAUNCH_PING_PATTERN[(k - LAUNCH_RIGHT_ONLY_PINGS) % len(LAUNCH_PING_PATTERN)]
            else:
                name = names[k % 2]
            k += 1
            sample = sonar.read(name)
            latest[name] = sample
            now = time.monotonic()
            step_times.append(now)
            d = controller.step(now, latest["left"], latest["right"])
            servo = car.steer(d.steer)
            car.drive(d.duty_pct if d.mode != STOP else 0)
            left, right = latest["left"], latest["right"]
            writer.writerow({
                "t_s": round(now - start, 4), "sensor": name, "status": sample.status.value,
                "distance_m": sample.distance_m, "left_m": left.distance_m if left else None,
                "right_m": right.distance_m if right else None, "mode": d.mode, "corner": d.corner,
                "next_corner": d.next_corner, "duty_pct": d.duty_pct, "steer": round(d.steer, 4),
                "servo_deg": servo, "curvature": round(d.curvature, 4),
                "lateral_m": None if d.lateral_m is None else round(d.lateral_m, 4),
                "speed_est_mps": round(controller.speed_est, 3), "event": d.event, "reason": d.reason})
            if d.event:
                timer.update(now - start, d.event, d.corner)
                print(f"{now - start:7.2f}s {d.event} corner={d.corner} next={d.next_corner} {d.reason}", flush=True)
            if d.mode == STOP:
                end = "controller: " + d.reason
                timer.end_s = now - start
                break
            if now - start > args.max_run_s:
                end = "max_run_s"
                break
    except KeyboardInterrupt:
        end = "ctrl-c"
    finally:
        try:
            if car is not None:
                car.drive(0)
                car.steer(0.0)
        finally:
            log_file.close()
            if car is not None and own_car:
                car.close()        # also calls GPIO.cleanup() for a real (not dry) car
                                   # (from the line stage: its own finally closes the Car)
            if sonar is not None and dry:
                sonar.close()
    if timer.end_s is None and step_times:
        timer.end_s = step_times[-1] - start
    (folder / "laps.json").write_text(json.dumps(dict(timer.summary(), end=end), indent=1))
    print(timer.message(), flush=True)
    print(loop_period_message(loop_period_summary(step_times)), flush=True)
    print("end:", end, "corners:", controller.corners_done, "log:", folder, flush=True)
    return end


# Command-line options of the runner; unknown options are passed on to the line stage.
def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Side-sonar racing on the Pi (dry unless --drive).",
                                 allow_abbrev=False)    # unknown options go to the line stage
    ap.add_argument("--drive", action="store_true", help="enable motor and servo output")
    ap.add_argument("--laps", type=int, default=3, help="stop after this many laps (0 = no lap limit)")
    ap.add_argument("--start-corner", type=int, default=1, help="first corner ahead of the car (1..6)")
    ap.add_argument("--first-straight-m", type=float, default=None,
                    help="rough distance from the start to the first corner "
                         "(default: unknown, no distance-based logic until the first corner)")
    ap.add_argument("--finish-straight-s", type=float, default=0.5,
                    help="keep driving this long after the last corner before stopping")
    ap.add_argument("--max-run-s", type=float, default=120.0)
    ap.add_argument("--tune", help='other Tuning fields as JSON, e.g. \'{"corner_feedforward": 2.6}\'')
    ap.add_argument("--start-delay", type=float, default=1.0)
    ap.add_argument("--straight-duty", type=float, default=None)
    ap.add_argument("--approach-duty", type=float, default=None)
    ap.add_argument("--corner-duty", type=float, default=None, help="C1, C2, C3, C6 duty")
    ap.add_argument("--s-duty", type=float, default=None, help="C4 and C5 (S bend) duty")
    ap.add_argument("--max-duty", type=float, default=None)
    ap.add_argument("--battery-v", type=float, default=DEFAULT_BATTERY_V,
                    help=f"motor supply (V), default {DEFAULT_BATTERY_V:g}. Corner, S and approach duties are given as at "
                         "12 V and scaled by 12/V; straight and max duty are not. From 13.5 V the S handover "
                         "comes earlier. Backups: 12 V = d9a8222, 13 V = bd7dd89")
    ap.add_argument("--servo-center", type=float, default=None,
                    help="straight-ahead servo angle (deg), default 85 (config); allowed 80..100")
    ap.add_argument("--ping-interval", type=float, default=0.010,
                    help="minimum time between pings (s); E1 2026-12-07: 0.010 with L/R alternation is clean")
    ap.add_argument("--log-dir", default="logs/side_sonar")
    ap.add_argument("--from-line", action="store_true",
                    help="start with the line-tracing and traffic-light stage, race on green")
    ap.add_argument("--from-green", action="store_true",
                    help="course only: wait at the light with the line stage's camera (no line following), "
                         "race on green with a straight launch")
    ap.add_argument("--launch-s", type=float, default=None,
                    help="seconds at max duty once racing starts, no corner detection (default 0.5). "
                         "With --from-line right after green, holding the right wall; otherwise "
                         "straight with the wheels centred")
    args, line_args = ap.parse_known_args(argv)
    if line_args and not args.from_line:
        ap.error("unrecognized arguments: " + " ".join(line_args))
    args.line_args = line_args
    if args.from_line and args.from_green:
        ap.error("--from-line and --from-green are exclusive")
    if args.launch_s is None:
        args.launch_s = 0.5
    if not 0 <= args.launch_s <= 2:
        ap.error("launch-s must be 0..2 s")
    if args.laps < 0 or args.max_run_s <= 0 or args.ping_interval <= 0:
        ap.error("laps >= 0, max-run-s > 0 and ping-interval > 0 required")
    if not BATTERY_V_RANGE[0] <= args.battery_v <= BATTERY_V_RANGE[1]:
        ap.error("battery-v must be within %g..%g V" % BATTERY_V_RANGE)
    if args.servo_center is not None and not SERVO_CENTER_RANGE[0] <= args.servo_center <= SERVO_CENTER_RANGE[1]:
        ap.error("servo-center must be within %g..%g deg" % SERVO_CENTER_RANGE)
    return args


def line_argv(args):
    """Arguments for line_tracing.main: dry unless --drive, the supply, then the pass-through."""
    return (([] if args.drive else ["--dry"]) + ["--battery-v", f"{args.battery_v:g}"]
            + (["--wait-green"] if args.from_green else []) + list(args.line_args))


# Entry point. Without --from-line / --from-green: race directly. --from-green (fast start): all slow
# racing set-up (prepare) is done before the light, then the line stage only waits for green and its
# GO callback starts racing at once. --from-line: line stage first, then racing from its GO callback.
def main(argv=None, line_main=None):
    args = parse_args(argv)
    if not (args.from_line or args.from_green):
        run(args)
        return
    preflight(args)                              # fail before the line stage, not at GO
    if line_main is None:
        from racing.course.line_tracing import main as line_main
    ends = []
    if args.from_green:
        prep = prepare(args, True)               # all slow set-up before the light
        try:
            line_main(argv=line_argv(args),
                      on_green=lambda car, dry, heading=None: ends.append(run(args, car, dry, heading, prep)))
        finally:
            if not ends:
                release(prep, not args.drive)
    else:
        line_main(argv=line_argv(args),
                  on_green=lambda car, dry, heading=None: ends.append(run(args, car, dry, heading)))
    if not ends:
        print("line stage ended without GO: no racing", flush=True)


if __name__ == "__main__":
    main()
