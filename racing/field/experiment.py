"""Racing Experiment Runner: preflight -> missing measurements -> dry run -> practice runs -> analysis.

On the Raspberry Pi, from the repository root (the OPERATOR runs it; it asks
before anything moves):

    python3 -m racing.field.experiment                       # full flow, profile slow-08
    python3 -m racing.field.experiment --profile base-08     # 34 % cap (needs speed / coast at 34 %)
    python3 -m racing.field.experiment --dry                 # sensors + dry race only, motor/servo never driven
    python3 -m racing.field.experiment --resume              # continue the latest session
    python3 -m racing.field.experiment --record-video        # also record the camera (not used for control)
    python3 -m racing.field.experiment --dry --camera-control --record-video  # evaluate camera fusion without outputs
    python3 -m racing.field.experiment status                # measurements, checks, profiles
    python3 -m racing.field.experiment analyze <run folder>  # analysis.json / run_report.md / merged.csv
    python3 -m racing.field.experiment observe <run folder> --laps 2 --collisions 0 --note "..."

On a PC:  python3 -m racing.field.experiment --pc-fake   (fake world, automatic answers,
works on a COPY of the measurement file inside the session folder).

Flow (each step is stored in logs/field/sessions/<id>/state.json; --resume skips done steps):
    Phase 0  environment, git, GPIO / pins, disk, battery + track, measurements (measured vs estimate),
             sensor wiring, steering (wheels lifted), motor direction + PWM 0, Ctrl+C stop
    Phase 1  only what the chosen profile still lacks: ultrasonic cycle, front range, minimum duty,
             speed + coast at the cap duty, circles at +/-1.0 (profiles *-10 only)
    gate     checks + measurement blockers + profile blockers; nothing drives with a blocker
    Phase 2  dry race (B's race loop + FusionController + supervisor, outputs off), summary, type GO
    Phase 3  practice run(s) with the profile, motor 0 on every exit
    Phase 5  analysis per run, operator observations (laps / collisions are never guessed)

Safety: checks.* become true only after the step passed AND the operator
confirmed it (with evidence in check_log). The measurement file is backed up
before every write. Parameters are never changed automatically from the
analysis. This is a PRACTICE tool (it asks questions between runs); official
runs use B's run_course without any input after the start.
"""
import argparse
import ast
import contextlib
import hashlib
import json
import os
import platform
import shutil
import sys
import time
import traceback
from dataclasses import asdict, replace
from pathlib import Path
from typing import Callable, Optional

from racing.field import analysis
from racing.field import measurements as M
from racing.field import profiles as P
from racing.field.hardware import open_hardware
from racing.field.hooks import RecordingCarProxy, RecordingSonar, servo_duty_fn
from racing.field.recorder import RunRecorder, git_info, new_run_dir, read_csv

DEFAULT_MEASUREMENTS = Path("config/field_measurements.json")
DEFAULT_BASE = Path("logs/field/sessions")
SENSORS = ("left", "front", "right")
MAX_RUN_S_LIMIT = 120.0
SIDE_OK_RATE_MIN = 0.9          # side walls must answer this often in the corridor (sonar-cycle)
RANGE_OK_RATE_MIN = 0.95
RANGE_TOL_M = 0.05
SPEED_MAX_DRIVE_S = 8.0         # drive_test's own limit; a slow duty needs the time to reach 0.8 m

# Next action shown when a step fails.
NEXT = {
    "preflight": "fix the listed environment problem and start again",
    "wiring": "check trigger/echo wires against params.py (left 5/6, front 23/24, right 17/27) and repeat",
    "steer": "fix SERVO_CENTER / STEER_DIR in line_tracing_low_mount.py (B) or the linkage, then --resume",
    "motor": "check motor wiring / DIR pin; wheels must spin forward; then --resume",
    "ctrl-c": "repeat and press Ctrl+C while the wheels spin; if the motor does not stop, do NOT race",
    "sonar-cycle": "put the car in the corridor (both walls within 40 cm) and --resume",
    "sonar-range": "check the board / angle, or use a shorter --range-target-m, then --resume",
    "min-duty": "check battery, wall distance (>= 1.2 m) and front sensor, then --resume",
    "speed": "cut_reason drive_time_limit: start closer (2.0 m); front_sensor_lost: flat wall perpendicular to the "
             "car; then --resume",
    "circle": "more free floor (>= 1.5 m around), then --resume; or use a *-08 profile",
    "dry": "look at the dry-run summary (sensors / loop) and fix that first",
}
CHECK_STEP = {"sensor_wiring_verified": "wiring", "steering_direction_verified": "steer",
              "motor_direction_verified": "motor", "safety_stop_verified": "ctrl-c",
              "min_moving_duty_measured": "min-duty", "stop_distance_measured": "speed"}


class Failed(Exception):
    pass


def now_iso() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def sha256(path: Path) -> Optional[str]:
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16]
    except OSError:
        return None


def set_path(data: dict, dotted: str, value) -> None:
    keys = dotted.split(".")
    for key in keys[:-1]:
        data = data.setdefault(key, {})
    data[keys[-1]] = value


# ---------------------------------------------------------------------------
# Operator interface (automatic answers in --pc-fake and tests)
# ---------------------------------------------------------------------------

class UI:
    def __init__(self, auto: bool, input_fn: Callable = input, echo: Callable = print, script=None):
        self.auto, self.input_fn, self.echo = auto, input_fn, echo
        self.script = dict(script or {})

    def ask(self, question: str, key: str = "", fake: str = "y") -> str:
        if self.auto:
            answer = str(self.script.get(key, fake))
            self.echo(f"{question} [pc-fake: {answer}]")
            return answer
        return self.input_fn(question + " ").strip()

    def yes(self, question: str, key: str = "", fake: str = "y") -> bool:
        return self.ask(question + " [y/n]", key, fake).lower() == "y"

    def enter(self, text: str, key: str = "") -> None:
        self.ask(text + " [Enter]", key, "")

    def typed(self, question: str, word: str, key: str = "") -> bool:
        return self.ask(f"{question} - type {word} to continue, anything else stops:", key, word) == word

    def number(self, question: str, key: str = "", fake=None, optional: bool = False) -> Optional[float]:
        for _ in range(5):
            text = self.ask(question + (" (Enter = unknown)" if optional else ""), key,
                            "" if fake is None else fake)
            if not text and optional:
                return None
            try:
                return float(text)
            except ValueError:
                if self.auto:
                    return None
                self.echo("  please enter a number")
        raise Failed(f"no number given for: {question}")


# ---------------------------------------------------------------------------
# Session state and measurement file
# ---------------------------------------------------------------------------

class Session:
    def __init__(self, root: Path, state: dict):
        self.root, self.state = Path(root), state

    @classmethod
    def create(cls, base: Path, info: dict) -> "Session":
        root = new_run_dir(base, "session" + ("-pcfake" if info.get("pc_fake") else ""))
        state = {"id": root.name, "created": now_iso(), "steps": {}, "runs": [], **info}
        s = cls(root, state)
        s.save()
        return s

    @classmethod
    def load(cls, base: Path, which: str) -> "Session":
        if which == "latest":
            found = sorted(p for p in Path(base).glob("*/state.json"))
            if not found:
                raise Failed(f"no session in {base} to resume")
            root = found[-1].parent
        else:
            root = Path(which) if Path(which).exists() else Path(base) / which
        return cls(root, json.loads((root / "state.json").read_text()))

    def save(self) -> None:
        tmp = self.root / "state.json.tmp"
        tmp.write_text(json.dumps(self.state, indent=2, ensure_ascii=False, default=str) + "\n")
        os.replace(tmp, self.root / "state.json")

    def done(self, name: str) -> bool:
        return self.state["steps"].get(name, {}).get("status") in ("done", "reused")

    def mark(self, name: str, status: str, detail=None) -> None:
        self.state["steps"][name] = {"status": status, "t": now_iso(), "detail": detail}
        self.save()

    def run_dir(self, label: str) -> Path:
        return new_run_dir(self.root, label)


class Store:
    """The measurement file. Real runs: config/field_measurements.json (backup before each write).
    --pc-fake: a copy inside the session folder (the real file is never touched)."""

    def __init__(self, path: Path, note: str):
        self.path, self.note = Path(path), note
        self.backups = []

    def load(self) -> dict:
        return M.load(self.path)

    def save(self, data: dict, why: str) -> Optional[Path]:
        backup = None
        if self.path.exists():
            stamp = time.strftime("%Y%m%d_%H%M%S")
            backup = self.path.with_name(f"{self.path.stem}.backup-{stamp}{self.path.suffix}")
            n = 1
            while backup.exists():
                backup = self.path.with_name(f"{self.path.stem}.backup-{stamp}_{n}{self.path.suffix}")
                n += 1
            shutil.copy2(self.path, backup)
            self.backups.append(str(backup))
        data.setdefault("update_log", []).append({"t": now_iso(), "why": why, "backup": str(backup) if backup else None,
                                                  "by": self.note})
        tmp = self.path.with_name(self.path.name + ".tmp")
        tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
        os.replace(tmp, self.path)
        return backup


# ---------------------------------------------------------------------------
# Context
# ---------------------------------------------------------------------------

class Ctx:
    def __init__(self, args, ui: UI, session: Session, store: Store, echo=print):
        self.args, self.ui, self.session, self.store, self.echo = args, ui, session, store, echo
        self.pc_fake = bool(session.state.get("pc_fake"))
        self.data = store.load()

    @property
    def profile(self) -> P.Profile:
        return P.PROFILES[self.session.state["profile"]]

    def source_text(self, what: str) -> str:
        if self.pc_fake:
            return f"not verified: PC-FAKE rehearsal value (not vehicle data), session {self.session.state['id']}"
        return f"measured {now_iso()[:10]} (experiment session {self.session.state['id']}): {what}"

    def save(self, why: str) -> None:
        backup = self.store.save(self.data, why)
        self.echo(f"  saved {self.store.path}" + (f" (backup {backup})" if backup else ""))

    def set_check(self, key: str, evidence: dict) -> None:
        self.data.setdefault("checks", {})[key] = True
        self.data.setdefault("check_log", []).append({
            "check": key, "value": True, "t": now_iso(), "session": self.session.state["id"],
            "operator": self.session.state.get("operator"), "pc_fake": self.pc_fake, "evidence": evidence})
        self.save(f"checks.{key} = true (step passed and operator confirmed)")

    def clear_check(self, key: str, why: str) -> None:
        if self.data.get("checks", {}).get(key) is True:
            self.data["checks"][key] = False
            self.data.setdefault("check_log", []).append({"check": key, "value": False, "t": now_iso(),
                                                          "session": self.session.state["id"], "why": why})
            self.save(f"checks.{key} = false ({why})")

    def hardware_kwargs(self, fake_front_m: float = 2.5, **kw) -> dict:
        if self.pc_fake:
            kw.pop("hw", None)
            kw["front_m"] = fake_front_m
        return kw

    @contextlib.contextmanager
    def opened(self, label: str, dry: bool, sensors=(), motor: bool = True, max_range_m: float = 3.0,
               fake_front_m: float = 2.5, hw_params=None, extra_meta=None):
        """One hardware owner per step: open, record, then motor 0 -> camera -> sonar -> GPIO cleanup."""
        run_dir = self.session.run_dir(label)
        hw = open_hardware(self.pc_fake, **self.hardware_kwargs(fake_front_m, dry=dry, sensors=tuple(sensors),
                                                                 camera=False, max_range_m=max_range_m,
                                                                 motor=motor, hw=hw_params))
        meta = {"tool": "experiment", "step": label, "session": self.session.state["id"], "pc_fake": self.pc_fake,
                "dry": dry, "battery_v": self.session.state.get("battery_v"),
                "track_id": self.session.state.get("track_id")}
        meta.update(extra_meta or {})
        rec = RunRecorder(run_dir, clock=hw.clock, video=False, metadata=meta)
        try:
            if hw.sonar is not None:
                hw.sonar = RecordingSonar(hw.sonar, rec)
            if hw.car is not None:
                hw.car = RecordingCarProxy(hw.car, rec, servo_duty_fn(self.pc_fake))
            yield hw, rec, run_dir
        except BaseException as error:
            rec.event("abort", f"{type(error).__name__}: {error}")
            raise
        finally:
            try:
                hw.close()
            finally:
                rec.close()

    def step(self, name: str, fn) -> bool:
        self.echo(f"\n== {name} ==")
        try:
            ok, detail = fn(self)
        except KeyboardInterrupt:
            self.session.mark(name, "interrupted")
            raise
        except Exception as error:            # includes drive_test.Abort / Failed
            ok, detail = False, {"error": f"{type(error).__name__}: {error}"}
            if not isinstance(error, Failed) and type(error).__name__ != "Abort":
                detail["traceback"] = traceback.format_exc(limit=4)
        self.session.mark(name, "done" if ok else "failed", detail)
        if not ok:
            self.echo(f"[{name}] FAILED: {(detail or {}).get('error')}")
            self.echo(f"  next: {NEXT.get(name.split(':')[0], 'see the log')}")
        return ok


# ---------------------------------------------------------------------------
# Phase 0: preflight
# ---------------------------------------------------------------------------

def line_pins(path: Path = M.LINE_FILE) -> dict:
    """DIR_PIN, PWM_PIN, SERVO_PIN as written in the line code (tuple assignment, parsed)."""
    out = {}
    try:
        tree = ast.parse(Path(path).read_text())
    except (OSError, SyntaxError):
        return out
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            target = node.targets[0]
            names = [target] if isinstance(target, ast.Name) else list(getattr(target, "elts", []))
            try:
                values = ast.literal_eval(node.value)
            except ValueError:
                continue
            values = values if isinstance(values, tuple) and len(names) > 1 else (values,)
            for n, v in zip(names, values):
                if isinstance(n, ast.Name) and n.id in ("DIR_PIN", "PWM_PIN", "SERVO_PIN"):
                    out[n.id] = v
    return out


def env_checks(pc_fake: bool, record_video: bool, base: Path) -> dict:
    from racing.fusion.params import HardwareParams
    blockers, warnings, info = [], [], {"python": sys.version.split()[0], "platform": platform.platform()}
    model = ""
    try:
        model = Path("/proc/device-tree/model").read_text(errors="ignore").strip("\x00\n ")
    except OSError:
        pass
    info["board"] = model or "not a Raspberry Pi"
    info["git"] = git_info()
    if info["git"].get("dirty"):
        warnings.append("git working tree has uncommitted changes (recorded with every run)")
    if not pc_fake:
        if "Raspberry Pi" not in model:
            blockers.append("not a Raspberry Pi: use --pc-fake on a PC")
        for module, why in (("RPi.GPIO", "GPIO"), ("cv2", "line code import"), ("numpy", "line code import")):
            try:
                __import__(module)
            except Exception as error:
                blockers.append(f"cannot import {module} ({why}): {error}")
        if record_video:
            try:
                __import__("picamera2")
            except Exception as error:
                warnings.append(f"picamera2 not importable ({error}): video will fail, racing is not affected")
    Path(base).mkdir(parents=True, exist_ok=True)
    free_gb = shutil.disk_usage(base).free / 1e9
    info["disk_free_gb"] = round(free_gb, 2)
    if free_gb < 0.5:
        blockers.append(f"only {free_gb:.2f} GB free on the log disk")
    elif free_gb < 2.0:
        warnings.append(f"{free_gb:.2f} GB free on the log disk (video needs about 0.1 GB per minute)")
    hw = HardwareParams()
    pins = {"left": hw.left_pins, "front": hw.front_pins, "right": hw.right_pins}
    info["ultrasonic_pins_bcm"] = pins
    motor = line_pins()
    info["motor_servo_pins_bcm"] = motor
    blockers += [f"params: {p}" for p in hw.problems(require_front=True)]
    if motor and set(motor.values()) != set(hw.reserved_pins):
        blockers.append(f"line code pins {motor} differ from HardwareParams.reserved_pins {hw.reserved_pins}")
    return {"blockers": blockers, "warnings": warnings, "info": info}


class Lock:
    """One runner (one GPIO owner) at a time."""

    def __init__(self, base: Path):
        self.path = Path(base) / ".experiment.lock"

    def acquire(self) -> Optional[str]:
        if self.path.exists():
            try:
                pid = int(self.path.read_text().strip())
                os.kill(pid, 0)
                if pid != os.getpid():
                    return f"another experiment runner is active (pid {pid}); stop it first"
            except (ValueError, ProcessLookupError):
                pass
            except PermissionError:
                return f"lock {self.path} held by another user"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(str(os.getpid()))
        return None

    def release(self) -> None:
        with contextlib.suppress(OSError):
            self.path.unlink()


def provenance(text) -> str:
    if not text:
        return "?"
    t = str(text).lower()
    if "pc-fake" in t:
        return "FAKE"
    if t.startswith("measured"):
        return "measured"
    if "pending" in t:
        return "pending"
    if any(k in t for k in ("derived", "estimate", "verify", "extrapolat", "preliminary", "expected")):
        return "estimate"
    if "spec" in t or "code" in t:
        return "code/spec"
    return "other"


def measurement_overview(data: dict, steer_limit: float) -> list:
    sources = data.get("sources", {})
    lines = []
    for key in ("vehicle.wheelbase_m", "vehicle.body_length_m", "vehicle.body_width_m", "vehicle.max_width_m",
                "vehicle.rear_axle_to_front_bumper_m", "vehicle.rear_axle_to_body_front_m",
                "motor.min_moving_duty_pct", "ultrasonic.cycle_period_s", "ultrasonic.read_ms_p95",
                "ultrasonic.max_range_m", "track.width_m", "camera.lens_x_m"):
        value = M.get(data, key)
        src = sources.get(key)
        lines.append(f"  {key:38s} {'null' if value is None else value!s:>10}  "
                     f"[{'missing' if value is None else provenance(src)}]")
    smap = M.steering_map(data, steer_limit)
    for side in ("left", "right"):
        wheel, how = smap.side_max(side)
        lines.append(f"  steering {side:5s} at Car.steer {'-' if side == 'left' else '+'}{steer_limit:g}"
                     f"{'':14s} {'null' if wheel is None else round(wheel, 4)!s:>10}  [{how}]")
    for row in M.get(data, "motor.speed_table") or []:
        if row.get("speed_mps") or row.get("coast_stop_m"):
            lines.append(f"  speed_table {row['duty_pct']:g} %{'':22s} v={row.get('speed_mps')} m/s "
                         f"coast={row.get('coast_stop_m')} m  [{provenance(row.get('source', 'measured'))}]")
    for key, value in (data.get("checks") or {}).items():
        last = next((e for e in reversed(data.get("check_log", [])) if e.get("check") == key), None)
        lines.append(f"  checks.{key:31s} {value!s:>10}" + (f"  (last {last['t']}, session {last.get('session')})"
                                                           if last else ""))
    return lines


# ---------------------------------------------------------------------------
# Phase 0 hardware checks (each returns ok, evidence)
# ---------------------------------------------------------------------------

def _medians(hw, names, rounds: int = 10) -> dict:
    import statistics
    values = {n: [] for n in names}
    for _ in range(rounds):
        for n in names:
            s = hw.sonar.read(n)
            if s.status.value == "ok":
                values[n].append(s.distance_m)
    return {n: (round(statistics.median(v), 3) if len(v) >= rounds // 2 else None) for n, v in values.items()}


def step_wiring(ctx: Ctx):
    results = {}
    with ctx.opened("wiring", dry=True, sensors=SENSORS, motor=False) as (hw, rec, _):
        for name in SENSORS:
            if hw.fake:                                   # rehearsal: board in front of one sensor
                w = hw.world
                w.left_m, w.right_m = (0.10 if name == "left" else 1.0), (0.10 if name == "right" else 1.0)
                w.front_m = (0.10 if name == "front" else 1.0) + hw.sonar.sensor_x_m
            ctx.ui.enter(f"Hold a flat board about 10 cm in front of the {name.upper()} sensor only "
                         "(nothing within 40 cm of the other two)", key=f"wiring-{name}")
            med = _medians(hw, SENSORS)
            others = [o for o in SENSORS if o != name]
            ok = (med[name] is not None and med[name] <= 0.20
                  and all(med[o] is None or med[o] >= med[name] + 0.10 for o in others))
            results[name] = {"medians_m": med, "ok": ok}
            rec.event("wiring", {"board_at": name, **results[name]})
            ctx.echo(f"  board at {name}: " + ", ".join(f"{k}={v}" for k, v in med.items()) +
                     ("  OK" if ok else "  MISMATCH"))
    if not all(r["ok"] for r in results.values()):
        bad = [n for n, r in results.items() if not r["ok"]]
        raise Failed(f"sensor did not see the board where expected: {bad} (swapped or broken wiring?)")
    return True, results


def step_steer(ctx: Ctx):
    from racing.field import drive_test
    with ctx.opened("steer-check", dry=False, motor=True) as (hw, rec, _):
        res = drive_test.steer_check(hw, rec, ctx.ui.auto, ctx.ui.input_fn, limit=ctx.profile.steer_limit)
    ok = res["steering_direction_ok"] and res["centre_ok"] and not res["binding"]
    if not ok:
        raise Failed(f"steering check: sign ok {res['steering_direction_ok']}, centre ok {res['centre_ok']}, "
                     f"binding at {res['binding']}")
    return True, res


def step_motor(ctx: Ctx):
    from racing.field import drive_test
    duty = ctx.args.bench_duty
    with ctx.opened("motor-bench", dry=False, motor=True) as (hw, rec, _):
        res = drive_test.bench(hw, rec, [duty], 1.5, ctx.ui.auto, ctx.ui.input_fn)
    answer = res["bench"][0]
    if answer["spin_forward"] != "y":
        raise Failed(f"wheels did not spin forward at {duty} % (answer {answer['spin_forward']!r})")
    ctx.echo(f"  PWM 0 -> wheels stopped after about {answer['stop_after_zero_s']} s (PWM 0 is not an "
             "instant stop; the coast distance is measured in step 'speed')")
    return True, res


def ctrl_c_test(hw, rec, ui: UI, duty: float, window_s: float = 6.0) -> dict:
    ui.enter(f"Wheels still lifted. The motor runs at {duty:g} % for up to {window_s:g} s: press Ctrl+C "
             "while it spins", key="ctrl-c")
    pressed = False
    start = hw.clock()
    try:
        hw.car.steer(0)
        hw.car.drive(duty)
        rec.event("ctrlc_test_start", {"duty": duty})
        while hw.clock() - start < window_s:
            hw.sleep(0.05)
            if ui.auto and hw.clock() - start > 0.5:
                raise KeyboardInterrupt          # rehearsal: simulated key press
    except KeyboardInterrupt:
        pressed = True
    finally:
        hw.car.drive(0)
        rec.event("ctrlc_test_end", {"pressed": pressed, "after_s": round(hw.clock() - start, 3)})
    return {"pressed": pressed, "after_s": round(hw.clock() - start, 3)}


def step_ctrl_c(ctx: Ctx):
    with ctx.opened("ctrl-c", dry=False, motor=True) as (hw, rec, _):
        res = ctrl_c_test(hw, rec, ctx.ui, ctx.args.bench_duty)
    if not res["pressed"]:
        raise Failed("Ctrl+C was not pressed within the window (motor stopped by the time limit)")
    if not ctx.ui.yes("Did the wheels stop (motor off) right after Ctrl+C?", key="ctrl-c-stopped"):
        raise Failed("operator: motor did not stop after Ctrl+C")
    return True, res


def _reusable(ctx: Ctx, key: str, last: Optional[dict]) -> bool:
    """A steering check done at a smaller limit does not cover this profile's limit."""
    if key != "steering_direction_verified" or last is None:
        return True
    done_at = ((last.get("evidence") or {}).get("limit"))
    return done_at is None or done_at >= ctx.profile.steer_limit - 1e-9


def run_check(ctx: Ctx, name: str, key: str, fn, lift: bool = False) -> bool:
    if ctx.session.done(name):
        ctx.echo(f"[{name}] done earlier in this session")
        return True
    last = next((e for e in reversed(ctx.data.get("check_log", [])) if e.get("check") == key), None)
    if (ctx.data.get("checks") or {}).get(key) is True and not _reusable(ctx, key, last):
        ctx.echo(f"[{name}] earlier check was at Car.steer +/-{last['evidence']['limit']}; profile needs "
                 f"+/-{ctx.profile.steer_limit:g}: checking again")
    elif (ctx.data.get("checks") or {}).get(key) is True:
        when = f"{last['t']} (session {last.get('session')})" if last else "earlier (no check_log entry)"
        if ctx.ui.yes(f"[{name}] checks.{key} was confirmed {when}. Nothing changed since then (wiring, servo "
                      "horn/linkage, motor, battery/ESC)? Reuse it", key=f"reuse-{name}"):
            ctx.session.mark(name, "reused", {"from": last})
            return True
    if lift:
        ctx.ui.enter(f"[{name}] wheels OFF the floor (car on a stand)", key=f"lift-{name}")
    ok = ctx.step(name, fn)
    if not ok:
        ctx.clear_check(key, f"step {name} failed")
        return False
    if ctx.ui.yes(f"[{name}] passed. Record checks.{key} = true", key=f"confirm-{name}"):
        ctx.set_check(key, ctx.session.state["steps"][name]["detail"])
        return True
    ctx.echo(f"[{name}] not confirmed: checks.{key} stays false")
    ctx.session.mark(name, "failed", {"error": "operator did not confirm"})
    return False


# ---------------------------------------------------------------------------
# Phase 1: measurements (only what the profile lacks)
# ---------------------------------------------------------------------------

def step_sonar_cycle(ctx: Ctx):
    from racing.field import sonar_test
    ctx.ui.enter("Car in the track corridor (both side walls within 40 cm), front clear >= 1 m, motor off. "
                 "Recording all three sensors for 10 s", key="sonar-cycle")
    with ctx.opened("sonar-cycle", dry=True, sensors=SENSORS, motor=False) as (hw, rec, run_dir):
        sonar_test.record(hw, rec, list(SENSORS), 10.0, 0)
    stats = sonar_test.analyze_rows(read_csv(run_dir / "ultrasonic.csv"))
    (run_dir / "analysis.json").write_text(json.dumps(stats, indent=2) + "\n")
    for side in ("left", "right"):
        if stats.get(side, {}).get("ok_rate", 0) < SIDE_OK_RATE_MIN:
            raise Failed(f"{side} wall answered {stats.get(side, {}).get('ok_rate')} of the time "
                         f"(< {SIDE_OK_RATE_MIN}): place the car in the corridor")
    cycle = max(s["period_p95_s"] for s in stats.values() if s.get("period_p95_s") is not None)
    read_p95 = max(s["read_ms_p95"] for s in stats.values() if s.get("read_ms_p95") is not None)
    values = {"ultrasonic.cycle_period_s": round(cycle, 4), "ultrasonic.read_ms_p95": round(read_p95, 2),
              "ultrasonic.timeout_rate": round(max(s["timeout_rate"] for s in stats.values()), 4),
              "ultrasonic.invalid_rate": round(max(s["invalid_rate"] for s in stats.values()), 4)}
    for key, value in values.items():
        set_path(ctx.data, key, value)
        ctx.data.setdefault("sources", {})[key] = ctx.source_text(
            f"3 sensors read in the race order, worst sensor P95, {run_dir.name}")
    ctx.save("sonar-cycle measured")
    ctx.echo("  " + json.dumps(values))
    return True, {"values": values, "run_dir": str(run_dir)}


def step_sonar_range(ctx: Ctx):
    from racing.field import sonar_test
    target = ctx.args.range_target_m
    ctx.ui.enter(f"Flat board (>= 30x30 cm) {target:g} m straight ahead of the FRONT sensor face (tape-measured), "
                 "nothing else in the beam. Recording 5 s", key="sonar-range")
    with ctx.opened("sonar-range", dry=True, sensors=("front",), motor=False, max_range_m=target + 0.5,
                    fake_front_m=target) as (hw, rec, run_dir):
        if hw.fake:
            hw.world.front_m = target + hw.sonar.sensor_x_m
        sonar_test.record(hw, rec, ["front"], 5.0, 0)
    stats = sonar_test.analyze_rows(read_csv(run_dir / "ultrasonic.csv"), {"front": target})
    (run_dir / "analysis.json").write_text(json.dumps(stats, indent=2) + "\n")
    s = stats.get("front", {})
    if s.get("ok_rate", 0) < RANGE_OK_RATE_MIN or s.get("bias_m") is None or abs(s["bias_m"]) > RANGE_TOL_M:
        raise Failed(f"front at {target} m: ok_rate {s.get('ok_rate')}, bias {s.get('bias_m')} m "
                     f"(need >= {RANGE_OK_RATE_MIN} and |bias| <= {RANGE_TOL_M})")
    set_path(ctx.data, "ultrasonic.max_range_m", target)
    ctx.data.setdefault("sources", {})["ultrasonic.max_range_m"] = ctx.source_text(
        f"front ok_rate {s['ok_rate']:.3f}, bias {s['bias_m']:+.3f} m at a {target} m board ({run_dir.name}); "
        "used as reader range and as the supervisor's reliable range")
    ctx.save("sonar-range measured")
    return True, {"stats": s, "run_dir": str(run_dir)}


def confirm_existing(ctx: Ctx, key: str, text: str) -> bool:
    """A value exists but its check is false: the operator may confirm it (evidence = their answer)."""
    if not ctx.ui.yes(f"{text} Was it measured on THIS car with the current motor / battery? Record "
                      f"checks.{key} = true", key=f"existing-{key}", fake="n"):
        return False
    ctx.set_check(key, {"operator_confirmed_existing_value": text})
    return True


def step_min_duty(ctx: Ctx):
    from racing.field import drive_test
    from racing.fusion.params import HardwareParams
    moved = []
    for i in (1, 2):
        ctx.ui.enter(f"Min-duty ramp {i}/2: car on the floor facing a wall 1.5-3 m ahead, path clear, hand ready",
                     key=f"min-duty-{i}")
        with ctx.opened(f"min-duty-{i}", dry=False, sensors=("front",)) as (hw, rec, _):
            res = drive_test.min_duty(hw, rec, HardwareParams(), 18.0, 36.0, 1.0, 0.5, 0.6, 0.03,
                                      ctx.ui.auto, ctx.ui.input_fn)
        moved.append(res["min_duty"]["moved_at_duty"])
    if any(m is None for m in moved):
        raise Failed(f"no motion up to 36 % in a ramp: {moved}")
    value = max(moved)                                   # conservative: the higher start duty
    if not ctx.ui.yes(f"Ramps started moving at {moved} %. Both clean (straight, no contact)? Record "
                      f"min_moving_duty_pct = {value:g}", key="confirm-min-duty"):
        raise Failed("operator did not confirm the ramps")
    set_path(ctx.data, "motor.min_moving_duty_pct", value)
    ctx.data.setdefault("sources", {})["motor.min_moving_duty_pct"] = ctx.source_text(
        f"two ramps 18-36 % (+1 %/0.5 s), moved 3 cm at {moved} %, max taken")
    ctx.set_check("min_moving_duty_measured", {"ramps_moved_at": moved})
    return True, {"moved_at": moved, "min_moving_duty_pct": value}


def step_speed(ctx: Ctx, duty: float):
    from racing.field import drive_test
    results = []
    for i in (1, 2):
        ctx.ui.enter(f"Speed/coast {duty:g} % run {i}/2: flat wall 2.0-2.5 m ahead (perpendicular), soft stop "
                     "block, straight path; PWM 0 at 0.8 m from the wall", key=f"speed-{i}")
        with ctx.opened(f"speed-d{duty:g}-{i}", dry=False, sensors=("front",), fake_front_m=1.9) as (hw, rec, d):
            drive_test.constant_run(hw, rec, duty, 0.8, SPEED_MAX_DRIVE_S, 3.0, ctx.ui.auto, ctx.ui.input_fn)
        a = drive_test.analyze_run(d)
        results.append(a)
        ctx.echo("  " + json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in a.items()
                                    if k in ("speed_mps", "coast_stop_m", "cut_reason", "error", "warning")}))
    rows = [r for r in drive_test.summarize(results) if abs(r["duty_pct"] - duty) < 1e-9]
    if not rows or not rows[0].get("speed_mps") or not rows[0].get("coast_stop_m"):
        raise Failed("no valid run: " + "; ".join(str(r.get("error") or r.get("warning")) for r in results))
    row = rows[0]
    if not ctx.ui.yes(f"{duty:g} %: speed {row['speed_mps']} m/s, coast {row['coast_stop_m']} m from "
                      f"{row['runs']} valid run(s). Runs clean (straight, stopped before the block)? Record",
                      key="confirm-speed"):
        raise Failed("operator did not confirm the runs")
    table = [r for r in (M.get(ctx.data, "motor.speed_table") or []) if abs(r.get("duty_pct", -1) - duty) > 1e-9]
    row["source"] = ctx.source_text(f"{row['runs']} constant-duty runs, longest coast kept")
    table.append(row)
    set_path(ctx.data, "motor.speed_table", sorted(table, key=lambda r: r["duty_pct"]))
    ctx.set_check("stop_distance_measured", {"duty_pct": duty, "row": row})
    return True, {"row": row, "runs": [r.get("run_dir") for r in results]}


def step_circle(ctx: Ctx, cmd: float):
    from racing.fusion import steering_circle
    servo = M.servo_mapping(ctx.data)
    duty, seconds = ctx.args.circle_duty, ctx.args.circle_seconds
    ctx.ui.enter(f"Circle at Car.steer {cmd:+g} (servo requested {servo.requested(cmd):g}, applied "
                 f"{servo.applied(cmd):g} deg), {duty:g} % for {seconds:g} s: large flat floor, >= 1.5 m free "
                 "around the car, mark the rear-axle centre on opposite sides", key=f"circle{cmd:+g}")
    with ctx.opened(f"circle{cmd:+g}", dry=False) as (hw, rec, _):
        steering_circle.drive_circle(hw.car, cmd, duty, seconds, sleep=hw.sleep, echo=ctx.echo)
    turn = ctx.ui.ask("Which way did the car turn? [left/right]", key=f"circle{cmd:+g}-turn",
                      fake="left" if cmd < 0 else "right").lower()
    diameter_mm = ctx.ui.number("Rear-axle circle DIAMETER in mm", key=f"circle{cmd:+g}-diameter",
                                fake="1000" if cmd < 0 else "880", optional=True)
    if turn not in ("left", "right") or not diameter_mm or diameter_mm <= 0:
        raise Failed(f"circle {cmd:+g}: turn {turn!r}, diameter {diameter_mm}")
    tests = ctx.data.setdefault("steering", {}).setdefault("circle_tests", [])
    entry = next((t for t in tests if t.get("car_steer_cmd") is not None and abs(t["car_steer_cmd"] - cmd) < 1e-9),
                 None)
    if entry is None:
        entry = {"car_steer_cmd": cmd}
        tests.append(entry)
    entry.update(servo_deg=servo.requested(cmd), observed_turn=turn, diameter_m=round(diameter_mm / 1000, 4),
                 rear_axle_radius_m=round(diameter_mm / 2000, 4), duty_pct=duty,
                 source=ctx.source_text(f"circle DIAMETER {diameter_mm:g} mm at {duty:g} %, servo requested "
                                        f"{servo.requested(cmd):g} -> applied {servo.applied(cmd):g} deg"))
    ctx.save(f"circle test Car.steer {cmd:+g}")
    if turn != ("left" if cmd < 0 else "right"):
        raise Failed(f"Car.steer {cmd:+g} turned {turn}: steering sign wrong (stored; driving is blocked)")
    return True, {"car_steer": cmd, "turn": turn, "diameter_mm": diameter_mm}


def phase1(ctx: Ctx) -> bool:
    dry = ctx.args.dry
    prof = ctx.profile
    if M.get(ctx.data, "ultrasonic.cycle_period_s") is None and not ctx.step("sonar-cycle", step_sonar_cycle):
        return False
    if M.get(ctx.data, "ultrasonic.max_range_m") is None and not ctx.step("sonar-range", step_sonar_range):
        return False
    if dry:
        ctx.echo("--dry: motion measurements skipped (min-duty, speed, circle)")
        return True
    checks = ctx.data.get("checks") or {}
    if M.get(ctx.data, "motor.min_moving_duty_pct") is None:
        if not ctx.step("min-duty", step_min_duty):
            return False
    elif checks.get("min_moving_duty_measured") is not True and not confirm_existing(
            ctx, "min_moving_duty_measured", f"motor.min_moving_duty_pct = {M.get(ctx.data, 'motor.min_moving_duty_pct')}."):
        if not ctx.step("min-duty", step_min_duty):
            return False
    for duty in P.duties_to_measure(ctx.data, prof):
        if not ctx.step(f"speed:{duty:g}", lambda c, d=duty: step_speed(c, d)):
            return False
    if not prof.name.startswith("target-") and (ctx.data.get("checks") or {}).get("stop_distance_measured") is not True:
        cap = P.slow_duty(ctx.data) if prof.duty == "slow" else float(prof.duty)
        row = M.coast_row_at(M.get(ctx.data, "motor.speed_table") or [], cap) if cap else None
        if row is None or not confirm_existing(ctx, "stop_distance_measured",
                                               f"speed_table {row['duty_pct']} %: coast {row['coast_stop_m']} m."):
            target = cap or float(prof.duty if prof.duty != "slow" else 30)
            if not ctx.step(f"speed:{target:g}", lambda c, d=target: step_speed(c, d)):
                return False
    smap = M.steering_map(ctx.data, prof.steer_limit)
    if smap.max_steering_rad() is None:
        for side, cmd in (("left", -prof.steer_limit), ("right", prof.steer_limit)):
            if smap.side_max(side)[1] in ("measured", "interpolated"):
                continue
            if not ctx.step(f"circle:{cmd:+g}", lambda c, x=cmd: step_circle(c, x)):
                return False
    return True


# ---------------------------------------------------------------------------
# Gate, dry run and practice runs
# ---------------------------------------------------------------------------

def gate(data: dict, profile: str, dry: bool):
    res = P.resolve(data, profile)
    rep = M.check(data, res.profile.steer_limit)
    pilot = data.get("target_pilot", {}).get("kind") == "post-repair-estimate-v1"
    opted_in = profile.startswith("target-") and os.environ.get("ME203_TARGET_TUNE_FILE") and pilot
    blockers = [f"checks.{k} is not true (step '{CHECK_STEP.get(k, k)}')" for k in rep["open_checks"]
                if not (opted_in and k == "stop_distance_measured")]
    if pilot and not opted_in:
        blockers.append("pilot estimates must only be used with explicit target_tune run")
    blockers += rep["blocking"] + res.blockers
    warnings = res.warnings + rep["warnings"]
    if opted_in:
        warnings.append("PILOT ONLY: post-repair speed/coast are estimates, not verified stop measurements; independent supervisor retained.")
    return res, blockers, warnings


def dry_params(res):
    """Dry run without the measurements needed for driving: placeholders, outputs stay off."""
    from racing.field.supervisor import SupervisorParams
    if res.supervisor is None:
        res.supervisor = SupervisorParams(front_stop_m=res.fusion.speed.front_stop_m, v_max_mps=0.5,
                                          front_reliable_range_m=None)
        res.notes.append("DRY ONLY: supervisor v_max 0.5 m/s placeholder (speed not measured)")
    return res


def camera_perception(data, fixed_pitch=False, sonar_fusion=False):
    """Default fixed calibration; explicitly opted-in bounded sonar correction."""
    import math
    from racing.fusion.params import PerceptionParams, BoundaryParams
    c = data.get("camera", {})
    keys = ("height_m", "tilt_deg", "vfov_deg", "lens_x_m", "lens_y_m")
    if any(c.get(k) is None for k in keys):
        raise Failed("camera-control needs camera geometry: " + ", ".join(keys))
    p = PerceptionParams(height_m=float(c["height_m"]), tilt_rad=math.radians(c["tilt_deg"]),
                         vfov_rad=math.radians(c["vfov_deg"]), lens_x_m=float(c["lens_x_m"]),
                         lens_y_m=float(c["lens_y_m"]), estimate_roll_height=False,
                         estimate_pitch_from_front=False, estimate_pitch=not fixed_pitch)
    if sonar_fusion:
        front = data.get("ultrasonic",{}).get("front",{})
        x = front.get("x_m")
        if x is None or front.get("yaw_deg") != 0:
            raise Failed("camera sonar fusion requires front sensor x_m and yaw_deg=0")
        delta=float(x)-p.lens_x_m
        if not math.isfinite(delta) or not -.10<=delta<=.15:
            raise Failed("camera sonar fusion: invalid front sensor to lens offset")
        p=replace(p,front_sensor_ahead_of_lens_m=delta,
                  estimate_pitch=True,estimate_pitch_from_front=True,
                  estimate_roll_height=True,max_pitch_change_rad=math.radians(.8),
                  max_roll_rad=math.radians(1.),height_frac_range=(.90,1.10),
                  pitch_alpha=.20,calib_alpha=.05)
    issues = p.problems() + BoundaryParams().problems()
    if issues:
        raise Failed("camera-control: " + "; ".join(issues))
    return p


def camera_factory(ctx: Ctx, clock):
    if not (ctx.args.record_video or getattr(ctx.args, "camera_control", False)):
        return None
    if ctx.pc_fake:
        from racing.field.hardware import FakeCamera, RealClock
        return lambda: FakeCamera(RealClock(), period_s=1 / 30)

    def open_picam():
        from racing.course import line_tracing_low_mount as line
        return line.PiCam()
    return open_picam


def race_once(ctx: Ctx, res, dry: bool, max_run_s: float, label: str) -> tuple:
    from racing.field import race_session
    store_path = ctx.store.path
    prev = ctx.session.state["runs"][-1] if ctx.session.state["runs"] else None
    fixed_pitch = getattr(ctx.args, "camera_fixed_pitch", False)
    sonar_fusion=False
    if res.profile.name.startswith("target-") and os.environ.get("ME203_TARGET_TUNE_FILE"):
        from racing.field.target_tune import load_tuning
        sonar_fusion=load_tuning(os.environ["ME203_TARGET_TUNE_FILE"]).camera_sonar_fusion
    perception = camera_perception(ctx.data, fixed_pitch=fixed_pitch,
                                   sonar_fusion=sonar_fusion) if getattr(ctx.args, "camera_control", False) else None
    if perception is not None and sonar_fusion:
        ctx.echo("  experimental camera/sonar fusion: bounded pose correction (racing only)")
    elif perception is not None and fixed_pitch:
        ctx.echo("  experimental camera pitch: fixed at measured resting calibration (racing only)")
    lookahead = getattr(ctx.args, "camera_lookahead_m", None)
    if perception is not None and lookahead is not None:
        res.fusion.steering = replace(res.fusion.steering, lookahead_m=lookahead)
        ctx.echo(f"  experimental camera lookahead: {lookahead:.2f} m")
    side_near = getattr(ctx.args, "camera_side_near_m", None)
    if perception is not None and side_near is not None:
        res.fusion.corner = replace(res.fusion.corner, side_near_m=side_near)
        ctx.echo(f"  experimental side-wall steering threshold: {side_near:.2f} m")
    first_corner_trial = getattr(ctx.args, "first_corner_trial", False)
    if first_corner_trial and (perception is None or res.profile.name != "slow-08" or res.hw.max_duty > 30):
        raise Failed("C1 trial requires existing measured slow-08 <=30% and camera")
    strategy_shadow = getattr(ctx.args, "strategy_shadow", False)
    if strategy_shadow and (perception is None or res.profile.name != "slow-08" or res.hw.max_duty > 30):
        raise Failed("strategy shadow requires camera and measured slow-08 <=30%")
    diff = P.param_diff(res.fusion, res.hw)
    meta = {"tool": "experiment", "mode": "practice", "session": ctx.session.state["id"], "dry": dry,
            "pc_fake": ctx.pc_fake, "profile": res.summary(), "battery_v": ctx.session.state.get("battery_v"),
            "track_id": ctx.session.state.get("track_id"), "operator": ctx.session.state.get("operator"),
            "measurements_file": str(store_path), "measurements_sha256": sha256(store_path),
            "measurements": ctx.data, "fusion_params": asdict(res.fusion), "hardware_params": asdict(res.hw),
            "supervisor_params": asdict(res.supervisor), "param_diff_from_b_defaults": diff,
            "camera_control": perception is not None,
            "strategy_shadow": strategy_shadow,
            "first_corner_trial": first_corner_trial and not dry,
            "perception_params": asdict(perception) if perception is not None else None,
            "changed_since_previous_run": _changes(prev, diff, sha256(store_path)),
            "frame_orientation": "as captured by PiCam (pipelines rotate by 180 deg)"}
    run_dir = ctx.session.run_dir(label)
    hw = open_hardware(ctx.pc_fake, **ctx.hardware_kwargs(2.5, dry=dry, sensors=SENSORS, camera=False,
                                                          max_range_m=res.fusion.ultrasonic.max_range_m,
                                                          motor=True, hw=res.hw))
    rec = RunRecorder(run_dir, metadata=meta, clock=hw.clock, video=bool(ctx.args.record_video),
                      video_every=ctx.args.video_every)
    end = {"end_reason": "not started"}
    try:
        hw.car = RecordingCarProxy(hw.car, rec, servo_duty_fn(ctx.pc_fake))
        end = race_session.run_race(hw, res, rec, run_dir, dry, max_run_s, camera_factory(ctx, hw.clock),
                                    echo=ctx.echo, **({"perception": perception} if perception is not None else {}),
                                    **({"strategy_shadow": True} if strategy_shadow else {}),
                                    **({"first_corner_trial": True} if first_corner_trial and not dry else {}))
    except Exception as error:             # motor already 0 (run_race finally); report and keep the session
        end = {"end_reason": f"exception: {type(error).__name__}: {error}"}
        ctx.echo(traceback.format_exc(limit=6))
    finally:
        try:
            hw.close()
        finally:
            rec.close({"end": end, "mode": "practice"})
    a = analysis.write(run_dir)
    ctx.session.state["runs"].append({"run_dir": str(run_dir), "dry": dry, "profile": res.profile.name,
                                      "end_reason": end.get("end_reason"), "param_diff": diff,
                                      "measurements_sha256": sha256(store_path), "t": now_iso()})
    ctx.session.save()
    return run_dir, end, a


def _changes(prev: Optional[dict], diff: dict, sha: Optional[str]) -> dict:
    if prev is None:
        return {"note": "first run of the session"}
    out = {}
    for key in sorted(set(prev.get("param_diff", {})) | set(diff)):
        before = prev.get("param_diff", {}).get(key, {}).get("run", "B default")
        after = diff.get(key, {}).get("run", "B default")
        if before != after:
            out[key] = {"before": before, "after": after}
    if prev.get("measurements_sha256") != sha:
        out["measurements_file"] = {"before": prev.get("measurements_sha256"), "after": sha}
    return out


def print_summary(ctx: Ctx, a: dict, end: dict) -> None:
    ctx.echo(f"  end: {end.get('end_reason')}")
    for name, s in (a.get("sensors") or {}).items():
        ctx.echo(f"  {name:5s} ok {s['ok_rate']:.3f} timeout {s['timeout_rate']:.3f} invalid {s['invalid_rate']:.3f} "
                 f"max bad run {s['max_consecutive_bad']} period {s['period_s']}")
    ctx.echo(f"  control period: {a.get('control_period_s')}")
    ctx.echo(f"  left/right skew: {a.get('lr_skew_s')}")
    ctx.echo(f"  stop reasons: {a.get('stop_reasons', {}).get('entries')}  modes: {a.get('modes')}")
    ctx.echo(f"  duty applied: {a.get('duty_applied_pct')}  raised to min duty: {a.get('duty_floor_raised_steps')} steps"
             f"  steering saturated: {a.get('steer_saturation')}")
    for c in a.get("candidates") or []:
        ctx.echo(f"  candidate (not applied): {c}")


def dry_problems(a: dict) -> list:
    out = []
    for name, s in (a.get("sensors") or {}).items():
        if name != "front" and s["ok_rate"] < 0.8:
            out.append(f"{name}: ok rate {s['ok_rate']:.2f} in the dry run")
        bad = s["max_consecutive_fault"] if name == "front" else s["max_consecutive_bad"]
        if bad >= 4:
            out.append(f"{name}: {bad} bad readings in a row")
    p95 = (a.get("control_period_s") or {}).get("p95")
    if p95 and p95 > 0.25:
        out.append(f"control period P95 {p95:.3f} s > 0.25 s")
    if not a.get("control_steps"):
        out.append("no control steps recorded")
    return out


def dry_start_problems(modes, end_reason, priority=False):
    """Require start evidence from the selected controller, not another mode."""
    accepted = (("PRIORITY_STRAIGHT", "PRIORITY_PREPARE") if priority else
                ("US_ONLY", "TARGET_STRAIGHT", "TARGET_CRUISE",
                 "TARGET_DIRECT_STRAIGHT", "CAMERA_FUSED_STRAIGHT", "TARGET_IMAGE_EXIT"))
    if end_reason != "max_run_s" or sum(modes.get(m, 0) for m in accepted) < 10:
        label = "Priority" if priority else "V2"
        return [f"{label} start not verified: align car in a straight, centred corridor and repeat dry run"]
    return []


def phase_race(ctx: Ctx) -> int:
    args = ctx.args
    ctx.data = ctx.store.load()
    res, blockers, warnings = gate(ctx.data, ctx.profile.name, args.dry)
    ctx.echo("\n== gate ==")
    for line in res.notes:
        ctx.echo(f"  note: {line}")
    for line in warnings:
        ctx.echo(f"  warning: {line}")
    for line in blockers:
        ctx.echo(f"  BLOCKER: {line}")
    if blockers and not args.dry:
        ctx.echo("Practice runs blocked. Fix the blockers above (steps can be repeated with --resume).")
        ctx.session.mark("gate", "failed", {"blockers": blockers})
        return 2
    ctx.session.mark("gate", "done" if not blockers else "dry-only", {"blockers": blockers, "warnings": warnings})
    if blockers:
        res = dry_params(res)
        ctx.echo("--dry: blockers do not stop a dry run (outputs off); placeholders are labelled DRY ONLY")

    # Phase 2: dry run
    ctx.echo(f"\n== Phase 2: dry run ({args.dry_seconds:g} s, motor and servo OFF) ==")
    ctx.ui.enter("Car in the corridor (wheels may stay on the floor: nothing is driven)", key="dry-start")
    run_dir, end, a = race_once(ctx, res, True, args.dry_seconds, "dry")
    print_summary(ctx, a, end)
    problems = dry_problems(a)
    hybrid = os.environ.get("ME203_SIDE_TURN") in ("3", "4", "5")
    if os.environ.get("ME203_SIDE_TURN") in ("2", "3", "4", "5"):
        modes = a.get("modes", {})
        priority = False
        if os.environ.get("ME203_SIDE_TURN") == "5" and os.environ.get("ME203_TARGET_TUNE_FILE"):
            from racing.field.target_tune import load_tuning
            priority = load_tuning(os.environ["ME203_TARGET_TUNE_FILE"]).priority_control
        problems.extend(dry_start_problems(modes, end.get("end_reason"), priority))
    if getattr(args, "camera_control", False):
        guidance = end.get("camera_guidance", {})
        camera = end.get("camera", {})
        if end.get("end_reason") != "max_run_s":
            problems.append("camera-control dry run did not finish normally: " + str(end.get("end_reason")))
        if not camera.get("thread_finished") or camera.get("error"):
            problems.append("camera worker failed: " + str(camera))
        if guidance.get("usable_rate", 0) < 0.9 or guidance.get("usable", 0) < 10:
            problems.append("camera guidance usable in fewer than 90% of control steps or fewer than 10 steps")
        modes = a.get("modes", {})
        fused = sum(n for mode, n in modes.items() if mode.startswith(("FUSION", "CAMERA_ONLY")))
        if not hybrid and (fused < 10 or fused / max(1, sum(modes.values())) < 0.8):
            problems.append("camera-guided controller modes in fewer than 80% of dry steps or fewer than 10 steps")
        # A stationary camera may consistently request a turn on a bend, but
        # opposing large commands in the same stationary run are not acceptable.
        import csv
        command_path = run_dir / "command.csv"
        if command_path.exists():
            with command_path.open(newline="") as stream:
                steer = [float(r["car_steer"]) for r in csv.DictReader(stream) if r.get("car_steer")]
            if steer:
                ctx.echo(f"  stationary steer range: {min(steer):+.3f} .. {max(steer):+.3f}")
                if min(steer) <= -0.5 and max(steer) >= 0.5:
                    problems.append("unstable stationary camera steering: strong commands in both directions")
        else:
            problems.append("camera-control dry run missing command.csv")
    for p in problems:
        ctx.echo(f"  DRY PROBLEM: {p}")
    ctx.session.mark("dry", "done" if not problems else "failed", {"run_dir": str(run_dir), "problems": problems})
    ctx.echo(f"  log: {run_dir}")
    if args.dry:
        ctx.echo("--dry: no practice run. Report: " + str(run_dir / "run_report.md"))
        return 0
    if problems:
        ctx.echo(f"next: {NEXT['dry']}")
        return 2

    # Phase 3: practice runs
    n = 0
    while True:
        n += 1
        if n > 1:
            ctx.data = ctx.store.load()
            res, blockers, _ = gate(ctx.data, ctx.profile.name, False)
            if blockers:
                ctx.echo("Blocked before run %d: %s" % (n, "; ".join(blockers)))
                return 2
            if not ctx.pc_fake:
                ctx.session.state["battery_v"] = ctx.ui.number("Battery voltage now (V)?", key="battery")
        ctx.echo(f"\n== Phase 3: practice run {n} (profile {res.profile.name}, cap {res.duty_cap:g} %, "
                 f"max {args.max_run_s:g} s, front stop {res.fusion.speed.front_stop_m} m) ==")
        prompt = ("C1 experiment ONLY: previous confirmed race start, left-turn direction, clear track, operator ready to stop"
                  if getattr(args,"first_corner_trial",False) else "Car at the start, track clear, someone ready to pick it up")
        if not ctx.ui.typed(prompt, "GO", key="go"):
            ctx.echo("Not started.")
            return 0
        run_dir, end, a = race_once(ctx, res, False, args.max_run_s, f"race{n}")
        print_summary(ctx, a, end)
        laps = ctx.ui.number("Laps completed (operator count)", key="laps", optional=True)
        collisions = ctx.ui.number("Collisions / wall contacts (operator count)", key="collisions", optional=True)
        note = ctx.ui.ask("Note (Enter = none)", key="note", fake="")
        analysis.observe(run_dir, None if laps is None else int(laps),
                         None if collisions is None else int(collisions), note)
        analysis.write(run_dir)
        ctx.echo(f"  report: {run_dir / 'run_report.md'}")
        if getattr(args,"first_corner_trial",False):
            return 0  # exactly one bounded trial per invocation
        if not ctx.ui.yes("Another practice run with the same profile?", key="again", fake="n"):
            return 0


# ---------------------------------------------------------------------------
# Main flow
# ---------------------------------------------------------------------------

def run_flow(ctx: Ctx) -> int:
    args, st = ctx.args, ctx.session.state
    ctx.echo(f"session {st['id']} ({ctx.session.root}), profile {st['profile']}, "
             f"{'PC-FAKE ' if ctx.pc_fake else ''}{'DRY ' if args.dry else ''}measurements {ctx.store.path}")
    ctx.echo("\n== Phase 0: preflight ==")
    env = env_checks(ctx.pc_fake, args.record_video or getattr(args, "camera_control", False), ctx.session.root)
    st["env"] = env["info"]
    for line in env["warnings"]:
        ctx.echo(f"  warning: {line}")
    ctx.echo("  " + json.dumps({k: env["info"][k] for k in ("board", "disk_free_gb", "ultrasonic_pins_bcm",
                                                              "motor_servo_pins_bcm")}))
    ctx.echo(f"  git {env['info']['git'].get('commit', '')[:10]} dirty={env['info']['git'].get('dirty')}")
    if env["blockers"]:
        for line in env["blockers"]:
            ctx.echo(f"  BLOCKER: {line}")
        ctx.session.mark("preflight", "failed", env)
        ctx.echo(f"next: {NEXT['preflight']}")
        return 2
    if not ctx.pc_fake:
        if args.battery_v is None:
            st["battery_v"] = ctx.ui.number("Battery voltage now (V)?", key="battery")
        if not st.get("track_id"):
            st["track_id"] = ctx.ui.ask("Track / floor id (e.g. lab-A, official-1)?", key="track", fake="")
    ctx.session.mark("preflight", "done", env)
    ctx.echo("  measurements (value [measured / estimate / missing]):")
    for line in measurement_overview(ctx.data, ctx.profile.steer_limit):
        ctx.echo(line)
    for name, key, fn, motion in (("wiring", "sensor_wiring_verified", step_wiring, False),
                                  ("steer", "steering_direction_verified", step_steer, True),
                                  ("motor", "motor_direction_verified", step_motor, True),
                                  ("ctrl-c", "safety_stop_verified", step_ctrl_c, True)):
        if motion and args.dry:
            ctx.echo(f"[{name}] skipped in --dry (drives the servo / motor)")
            continue
        if not run_check(ctx, name, key, fn, lift=motion):
            return 2
    ctx.echo("\n== Phase 1: measurements the profile still needs ==")
    if not phase1(ctx):
        return 2
    return phase_race(ctx)


def status(measurements: Path, base: Path, echo=print) -> int:
    data = M.load(measurements)
    echo(f"measurements: {measurements} (sha {sha256(measurements)})")
    for line in measurement_overview(data, 0.8):
        echo(line)
    echo("\nprofiles:")
    for name, prof in P.PROFILES.items():
        res, blockers, warnings = gate(data, name, False)
        state = "READY" if not blockers else f"{len(blockers)} blocker(s)"
        echo(f"  {name:8s} {state:14s} {prof.description}")
        for b in blockers:
            echo(f"      - {b}")
        need = P.duties_to_measure(data, prof)
        if need:
            echo(f"      speed/coast still to measure at {need} %")
    sessions = sorted(Path(base).glob("*/state.json"))
    echo(f"\nsessions in {base}: {len(sessions)}" + (f", latest {sessions[-1].parent.name}" if sessions else ""))
    return 0


def build_parser():
    ap = argparse.ArgumentParser(description="Racing experiment runner (see module docstring)")
    ap.add_argument("--profile", choices=sorted(P.PROFILES), help=f"default {P.DEFAULT_PROFILE}")
    ap.add_argument("--dry", action="store_true", help="never drive the motor or servo (sensors + dry race)")
    ap.add_argument("--pc-fake", action="store_true", help="PC rehearsal: fake hardware, automatic answers")
    video = ap.add_mutually_exclusive_group()
    video.add_argument("--record-video", action="store_true", help="record the camera in the background")
    video.add_argument("--no-video", action="store_true", help="do not record video (default)")
    ap.add_argument("--camera-control", action="store_true", help="experimental B camera fusion; live stops on guidance loss")
    ap.add_argument("--first-corner-trial", action="store_true", help="explicit experimental C1 only, one <=8s practice run")
    ap.add_argument("--strategy-shadow", action="store_true", help="compare post-S proposals in logs only; actual policy unchanged")
    ap.add_argument("--camera-fixed-pitch", action="store_true", help="field-only: disable dynamic pitch estimation and use stored resting tilt; default unchanged")
    ap.add_argument("--camera-lookahead-m", type=float, help="optional field-only pure pursuit lookahead (0.35-0.60 m); default unchanged")
    ap.add_argument("--camera-side-near-m", type=float, help="field-only earlier near-wall steering (0.08-0.12 m); does not change safety stop distances")
    ap.add_argument("--video-every", type=int, default=1)
    ap.add_argument("--max-run-s", type=float, default=30.0)
    ap.add_argument("--dry-seconds", type=float, default=15.0)
    ap.add_argument("--resume", nargs="?", const="latest", help="continue a session (default: latest)")
    ap.add_argument("--measurements", type=Path, default=DEFAULT_MEASUREMENTS)
    ap.add_argument("--battery-v", type=float)
    ap.add_argument("--track-id", default="")
    ap.add_argument("--operator", default="")
    ap.add_argument("--bench-duty", type=float, default=30.0, help="wheels-lifted motor / Ctrl+C test duty")
    ap.add_argument("--circle-duty", type=float, default=30.0)
    ap.add_argument("--circle-seconds", type=float, default=8.0)
    ap.add_argument("--range-target-m", type=float, default=1.5)
    ap.add_argument("--out-base", type=Path, default=DEFAULT_BASE)
    ap.add_argument("--analyze", type=Path, nargs="+", help="only analyse these run folders")
    return ap


def main(argv=None, input_fn: Callable = input, echo: Callable = print, script=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "analyze":
        return analysis.main(argv[1:])
    if argv and argv[0] == "observe":
        return analysis.main(["--observe"] + argv[1:])
    if argv and argv[0] == "status":
        sp = argparse.ArgumentParser(prog="experiment status")
        sp.add_argument("--measurements", type=Path, default=DEFAULT_MEASUREMENTS)
        sp.add_argument("--out-base", type=Path, default=DEFAULT_BASE)
        a = sp.parse_args(argv[1:])
        return status(a.measurements, a.out_base, echo)
    ap = build_parser()
    args = ap.parse_args(argv)
    if args.camera_lookahead_m is not None and (not args.camera_control or not 0.35 <= args.camera_lookahead_m <= 0.60):
        ap.error("--camera-lookahead-m requires --camera-control and a value in [0.35, 0.60]")
    if args.camera_side_near_m is not None and (not args.camera_control or not 0.08 <= args.camera_side_near_m <= 0.12):
        ap.error("--camera-side-near-m requires --camera-control and a value in [0.08, 0.12]")
    if args.first_corner_trial and (args.dry or args.pc_fake or args.strategy_shadow or not args.resume
            or args.profile != "slow-08" or not args.camera_control or not args.record_video
            or not args.camera_fixed_pitch or args.camera_lookahead_m != .55
            or args.camera_side_near_m != .10 or not 0 < args.max_run_s <= 8):
        ap.error("--first-corner-trial needs existing slow-08 session, fixed camera, .55 lookahead, .10 side-near, recording, <=8s; no fake/dry/shadow")
    if args.strategy_shadow and (not args.camera_control or args.profile != "slow-08" or not args.resume or not args.record_video):
        ap.error("--strategy-shadow requires --resume --profile slow-08 --camera-control --record-video")
    if args.camera_fixed_pitch and not args.camera_control:
        ap.error("--camera-fixed-pitch requires --camera-control")
    if args.camera_control and args.pc_fake:
        ap.error("--camera-control needs a real camera; use unit tests for the guidance adapter")
    if args.analyze:
        return analysis.main([str(p) for p in args.analyze])
    if not 0 < args.max_run_s <= MAX_RUN_S_LIMIT or not 0 < args.dry_seconds <= MAX_RUN_S_LIMIT:
        ap.error(f"--max-run-s / --dry-seconds must be in (0, {MAX_RUN_S_LIMIT:g}]")
    if not 10 <= args.bench_duty <= 40:
        ap.error("--bench-duty must be 10-40 %")
    if not 25 <= args.circle_duty <= 35 or not 0 < args.circle_seconds <= 20:
        ap.error("--circle-duty 25-35 %, --circle-seconds (0, 20]")
    if not 0.3 <= args.range_target_m <= 3.0:
        ap.error("--range-target-m must be 0.3-3.0 m")
    if args.video_every < 1:
        ap.error("--video-every must be >= 1")

    lock = Lock(args.out_base)
    problem = lock.acquire()
    if problem:
        echo(problem)
        return 2
    session = None
    try:
        if args.resume:
            session = Session.load(args.out_base, args.resume)
            if args.profile:
                session.state["profile"] = args.profile
            if args.pc_fake != bool(session.state.get("pc_fake")):
                ap.error("--pc-fake must match the resumed session")
            echo(f"resuming {session.root}: done steps "
                 f"{[k for k, v in session.state['steps'].items() if v.get('status') in ('done', 'reused')]}")
        else:
            session = Session.create(args.out_base, {"profile": args.profile or P.DEFAULT_PROFILE,
                                                     "pc_fake": args.pc_fake, "dry": args.dry,
                                                     "battery_v": args.battery_v, "track_id": args.track_id,
                                                     "operator": args.operator, "argv": argv})
        if args.battery_v is not None:
            session.state["battery_v"] = args.battery_v
        if args.track_id:
            session.state["track_id"] = args.track_id
        if session.state.get("pc_fake"):
            copy = session.root / "measurements.json"
            if not copy.exists():
                shutil.copy2(args.measurements, copy)
            store = Store(copy, "experiment --pc-fake (session copy)")
        else:
            store = Store(args.measurements, f"experiment session {session.state['id']}")
        session.state["measurements_file"] = str(store.path)
        session.save()
        ui = UI(bool(session.state.get("pc_fake")), input_fn, echo, script)
        ctx = Ctx(args, ui, session, store, echo)
        code = run_flow(ctx)
        session.state["last_exit"] = {"code": code, "t": now_iso()}
        session.save()
        echo(f"\nsession folder: {session.root}  (continue: python3 -m racing.field.experiment --resume)")
        return code
    except KeyboardInterrupt:
        echo("\nCtrl+C: outputs set to 0 by the step that was running. Continue later with --resume.")
        if session is not None:
            session.state["last_exit"] = {"code": 130, "t": now_iso()}
            session.save()
        return 130
    except Failed as error:
        echo(f"stopped: {error}")
        return 2
    finally:
        lock.release()


if __name__ == "__main__":
    raise SystemExit(main())
