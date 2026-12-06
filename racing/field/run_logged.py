"""Run B's course runner unchanged, with the synchronized field recorder attached.

    python3 -m racing.field.run_logged [recorder options] -- [run_course options]

Everything after the recorder options is passed to racing.fusion.run_course.main
as is (--dry, --from-line, --show, --max-run-s, --no-camera). Examples:

    # Sensors + camera + controller decisions, motor and servo OFF
    python3 -m racing.field.run_logged --label dry-race -- --dry
    python3 -m racing.field.run_logged --label dry-course -- --dry --from-line
    # Driving (only with a measurement file whose six checks are all true)
    python3 -m racing.field.run_logged --measurements config/field_measurements.json --label lap1 -- --from-line

Line stage (--from-line) is recorded too: line.csv (detections, why not found,
line end), finish.csv (side ultrasonic cm, centre offset, command while
stopping / centring), ultrasonic.csv phase LINE (every SideSonar read), and
events car_open (servo centre in use), side_sonar_open / side_sonar_close
(side pins released before the racing reader sets them up again).

Recorded per run (logs/field/<time>_<label>/): frames + video of both stages,
every ultrasonic read, every fusion controller step (inputs, TrackState,
command, mode / stop reason), every Car.steer / Car.drive output, the line
stage detections and FSM states, phase LINE -> RACE. B's own logs
(racing/course/logs, racing/fusion/logs) are still written as before.

Extra gate (never a relaxation): a run without --dry needs --measurements and
racing.field.measurements.drive_allowed() (steering direction, motor
direction, minimum duty, stop distance, sensor wiring and safety stop checked
on the car). All of B's own checks in run_course still apply.
"""
import argparse
import contextlib
import json
import sys
import types
from dataclasses import asdict
from pathlib import Path

from racing.field.hooks import instrument, patched
from racing.field.recorder import RunRecorder, new_run_dir

DEFAULT_BASE = Path("logs/field")


@contextlib.contextmanager
def _pc_fakes(line, rc):
    """Fake RPi.GPIO module, ultrasonics and camera for a PC rehearsal (values are not vehicle data)."""
    from racing.field.hardware import FakeCamera, FakeSonar, FakeWorld, RealClock
    gpio = types.ModuleType("RPi.GPIO")
    gpio.BCM, gpio.OUT, gpio.IN, gpio.LOW, gpio.HIGH = "BCM", "out", "in", 0, 1
    for name in ("setmode", "setup", "output", "cleanup", "setwarnings"):
        setattr(gpio, name, lambda *a, **k: None)
    rpi = types.ModuleType("RPi")
    rpi.GPIO = gpio
    world = FakeWorld(RealClock(), front_m=2.5)

    def make_sonar(_gpio, hw, fusion, require_front):
        return FakeSonar(world, ("left", "front", "right"), ping_interval_s=hw.ping_interval_s)

    class FakePiCam(FakeCamera):
        def __init__(self):
            super().__init__(RealClock(), period_s=0.0)

    saved = {k: sys.modules.get(k) for k in ("RPi", "RPi.GPIO")}
    sys.modules["RPi"], sys.modules["RPi.GPIO"] = rpi, gpio
    try:
        with patched(rc, _make_sonar=make_sonar), patched(line, PiCam=FakePiCam):
            yield
    finally:
        for key, module in saved.items():
            if module is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = module


def main(argv=None, open_modules=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--" in argv:
        split = argv.index("--")
        own, passthrough = argv[:split], argv[split + 1:]
    else:
        own, passthrough = argv, []
    ap = argparse.ArgumentParser(description="Synchronized recording around racing.fusion.run_course")
    ap.add_argument("--measurements", type=Path, help="field measurement file (applied to fusion params)")
    ap.add_argument("--label", default="run")
    ap.add_argument("--out-base", type=Path, default=DEFAULT_BASE)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--video-every", type=int, default=1)
    ap.add_argument("--queue-size", type=int, default=4096)
    ap.add_argument("--battery-v", type=float)
    ap.add_argument("--track-id", default="")
    ap.add_argument("--note", default="")
    ap.add_argument("--camera-params", action="store_true",
                    help="also apply the measured camera geometry (enables B's racing camera, which has not "
                         "been tested on real images); default keeps B's PerceptionParams")
    ap.add_argument("--pc-fake", action="store_true",
                    help="PC rehearsal: fake GPIO / ultrasonics / camera, forces --dry, racing stage only")
    args = ap.parse_args(own)
    if args.pc_fake:
        if "--from-line" in passthrough:
            ap.error("--pc-fake rehearses the racing stage only (no fake line images)")
        if "--dry" not in passthrough:
            passthrough.append("--dry")
    dry = "--dry" in passthrough

    from racing.field.measurements import apply_fusion, camera_check, drive_allowed, fusion_overrides, load
    data = load(args.measurements) if args.measurements else None
    if args.camera_params:
        if data is None:
            ap.error("--camera-params needs --measurements")
        camera_issues = camera_check(data)["issues"]
        if camera_issues:
            ap.error("--camera-params blocked (line code: x + = right, racing: y + = left):\n  - "
                     + "\n  - ".join(camera_issues))
    fusion = hw = perception = None
    overrides = {}
    if data is not None:
        overrides, notes = fusion_overrides(data)
        fusion, hw, perception = apply_fusion(overrides)
        if not args.camera_params:
            perception = None          # B's defaults (racing camera off until lens_x_m is set by B)
        print("measurements applied at runtime (not written to params.py):",
              json.dumps({g: v for g, v in overrides.items() if g != "perception" or args.camera_params}))
        for n in notes:
            print("measurements:", n)
    if not dry:
        if data is None:
            ap.error("driving runs need --measurements (or add -- --dry)")
        ok, reasons = drive_allowed(data)
        if not ok:
            ap.error("driving blocked until checked on the car:\n  - " + "\n  - ".join(reasons))

    if open_modules is None:
        from racing.course import line_tracing_low_mount as line
        from racing.fusion import run_course as rc
    else:
        line, rc = open_modules
    fakes = _pc_fakes(line, rc) if args.pc_fake else contextlib.nullcontext()
    from racing.fusion.params import BoundaryParams, FusionParams, HardwareParams, PerceptionParams
    run_dir = new_run_dir(args.out_base, args.label)
    meta = {"tool": "run_logged", "args": {k: str(v) for k, v in vars(args).items()},
            "run_course_argv": passthrough, "dry": dry,
            "measurements_file": str(args.measurements) if args.measurements else None,
            "measurements": data, "fusion_overrides": overrides,
            "fusion_params": asdict(fusion or FusionParams()), "hardware_params": asdict(hw or HardwareParams()),
            "perception_params": asdict(perception or PerceptionParams()),
            "boundary_params": asdict(BoundaryParams()),
            "frame_orientation": "as captured by PiCam (pipelines rotate by 180 deg)"}
    rec = RunRecorder(run_dir, metadata=meta, queue_size=args.queue_size, video=not args.no_video,
                      video_every=args.video_every)
    rec.set_phase("LINE" if "--from-line" in passthrough else "RACE")
    print("recording to", run_dir)
    status = {"exit": "ok"}
    try:
        with fakes, instrument(rec, line, rc, record_video=not args.no_video, perception=perception):
            rc.main(passthrough, fusion=fusion, hw=hw)
    except SystemExit as exc:
        status = {"exit": "system_exit", "code": exc.code}
        rec.event("system_exit", str(exc.code))
        raise
    except BaseException as exc:
        status = {"exit": type(exc).__name__, "message": str(exc)}
        rec.event("exception", status)
        raise
    finally:
        summary = rec.close({"status": status})
        print("recorded:", json.dumps({"rows": summary.get("rows_written"), "dropped": summary.get("rows_dropped"),
                                       "frames_dropped": summary.get("frames_dropped")}))
        print("log:", run_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
