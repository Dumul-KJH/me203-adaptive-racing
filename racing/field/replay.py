"""Offline replay of recorded field runs (PC, no hardware).

    # Re-run the fusion controller on the recorded inputs (must reproduce the
    # recorded commands), and the A2 controller on the same inputs (offline only)
    python3 -m racing.field.replay control logs/field/<run> --out logs/field/<run>_replay
    # Same, with other parameters (e.g. exported from the measurement file)
    python3 -m racing.field.replay control logs/field/<run> --out ... \
        --measurements config/field_measurements.json --a2-config logs/field/export/a2_controller.json
    # Runs without controller steps (sonar_test, camera_record --with-sonar):
    # one tick per ultrasonic reading, camera from the video through B's perception
    python3 -m racing.field.replay control logs/field/<run> --out ... --track perception
    # Video -> JPEG frames (raw orientation) for line_tracing_low_mount --images --images-raw
    python3 -m racing.field.replay frames logs/field/<run> --out logs/field/<run>_frames --every 2

Outputs go to a NEW folder; the recorded run is never modified.
--track: recorded (TrackState logged by the run), perception (B's boundary +
WallPerception on the saved video; needs numpy/OpenCV and lens_x_m), none.
"""
import argparse
import bisect
import json
import math
from dataclasses import fields, is_dataclass
from pathlib import Path
from typing import List, Optional

from racing.field.hooks import sensors_from_row, track_from_row
from racing.field.recorder import read_csv
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState

SENSORS = ("left", "front", "right")


def _dataclass_from(cls, values: dict):
    """Rebuild a (nested) parameter dataclass from dataclasses.asdict() output."""
    defaults = cls()
    kwargs = {}
    for f in fields(cls):
        if f.name not in values:
            continue
        value, default = values[f.name], getattr(defaults, f.name)
        if is_dataclass(default) and isinstance(value, dict):
            value = _dataclass_from(type(default), value)
        elif isinstance(value, list):            # JSON turns tuples into lists
            value = tuple(value)
        kwargs[f.name] = value
    return cls(**kwargs)


def params_from_run(run: Path):
    """FusionParams / PerceptionParams / BoundaryParams recorded in config.json (else B's defaults)."""
    from racing.fusion.params import BoundaryParams, FusionParams, PerceptionParams
    cfg = json.loads((run / "config.json").read_text())
    fusion = _dataclass_from(FusionParams, cfg["fusion_params"]) if "fusion_params" in cfg else None
    perception = _dataclass_from(PerceptionParams, cfg["perception_params"]) if "perception_params" in cfg else None
    boundary = _dataclass_from(BoundaryParams, cfg["boundary_params"]) if "boundary_params" in cfg else None
    return fusion, perception, boundary


# ---------------------------------------------------------------------------
# Tick sources
# ---------------------------------------------------------------------------

def ticks_from_control(run: Path, controller: str = "fusion") -> List[dict]:
    rows = [r for r in read_csv(run / "control.csv") if r["controller"] == controller]
    return [{"now_s": float(r["now_s"]), "sensors": sensors_from_row(r), "track": track_from_row(r),
             "recorded": r} for r in rows]


def ticks_from_ultrasonic(run: Path) -> List[dict]:
    """One tick per ultrasonic read, with the latest sample of each sensor (like run_course.race)."""
    rows = read_csv(run / "ultrasonic.csv")
    rows.sort(key=lambda r: float(r["read_end_s"]))
    if not rows:
        return []
    first = float(rows[0]["captured_at_s"])
    latest = {n: RangeSample(first, RangeStatus.MISSING) for n in SENSORS}
    ticks = []
    for r in rows:
        status = RangeStatus(r["status"])
        latest[r["sensor"]] = RangeSample(float(r["captured_at_s"]), status,
                                          float(r["distance_m"]) if status == RangeStatus.OK else None)
        now = float(r["read_end_s"])
        ticks.append({"now_s": now, "sensors": SensorData(latest["left"], latest["front"], latest["right"]),
                      "track": TrackState(now), "recorded": None})
    return ticks


def video_frames(run: Path):
    """Yield (frames.csv row, image) for every frame stored in the video."""
    import cv2
    summary = json.loads((run / "summary.json").read_text())
    name = (summary.get("video") or {}).get("file")
    if not name:
        raise ValueError("run has no video")
    rows = {int(r["video_index"]): r for r in read_csv(run / "frames.csv") if r["video_index"] not in ("", None)}
    cap = cv2.VideoCapture(str(run / name))
    index = 0
    try:
        while True:
            ok, image = cap.read()
            if not ok:
                break
            if index in rows:
                yield rows[index], image
            index += 1
    finally:
        cap.release()


def perception_tracks(run: Path, perception_params, boundary_params, fusion_params) -> List[TrackState]:
    """B's racing camera pipeline (resize 320x240, rotate 180, boundary, WallPerception) on the video."""
    import cv2
    from racing.fusion.boundary import extract_boundary
    from racing.fusion.perception import WallPerception
    issues = perception_params.problems() + boundary_params.problems()
    if issues:
        raise ValueError("perception parameters incomplete: " + "; ".join(issues))
    ultra = ticks_from_ultrasonic(run)
    times = [t["now_s"] for t in ultra]
    wall = WallPerception(perception_params, fusion_params)
    size = (perception_params.image_width_px, perception_params.image_height_px)
    tracks = []
    for row, image in video_frames(run):
        captured = float(row["captured_at_s"])
        i = bisect.bisect_right(times, captured) - 1
        sensors = ultra[i]["sensors"] if i >= 0 else SensorData(*(RangeSample(captured, RangeStatus.MISSING)
                                                                 for _ in SENSORS))
        small = cv2.rotate(cv2.resize(image, size, interpolation=cv2.INTER_AREA), cv2.ROTATE_180)
        tracks.append(wall.update(extract_boundary(small, boundary_params), captured, sensors))
    return tracks


def latest_track(tracks: List[TrackState], now: float) -> TrackState:
    times = [t.captured_at_s for t in tracks]
    i = bisect.bisect_right(times, now) - 1
    return tracks[i] if i >= 0 else TrackState(now)


# ---------------------------------------------------------------------------
# Replay
# ---------------------------------------------------------------------------

def replay_control(run: Path, out: Path, fusion_params=None, a2_config=None, track_source: str = "recorded",
                   perception_params=None, boundary_params=None) -> dict:
    from racing.control.config import ControllerConfig
    from racing.control.controller import RacingController
    from racing.fusion.controller import FusionController
    run, out = Path(run), Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError("output folder must be new or empty")
    out.mkdir(parents=True, exist_ok=True)
    rec_fusion, rec_perception, rec_boundary = params_from_run(run) if (run / "config.json").exists() else (None,) * 3
    same_params = fusion_params is None and rec_fusion is not None
    fusion_params = fusion_params or rec_fusion
    has_control = (run / "control.csv").exists() and any(
        r["controller"] == "fusion" for r in read_csv(run / "control.csv"))
    ticks = ticks_from_control(run) if has_control else ticks_from_ultrasonic(run)
    tracks = None
    if track_source == "perception":
        from racing.fusion.params import BoundaryParams, PerceptionParams
        tracks = perception_tracks(run, perception_params or rec_perception or PerceptionParams(),
                                   boundary_params or rec_boundary or BoundaryParams(), fusion_params)
    a2_path = Path(a2_config) if a2_config else Path(__file__).resolve().parents[2] / "tests/fixtures/a2_simulation.json"
    a2 = RacingController(ControllerConfig.from_json(a2_path), execution="offline")
    fusion = None
    fusion_error = None
    if fusion_params is not None:
        try:
            fusion = FusionController(fusion_params)
        except ValueError as exc:
            fusion_error = str(exc)
    else:
        fusion_error = "no fusion parameters recorded or given"
    rows, max_dpwm, max_dsteer, mode_mismatch = [], 0.0, 0.0, 0
    a2_reasons, fusion_modes = {}, {}
    a2_prev_stop = fusion_prev_stop = None
    a2_stops = fusion_stops = 0
    for tick in ticks:
        if track_source == "recorded":
            track = tick["track"]
        elif track_source == "perception":
            track = latest_track(tracks, tick["now_s"])
        else:
            track = TrackState(tick["now_s"])
        row = {"now_s": repr(tick["now_s"])}
        if fusion is not None:
            cmd = fusion.step(tick["sensors"], track, tick["now_s"])
            mode = fusion.debug.mode
            fusion_modes[mode] = fusion_modes.get(mode, 0) + 1
            stop = cmd.motor_pwm <= 0
            fusion_stops += int(stop and fusion_prev_stop is False)
            fusion_prev_stop = stop
            row.update(fusion_pwm=cmd.motor_pwm, fusion_steering_rad=cmd.steering_rad, fusion_mode=mode)
            rec = tick["recorded"]
            if rec is not None and track_source == "recorded":
                dp = abs(cmd.motor_pwm - float(rec["motor_pwm"]))
                ds = abs(cmd.steering_rad - float(rec["steering_rad"]))
                max_dpwm, max_dsteer = max(max_dpwm, dp), max(max_dsteer, ds)
                mode_mismatch += int(mode != rec["mode"])
                row.update(recorded_pwm=rec["motor_pwm"], recorded_steering_rad=rec["steering_rad"],
                           recorded_mode=rec["mode"])
        cmd = a2.step(tick["sensors"], track, tick["now_s"])
        a2_reasons[a2.last_reason] = a2_reasons.get(a2.last_reason, 0) + 1
        stop = cmd.motor_pwm <= 0
        a2_stops += int(stop and a2_prev_stop is False)
        a2_prev_stop = stop
        row.update(a2_pwm=cmd.motor_pwm, a2_steering_rad=cmd.steering_rad, a2_reason=a2.last_reason)
        rows.append(row)
    import csv
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(out / "replay.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys or ["now_s"], restval="")
        w.writeheader()
        w.writerows(rows)
    summary = {"run": str(run), "ticks": len(ticks), "tick_source": "control" if has_control else "ultrasonic",
               "track_source": track_source,
               "fusion": {"error": fusion_error, "params": "recorded in run" if same_params else "given / defaults",
                          "mode_counts": fusion_modes, "stop_entries": fusion_stops},
               "a2": {"config": str(a2_path), "reason_counts": a2_reasons, "stop_entries": a2_stops,
                      "note": "A2 is offline-only; its commands were never applied to the car"}}
    if has_control and track_source == "recorded" and fusion is not None:
        summary["fusion"].update(max_abs_pwm_diff=max_dpwm, max_abs_steering_diff=max_dsteer,
                                 mode_mismatches=mode_mismatch,
                                 reproduces_recording=bool(same_params and max_dpwm < 1e-9
                                                           and max_dsteer < 1e-9 and mode_mismatch == 0))
    (out / "replay_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def export_frames(run: Path, out: Path, every: int = 1) -> int:
    import cv2
    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise ValueError("output folder must be new or empty")
    out.mkdir(parents=True, exist_ok=True)
    n = 0
    for row, image in video_frames(Path(run)):
        if int(row["frame_id"]) % every == 0:
            cv2.imwrite(str(out / f"{int(row['frame_id']):06d}.png"), image)
            n += 1
    return n


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Offline replay of field runs (see module docstring)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("control")
    c.add_argument("run", type=Path)
    c.add_argument("--out", type=Path, required=True)
    c.add_argument("--track", choices=("recorded", "perception", "none"), default="recorded")
    c.add_argument("--measurements", type=Path, help="use fusion parameters from this measurement file")
    c.add_argument("--a2-config", type=Path, help="A2 ControllerConfig JSON (default: synthetic fixture)")
    f = sub.add_parser("frames")
    f.add_argument("run", type=Path)
    f.add_argument("--out", type=Path, required=True)
    f.add_argument("--every", type=int, default=1)
    args = ap.parse_args(argv)
    if args.cmd == "frames":
        print("frames written:", export_frames(args.run, args.out, max(1, args.every)))
        print(f"line tracing offline: python3 racing/course/line_tracing_low_mount.py --images {args.out} "
              "--images-raw --save-every 1")
        return 0
    fusion = perception = None
    if args.measurements:
        from racing.field.measurements import apply_fusion, fusion_overrides, load
        fusion, _, perception = apply_fusion(fusion_overrides(load(args.measurements))[0])
    summary = replay_control(args.run, args.out, fusion, args.a2_config, args.track, perception_params=perception)
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
