"""Offline analysis of one experiment / run_logged run folder.

    python3 -m racing.field.analysis logs/field/<run>            # analysis.json + run_report.md + merged.csv
    python3 -m racing.field.analysis logs/field/<run> --observe --laps 2 --collisions 1 --note "hit wall at C3"

Reads the recorder's CSV files (same monotonic clock), merges them with B's
racing.logging.merge_run, and reports what the logs can support. Laps and
collisions are NOT detected: they are only shown when the operator entered
them (observations.json). Nothing here changes a parameter; the "candidates"
are suggestions for the next run, to be applied by a person.
"""
import argparse
import json
import math
import statistics
from collections import Counter
from pathlib import Path
from typing import Dict, List, Optional

from racing.field.hardware import percentile
from racing.field.recorder import read_csv

SENSORS = ("left", "front", "right")


def _f(value) -> Optional[float]:
    try:
        x = float(value)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _read(run: Path, name: str) -> List[dict]:
    path = run / f"{name}.csv"
    return read_csv(path) if path.exists() else []


def _pct(values, digits=4):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {"n": len(values), "p50": round(percentile(values, 0.5), digits),
            "p95": round(percentile(values, 0.95), digits), "p99": round(percentile(values, 0.99), digits),
            "max": round(max(values), digits)}


def _episodes(rows: List[dict], key: str, t_key: str = "t"):
    """Durations of consecutive rows where rows[key] is truthy ('1')."""
    out, start, last = [], None, None
    for r in rows:
        t = _f(r.get(t_key))
        on = r.get(key) in ("1", 1, True)
        if on and start is None:
            start = t
        if not on and start is not None:
            out.append((last or start) - start)
            start = None
        last = t
    if start is not None and last is not None:
        out.append(last - start)
    return out


def analyze(run: Path) -> dict:
    run = Path(run)
    events = _read(run, "events")
    control = _read(run, "control")
    us = _read(run, "ultrasonic")
    command = _read(run, "command")
    actuator = _read(run, "actuator")
    summary = json.loads((run / "summary.json").read_text()) if (run / "summary.json").exists() else {}
    config = json.loads((run / "config.json").read_text()) if (run / "config.json").exists() else {}
    out: Dict[str, object] = {"run": run.name, "profile": config.get("profile", {}).get("profile", {}).get("name"),
                              "dry": config.get("dry")}

    # ---- time ----------------------------------------------------------------
    start = next((_f(e["t"]) for e in events if e["event"] == "race_start"), None)
    end_ev = next((e for e in events if e["event"] == "race_end"), None)
    end = _f(end_ev["t"]) if end_ev else None
    out["race_s"] = round(end - start, 3) if start is not None and end is not None else None
    out["end"] = json.loads(end_ev["detail"]) if end_ev and end_ev["detail"].startswith("{") else None
    drive = [r for r in actuator if r.get("call") == "drive"]
    moving_s = 0.0
    for a, b in zip(drive, drive[1:]):
        if (_f(a.get("motor_duty_pct")) or 0) > 0 and a.get("dry") != "1":
            moving_s += (_f(b["t"]) or 0) - (_f(a["t"]) or 0)
    out["motor_on_s"] = round(moving_s, 3)

    # ---- sensors --------------------------------------------------------------
    race_us = [r for r in us if start is None or ((_f(r["t"]) or 0) >= start and (end is None or (_f(r["t"]) or 0) <= end))]
    sensors = {}
    for name in SENSORS:
        rows = [r for r in race_us if r["sensor"] == name]
        if not rows:
            continue
        status = Counter(r["status"] for r in rows)
        worst = run_len = worst_fault = fault_len = 0
        for r in rows:
            run_len = run_len + 1 if r["status"] != "ok" else 0
            fault_len = fault_len + 1 if r["status"] not in ("ok", "timeout") else 0
            worst, worst_fault = max(worst, run_len), max(worst_fault, fault_len)
        sent = [_f(r["captured_at_s"]) for r in rows]
        periods = [b - a for a, b in zip(sent, sent[1:]) if a is not None and b is not None]
        ok = [_f(r["distance_m"]) for r in rows if r["status"] == "ok"]
        sensors[name] = {"n": len(rows), "ok_rate": round(status["ok"] / len(rows), 4),
                         "timeout_rate": round(status["timeout"] / len(rows), 4),
                         "invalid_rate": round(status["invalid"] / len(rows), 4),
                         "max_consecutive_bad": worst, "max_consecutive_fault": worst_fault,
                         "period_s": _pct(periods),
                         "read_ms": _pct([_f(r.get("read_ms")) for r in rows], 2),
                         "min_ok_m": round(min(ok), 4) if ok else None}
    out["sensors"] = sensors

    # ---- control loop --------------------------------------------------------
    details = []
    for r in control:
        try:
            details.append(json.loads(r["detail"]) if r.get("detail") else {})
        except ValueError:
            details.append({})
    now = [_f(r["now_s"]) for r in control]
    out["control_steps"] = len(control)
    out["control_period_s"] = _pct([b - a for a, b in zip(now, now[1:]) if a is not None and b is not None])
    out["compute_ms"] = _pct([_f(r.get("compute_ms")) for r in control], 3)
    out["lr_skew_s"] = _pct([_f(d.get("lr_skew_s")) for d in details])
    out["modes"] = dict(Counter(r.get("mode", "") for r in control).most_common())

    # Stop reasons: count ENTRIES into each reason, plus total steps.
    entries, prev = Counter(), ""
    for r in control:
        reason = r.get("stop_reason", "")
        if reason and reason != prev:
            entries[reason] += 1
        prev = reason
    out["stop_reasons"] = {"entries": dict(entries),
                           "steps": dict(Counter(r["stop_reason"] for r in control if r.get("stop_reason")))}
    turns, prev_dir = Counter(), 0
    for d in details:
        t = d.get("turn_dir") or 0
        if t and t != prev_dir:
            turns[("left" if t > 0 else "right") + "/" + (d.get("turn_source") or "?")] += 1
        prev_dir = t
    out["corner_decisions"] = dict(turns)

    # ---- actuators ----------------------------------------------------------------
    duty = [_f(r.get("duty_applied")) for r in command]
    moving = [d for d in duty if d]
    out["duty_applied_pct"] = ({"min": min(moving), "max": max(moving), "mean": round(statistics.mean(moving), 2)}
                               if moving else None)
    out["duty_floor_raised_steps"] = sum(1 for r in command if r.get("duty_floor_raised") == "1")
    out["duty_capped_steps"] = sum(1 for r in command if r.get("duty_capped") == "1")
    sat = _episodes(command, "steer_saturated")
    out["steer_saturation"] = {"steps": sum(1 for r in command if r.get("steer_saturated") == "1"),
                               "episodes": len(sat), "total_s": round(sum(sat), 3),
                               "longest_s": round(max(sat), 3) if sat else 0.0}
    out["full_lock_steps"] = sum(1 for r in command if r.get("full_lock") == "1")
    out["servo_clipped_steps"] = sum(1 for r in command if r.get("servo_clipped") == "1")
    servo = [_f(r.get("servo_applied_deg")) for r in command]
    servo = [s for s in servo if s is not None]
    out["servo_applied_deg"] = {"min": min(servo), "max": max(servo)} if servo else None
    prov = Counter(r.get("wheel_provenance") for r in command)
    out["wheel_angle_provenance"] = dict(prov)

    # ---- speed (front ultrasonic, straight only) ---------------------------------
    speeds = [(d.get("speed_mps"), d.get("speed_confidence")) for d in details if d.get("speed_mps") is not None]
    out["speed_estimate"] = ({"n": len(speeds), "median_mps": round(statistics.median(s for s, _ in speeds), 3),
                              "max_mps": round(max(s for s, _ in speeds), 3),
                              "method": "front ultrasonic fit on straight corridor sections only"}
                             if speeds else {"n": 0, "note": "no section met the conditions (null)"})

    # ---- min wall distance where valid ---------------------------------------
    out["min_valid_distance_m"] = {n: sensors.get(n, {}).get("min_ok_m") for n in SENSORS}

    # ---- data integrity ------------------------------------------------------
    out["logger"] = {"rows_dropped": summary.get("rows_dropped"), "frames_dropped": summary.get("frames_dropped"),
                     "video": summary.get("video")}
    times = sorted(t for t in (_f(r["t"]) for r in race_us) if t is not None)
    gaps = [b - a for a, b in zip(times, times[1:])]
    out["max_ultrasonic_gap_s"] = round(max(gaps), 4) if gaps else None
    obs = run / "observations.json"
    out["observations"] = json.loads(obs.read_text()) if obs.exists() else {
        "laps": None, "collisions": None, "note": "not detected automatically; enter with --observe"}
    out["candidates"] = candidates(out)
    return out


def candidates(a: dict) -> List[str]:
    """Things to look at before the next run. Suggestions only; nothing is changed."""
    c = []
    # control.csv stop_reason = mode of a zero-motor step: B's (FRONT_STOP ...) or the supervisor's (SUP_...).
    stops = a.get("stop_reasons", {}).get("entries", {})
    if any(k in ("FRONT_STOP", "SUP_FRONT_CLEARANCE", "SUP_FRONT_UNKNOWN") for k in stops):
        c.append("front stops: compare corner.front_turn_m with the stop distance; consider a lower duty profile")
    if any(k.startswith("SUP_TURN_") for k in stops):
        c.append("turn without open-side evidence: check side sensor TIMEOUTs at that corner (ultrasonic.csv)")
    if any(k.startswith("SUP_SENSOR_FAULT") for k in stops):
        c.append("sensor fault latched: check wiring / echo of that sensor before the next run")
    if "SUP_LOOP_DELAY" in stops or "SUP_LOOP_DELAY_REPEATED" in stops:
        c.append("loop delays: try --no-video or --video-every 2")
    sat = a.get("steer_saturation", {})
    if a.get("race_s") and sat.get("total_s", 0) > 0.2 * a["race_s"]:
        c.append("steering saturated >20 % of the time: corners need more steering (measure +/-1.0, profile *-10) "
                 "or less speed")
    if a.get("duty_floor_raised_steps"):
        c.append(f"{a['duty_floor_raised_steps']} steps asked for less than the minimum moving duty: B's slow-down "
                 "below that duty has no effect")
    skew = (a.get("lr_skew_s") or {}).get("p95")
    if skew and skew > 0.05:
        c.append(f"left/right skew P95 {skew:.3f} s (sequential reads); A2 max_pair_skew_s 0.05 would stop")
    for name, s in (a.get("sensors") or {}).items():
        # Front TIMEOUTs beyond the measured range are normal on straights: only faults count there.
        bad = s["max_consecutive_fault"] if name == "front" else s["max_consecutive_bad"]
        if bad >= 3:
            c.append(f"{name}: {bad} bad readings in a row" + (" (INVALID / MISSING)" if name == "front" else ""))
    logger = a.get("logger") or {}
    if any((logger.get("rows_dropped") or {}).values()) or logger.get("frames_dropped"):
        c.append("logger dropped data: lower the video rate")
    return c


def report_md(a: dict) -> str:
    def fmt(x):
        return "null" if x is None else (json.dumps(x, ensure_ascii=False) if isinstance(x, (dict, list)) else str(x))
    lines = [f"# Run report: {a['run']}", "",
             f"- profile: {fmt(a.get('profile'))}, dry: {fmt(a.get('dry'))}",
             f"- race time: {fmt(a.get('race_s'))} s, motor on: {fmt(a.get('motor_on_s'))} s",
             f"- end: {fmt(a.get('end'))}",
             f"- control steps: {a.get('control_steps')}, period: {fmt(a.get('control_period_s'))}",
             f"- left/right skew: {fmt(a.get('lr_skew_s'))}",
             f"- duty applied (%): {fmt(a.get('duty_applied_pct'))}, raised to the minimum: "
             f"{a.get('duty_floor_raised_steps')} steps, capped: {a.get('duty_capped_steps')} steps",
             f"- steering saturation: {fmt(a.get('steer_saturation'))}, full lock steps: {a.get('full_lock_steps')}, "
             f"servo clipped: {a.get('servo_clipped_steps')}, servo range: {fmt(a.get('servo_applied_deg'))}",
             f"- wheel angle provenance: {fmt(a.get('wheel_angle_provenance'))}",
             f"- corner decisions: {fmt(a.get('corner_decisions'))}",
             f"- stop reasons (entries): {fmt(a.get('stop_reasons', {}).get('entries'))}",
             f"- speed estimate: {fmt(a.get('speed_estimate'))}",
             f"- min valid distance (m): {fmt(a.get('min_valid_distance_m'))}",
             f"- logger: {fmt(a.get('logger'))}, max ultrasonic gap: {fmt(a.get('max_ultrasonic_gap_s'))} s",
             f"- laps / collisions (operator): {fmt(a.get('observations'))}", "", "## Sensors", ""]
    for name, s in (a.get("sensors") or {}).items():
        lines.append(f"- {name}: ok {s['ok_rate']}, timeout {s['timeout_rate']}, invalid {s['invalid_rate']}, "
                     f"max bad run {s['max_consecutive_bad']}, period {fmt(s['period_s'])}")
    lines += ["", "## Candidates for the next run (not applied)", ""]
    lines += [f"- {c}" for c in a.get("candidates") or ["none"]]
    lines += ["", "Laps and collisions are not detected by the software. Auto analysis never changes parameters."]
    return "\n".join(lines) + "\n"


def write(run: Path) -> dict:
    from racing.logging.merge_run import merge
    run = Path(run)
    a = analyze(run)
    merged = merge(run, run / "merged.csv")
    a["merged_rows"] = merged
    (run / "analysis.json").write_text(json.dumps(a, indent=2, ensure_ascii=False, default=str) + "\n")
    (run / "run_report.md").write_text(report_md(a))
    return a


def observe(run: Path, laps: Optional[int], collisions: Optional[int], note: str) -> dict:
    obs = {"laps": laps, "collisions": collisions, "note": note, "source": "operator"}
    (Path(run) / "observations.json").write_text(json.dumps(obs, indent=2, ensure_ascii=False) + "\n")
    return obs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Analyse a recorded run (offline)")
    ap.add_argument("runs", type=Path, nargs="+")
    ap.add_argument("--observe", action="store_true", help="store operator observations first")
    ap.add_argument("--laps", type=int)
    ap.add_argument("--collisions", type=int)
    ap.add_argument("--note", default="")
    args = ap.parse_args(argv)
    for run in args.runs:
        if args.observe:
            observe(run, args.laps, args.collisions, args.note)
        a = write(run)
        print(report_md(a))
        print("written:", run / "analysis.json", run / "run_report.md", run / "merged.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
