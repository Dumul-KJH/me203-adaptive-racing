"""Offline shadow comparison of integrated controller on actual recorded inputs.

The original applied command, not the proposed alternative, supplies motion
history. Counterfactual trajectories cannot be inferred from this replay.
No hardware imports or commands. Configuration comes from each run.
"""
import argparse
from collections import Counter
import csv
from dataclasses import asdict
import json
from pathlib import Path

from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
from racing.fusion.params import FusionParams
from racing.field.supervisor import SupervisedController,SupervisorParams,SupervisorStop
from racing.simulation.integrated_racing import IntegratedFusion,StrategyConfig
from racing.simulation.integrated_benchmark import CameraRequired


def rows(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def load_params(run):
    raw=json.loads((run/"config.json").read_text())
    if raw.get("dry") is not False or raw.get("pc_fake") is not False or raw.get("camera_control") is not True:
        raise ValueError("real camera-guided moving-run metadata required; no dry or mock command motion")
    p=FusionParams()
    if set(raw["fusion_params"])!=set(asdict(p)):
        raise ValueError("fusion configuration mismatch")
    for name,group in raw["fusion_params"].items():
        target=getattr(p,name)
        if set(group)!=set(asdict(target)):
            raise ValueError("fusion parameter mismatch: "+name)
        for key,value in group.items():setattr(target,key,value)
    p.require_complete()
    return p,SupervisorParams(**raw["supervisor_params"])


def aligned(run):
    control=rows(run/"control.csv"); commands=rows(run/"command.csv")
    if not control or not commands:
        raise ValueError("control and applied-command rows required")
    times=[float(r["now_s"]) for r in control]
    stamps=[float(r["t"]) for r in commands]
    if any(b<=a for a,b in zip(times,times[1:])) or any(b<=a for a,b in zip(stamps,stamps[1:])):
        raise ValueError("nonmonotonic log")
    if len(control)!=len(commands):
        raise ValueError("one recorded applied command per control observation required")
    for i,(row,command) in enumerate(zip(control,commands)):
        t=times[i];end=times[i+1] if i+1<len(times) else t+.25
        if not t<=stamps[i]<end or stamps[i]-t>.25:
            raise ValueError("control/command alignment mismatch")
        yield row,command


def observation(row):
    now=float(row["now_s"])
    def number(key):return float(row[key]) if row[key] else None
    sensors=SensorData(*(RangeSample(float(row[n+"_captured_at_s"]),
                 RangeStatus(row[n+"_status"]),number(n+"_m")) for n in ("left","front","right")))
    stamp=number("track_captured_at_s")
    if row["track_valid"]=="1":
        def points(name):return tuple(map(tuple,json.loads(row["track_"+name] or "[]")))
        camera=TrackState(stamp,True,left_boundary=points("left_boundary"),right_boundary=points("right_boundary"),
                centerline=points("centerline"),lateral_error_m=number("track_lateral_error_m"),
                heading_error_rad=number("track_heading_error_rad"),curvature_inv_m=number("track_curvature_inv_m"),
                corner_distance_m=number("track_corner_distance_m"),confidence=float(row["track_confidence"]))
    else:
        camera=TrackState(now if stamp is None else stamp)
    return now,sensors,camera


def replay(run,config=StrategyConfig(),trace=None):
    p,safety=load_params(run)
    inner=IntegratedFusion(p,config);sup=SupervisedController(inner,safety)
    baseline=SupervisedController(CameraRequired(p),safety)
    pairs=list(aligned(run));counts=Counter();transitions=[];previous=None;t0=None
    terminal=None;processed=0;changed=0
    baseline_matches=baseline_ticks=0
    new_stops=removed_stops=0
    baseline_terminal=None
    for row,applied in pairs:
        now,sensors,camera=observation(row)
        if t0 is None:t0=now
        recorded_pwm=float(row["motor_pwm"])
        recorded_steer=float(row["steering_rad"])
        if baseline_terminal is None:
            try:
                reference=baseline.step(sensors,camera,now)
            except SupervisorStop as exc:
                baseline_terminal=dict(at_s=now-t0,reason=exc.reason)
            else:
                baseline_ticks+=1
                baseline_matches+=int(abs(reference.motor_pwm-recorded_pwm)<=1e-9
                                      and abs(reference.steering_rad-recorded_steer)<=1e-9)
        inner.observe_raw(sensors,now)
        try:
            proposal=sup.step(sensors,camera,now)
        except SupervisorStop as exc:
            terminal=dict(at_s=now-t0,reason=exc.reason)
            break
        report=inner.report();counts[report["reason"]]+=1
        processed+=1
        state=(report["state"],report["direction"],report["post_s_candidate"])
        if state!=previous:
            transitions.append(dict(at_s=now-t0,**report));previous=state
        changed+=int(abs(proposal.steering_rad-recorded_steer)>.05)
        new_stops+=int(recorded_pwm>0 and proposal.motor_pwm<=0)
        removed_stops+=int(recorded_pwm<=0 and proposal.motor_pwm>0)
        if trace is not None:
            trace(dict(at_s=now-t0,recorded_pwm=float(row["motor_pwm"]),
                       recorded_steer_rad=float(row["steering_rad"]),proposed_pwm=proposal.motor_pwm,
                       proposed_steer_rad=proposal.steering_rad,supervisor_mode=sup.debug.mode,**report))
        # This event occurs AFTER the current observation and BEFORE the next.
        # It is not the output of the counterfactual policy.
        inner.record_applied(float(applied["t"]),float(applied["duty_applied"]),float(applied["wheel_expected_rad"]))
    return dict(run=run.name,recorded_ticks=len(pairs),evaluated_ticks=processed,
                different_steering_ticks=changed,reasons=dict(counts),transitions=transitions,
                supervisor_terminal=terminal,recorded_motion_only=True,
                scope=config.scope,baseline_evaluated_ticks=baseline_ticks,baseline_matching_ticks=baseline_matches,
                baseline_reference_verified=baseline_terminal is None and baseline_matches==len(pairs),
                baseline_terminal=baseline_terminal,new_stop_ticks=new_stops,removed_stop_ticks=removed_stops,
                closed_loop_verified=False,usable_for_control=False)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs",type=Path,nargs="+")
    ap.add_argument("--config",type=Path)
    ap.add_argument("--trace",action="store_true")
    args=ap.parse_args()
    cfg=StrategyConfig(**json.loads(args.config.read_text())) if args.config else StrategyConfig()
    for run in args.runs:
        sink=(lambda row:print(json.dumps(dict(kind="tick",**row),allow_nan=False))) if args.trace else None
        print(json.dumps(dict(kind="summary",**replay(run,cfg,sink)),allow_nan=False))
