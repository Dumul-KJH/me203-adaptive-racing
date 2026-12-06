"""Offline veto audit for raceline proposals against the real paced supervisor.

A baseline supervisor PASS does not certify a different steering command.
Never send these proposals to hardware. Historical replay is open loop.
"""
import argparse
from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path
import tarfile

from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, TrackState
from racing.field.angled_race import AngledController, AngledCalibration, AngledTuning, AngledSupervisorParams
from racing.field.angled_pace import PacedSupervisor, FastPacePlan
from racing.field.supervisor import SupervisorStop
from racing.fusion.params import FusionParams
from racing.simulation.segment_raceline import PhaseTracker, read_archive, fit, advisory


def veto(supervisor,base,sensors,now,proposal):
    """Return a diagnostic reason, never a new actuator command."""
    d=supervisor.debug
    if base.motor_pwm<=0 or d.latched or d.stop_reason:
        return "supervisor_stop"
    if proposal is None:
        return "no_proposal"
    if not math.isfinite(proposal.steering_rad) or not 0<proposal.motor_pwm<=base.motor_pwm:
        return "new_speed_not_authorized"
    if d.near_wall or d.opening_side or d.turn_dir or d.b_mode!="ANGLED_PAIR":
        return "baseline_geometry"
    if not all(s.fresh(now,.18) for s in (sensors.left,sensors.front,sensors.right)):
        return "stale_or_missing"
    if abs(sensors.left.captured_at_s-sensors.right.captured_at_s)>.10:
        return "side_skew"
    if not all(.09<s.distance_m<=.30 for s in (sensors.left,sensors.right)):
        return "side_clearance"
    if (d.front_bound_source!="ok" or d.front_bound_m is None
            or d.front_bound_m<=supervisor.sp.front_stop_m+.12
            or not supervisor._eligible_front(sensors.front,now,100*proposal.motor_pwm,.12)):
        return "front_budget"
    if (abs(proposal.steering_rad)>supervisor.p.vehicle.max_steering_rad
            or abs(proposal.steering_rad-base.steering_rad)>.08):
        return "steering_difference"
    return "shadow_pass_not_motion_authorization"


def metadata(path):
    with tarfile.open(path,"r:gz") as archive:
        matches=[m for m in archive.getmembers() if m.isfile() and m.name.split("/")[-1]=="config.json"]
        if len(matches)!=1 or matches[0].size>1024*1024:
            raise ValueError("invalid config record")
        return json.load(archive.extractfile(matches[0]))


def build(meta):
    if meta.get("tool")!="angled_race" or meta.get("dry") is not False or not meta.get("pace"):
        raise ValueError("real fast paced recording required")
    p=FusionParams()
    p.vehicle=replace(p.vehicle,
        wheelbase_m=meta["legacy_measurements_read_only"]["vehicle"]["wheelbase_m"],
        max_steering_rad=meta["steering_map"]["max_steering_rad"])
    p.speed=replace(p.speed,front_stop_m=meta["supervisor"]["front_stop_m"])
    inner=AngledController(p,AngledCalibration(**meta["calibration"]),AngledTuning(**meta["tuning"]))
    return PacedSupervisor(inner,AngledSupervisorParams(**meta["supervisor"]),FastPacePlan(**meta["pace"]))


def sensor_row(row):
    def sample(name):
        status=RangeStatus(row[name+"_status"])
        return RangeSample(float(row[name+"_captured_at_s"]),status,
                           float(row[name+"_m"]) if status==RangeStatus.OK else None)
    return SensorData(sample("left"),sample("front"),sample("right"))


def replay(reference,model,rows,supervisor):
    tracker=PhaseTracker()
    counts=Counter()
    mismatch=0
    max_pwm_error=0.
    max_steer_error=0.
    terminal=None
    processed=0
    for row in rows:
        now=float(row["now_s"])
        sensors=sensor_row(row)
        try:
            base=supervisor.step(sensors,TrackState(now),now)
        except SupervisorStop as exc:
            terminal=exc.reason
            counts["supervisor_terminal"]+=1
            break
        processed+=1
        ep=abs(base.motor_pwm-float(row["motor_pwm"]))
        es=abs(base.steering_rad-float(row["steering_rad"]))
        mismatch+=int(ep>1e-6 or es>1e-6)
        max_pwm_error=max(max_pwm_error,ep)
        max_steer_error=max(max_steer_error,es)
        tracker.feed(now,row["duty_applied"],row["debug"]["turn_dir"])
        out=advisory(reference,tracker.key,tracker.travel,model,row)
        angle=out.get("advisory_steering_rad")
        proposal=None if angle is None else ControlCommand(min(base.motor_pwm,float(row["motor_pwm"])),angle)
        reason=veto(supervisor,base,sensors,now,proposal)
        counts[reason]+=1
    return dict(rows=len(rows),processed=processed,counts=dict(counts),baseline_mismatch=mismatch,
                max_pwm_error=max_pwm_error,max_steer_error_rad=max_steer_error,
                terminal=terminal,actuation_enabled=False,physical_pose_verified=False,
                supervisor_replayed=True,counterfactual_motion_verified=False)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--reference",type=Path,required=True)
    ap.add_argument("--train",type=Path,required=True)
    ap.add_argument("--validate",type=Path,required=True)
    args=ap.parse_args(argv)
    if args.train.resolve()==args.validate.resolve():
        ap.error("train and validate must differ")
    reference=json.loads(args.reference.read_text())
    model=fit(read_archive(args.train))
    result=replay(reference,model,read_archive(args.validate),build(metadata(args.validate)))
    print(json.dumps(result,allow_nan=False))


if __name__=="__main__":
    main()
