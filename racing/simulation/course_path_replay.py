"""Replay course-path advisory output on real recorded baseline commands.

No counterfactual motion simulation. Only assert known start for recordings
whose physical starting position and direction are independently known.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
from racing.simulation.integrated_replay import aligned
from racing.simulation.course_path_guard import CoursePathGuard


def replay(run,known_start=False,trace=None):
    meta=json.loads((run/"config.json").read_text())
    if meta.get("dry") is not False or meta.get("pc_fake") is not False or meta.get("camera_control") is not True:
        raise ValueError("real camera-guided practice recording required")
    p=meta["fusion_params"]
    g=CoursePathGuard(p["vehicle"]["wheelbase_m"],p["steering"]["lookahead_m"],
                      p["vehicle"]["max_steering_rad"],p["speed"]["front_stop_m"],
                      p["corner"]["side_near_m"],known_start=known_start)
    counts=Counter()
    changed=stops=removed=wrong_before=wrong_after=0
    prev=None;transitions=[];t0=None
    for a,c in aligned(run):
        t=float(a["now_s"])
        if t0 is None:t0=t
        pwm=float(a["motor_pwm"]);steer=float(a["steering_rad"])
        def number(k):return float(a[k]) if a[k] else None
        ranges={n:(float(a[n+"_captured_at_s"]),a[n+"_status"],number(n+"_m"))
                for n in ("left","front","right")}
        valid=a["track_valid"]=="1"
        z=g.step(t,float(a["track_captured_at_s"]) if valid else t-1,
                 json.loads(a["track_centerline"] or "[]") if valid else [],
                 number("track_corner_distance_m"),number("track_curvature_inv_m"),
                 ranges,pwm,steer,json.loads(a["detail"])["near_wall"])
        counts[z["reason"]]+=1
        changed+=int(abs(z["steering_rad"]-steer)>.05)
        stops+=int(pwm>0 and z["motor_pwm"]<=0)
        removed+=int(pwm<=0 and z["motor_pwm"]>0)
        if pwm>0 and z["active"] and z["expected_direction"]:
            d=z["expected_direction"]
            wrong_before+=int(d*steer<-.08)
            wrong_after+=int(z["motor_pwm"]>0 and d*z["steering_rad"]<-.08)
        state=(z["expected_corner"],z["active"])
        if state!=prev:
            transitions.append(dict(at_s=t-t0,corner=state[0],active=state[1],reason=z["reason"]))
            prev=state
        if trace is not None:trace(dict(at_s=t-t0,baseline_pwm=pwm,baseline_steer_rad=steer,**z))
        g.record_applied(float(c["t"]),float(c["duty_applied"]),float(c["wheel_expected_rad"]))
    return dict(run=run.name,known_start_assumed=known_start,evaluated_ticks=sum(counts.values()),
                reasons=dict(counts),changed_steering_ticks=changed,new_stop_ticks=stops,
                removed_stop_ticks=removed,opposing_active_before=wrong_before,
                opposing_active_after=wrong_after,transitions=transitions,
                physical_position_verified=False,closed_loop_verified=False,usable_for_control=False)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run",type=Path)
    ap.add_argument("--known-start",action="store_true")
    ap.add_argument("--trace",action="store_true")
    args=ap.parse_args()
    sink=(lambda x:print(json.dumps(dict(kind="tick",**x),allow_nan=False))) if args.trace else None
    print(json.dumps(dict(kind="summary",**replay(args.run,args.known_start,sink)),allow_nan=False))
