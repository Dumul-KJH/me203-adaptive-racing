"""Low-speed integrated runtime feasibility benchmark; no actual hardware.

The entrance pattern is synthetic, NOT a metric simulation of the entrance.
After that prefix the plant starts at a chosen physical pose on the closed
map. The estimator does not receive this pose. Subsequent motion uses the
runtime's guarded command, with explicit plant speed and steering dynamics.
"""
import argparse
from collections import Counter
import json
import math

import numpy as np
from scipy.spatial import cKDTree

from racing.interfaces import RangeSample, RangeStatus, SensorData
from racing.field.segment_runtime import EntryRacelineShadow
from racing.field.angled_race import AngledSupervisorParams
from racing.fusion.params import FusionParams
from racing.simulation.geometry import ray_hit, world
from racing.simulation.measured_track import Dimensions, samples, simulator_track
from racing.simulation.segment_closed_loop import LocalMap, Reference, DISKS, DISK_RADIUS
from racing.simulation.segment_raceline import generate, MOUNTS, NAMES, speed
from racing.simulation.segment_timeout_guard import MapTimeoutGuard


def benchmark(model,ref,seed=7,start_s=.02,offset=0.,heading=0.,scale=1.,
              drop=.0,noise=.005,delay=.008,max_seconds=150.,entry_cap=30,straight_cap=30,corner_cap=25,narrow_prefix=False,map_timeout=False):
    rng=np.random.default_rng(seed)
    p=FusionParams()
    from dataclasses import replace
    p.vehicle=replace(p.vehicle,max_steering_rad=.3844,wheelbase_m=.18)
    p.speed=replace(p.speed,front_stop_m=.17)
    sp=AngledSupervisorParams(front_stop_m=.17,v_max_mps=.60,front_reliable_range_m=1.,
                              side_contact_m=.04,front_age_credit_s=.08)
    d=Dimensions(width=.42)
    bridge=MapTimeoutGuard(model,d) if map_timeout else None
    controller=EntryRacelineShadow(model,ref,p,sp,seed,entry_cap,straight_cap,corner_cap,bridge)
    walls=simulator_track(d).walls
    cloud=cKDTree(np.asarray([q[:2] for q in samples(d,.005)]))
    dt=.032; now=10.; latest={n:RangeSample(now,RangeStatus.MISSING) for n in NAMES}
    duty=steer=0.; transitions=[]; counts=Counter(); reasons=Counter(); peak_entry=0.
    # Exercise only the topological entry prefix, not invented gate geometry.
    # Three full pair cycles, four full open-left cycles.
    for i in range(21):
        j=i%3; now+=dt
        z=((.035,.80,.042) if narrow_prefix else (.165,.80,.173))[j]
        if narrow_prefix and i>=9 and j==2:
            z=.173
        if i>=9 and j==0:
            z=None
        latest[NAMES[j]]=RangeSample(now-delay,RangeStatus.OK,z) if z is not None else RangeSample(now-delay,RangeStatus.TIMEOUT)
        out=controller.step(SensorData(*(latest[n] for n in NAMES)),now,duty,steer)
        counts[out.state]+=1
        reasons[out.reason]+=1
        if not transitions or transitions[-1]!=out.state:transitions.append(out.state)
        duty=100*out.guarded.motor_pwm;steer=out.guarded.steering_rad
        peak_entry=max(peak_entry,duty)
        if out.state=="STOP":
            return dict(status="prefix_stop",reason=out.reason,transitions=transitions,entry_cap=entry_cap,straight_cap=straight_cap,corner_cap=corner_cap,
                        simulated_only=True,entrance_geometry_verified=False,actuation_enabled=False)
    if controller.entry.state!="ENTRY_OPEN":
        return dict(status="prefix_not_open",reason=controller.entry.reason,transitions=transitions,entry_cap=entry_cap,straight_cap=straight_cap,corner_cap=corner_cap,
                    simulated_only=True,entrance_geometry_verified=False,actuation_enabled=False)
    true_s=model.total+start_s
    pos,h=model.pose(np.array([[true_s,offset,heading,1.]]))
    pos=pos[0];h=float(h[0]);v=speed(duty)*scale
    initial_s=true_s;min_gap=math.inf;handoff=None;errors=[];why="time_limit";status="timeout"
    terminal_snapshot=None; peak_tracking=0.; speed_sum=0.; motion_ticks=0
    for i in range(int(max_seconds/dt)):
        j=i%3;now+=dt
        mx,my,mh=MOUNTS[j]
        hit=ray_hit(world((mx,my),(*pos,h)),(math.cos(h+mh),math.sin(h+mh)),walls,1.)
        eps=rng.normal(0,noise*(2 if j==1 else 1));miss=rng.random()<drop
        z=hit[0]+eps if hit and hit[0]>.02 and hit[1]>=.35 and not miss else None
        if z is not None and z<=0:z=None
        latest[NAMES[j]]=RangeSample(now-delay,RangeStatus.OK,z) if z is not None else RangeSample(now-delay,RangeStatus.TIMEOUT)
        out=controller.step(SensorData(*(latest[n] for n in NAMES)),now,duty,steer)
        counts[out.state]+=1
        reasons[out.reason]+=1
        if not transitions or transitions[-1]!=out.state:transitions.append(out.state)
        if out.state=="TRACKING" and handoff is None:
            handoff=(i+1)*dt
        if controller.filter is not None and not controller.filter.lost:
            report=controller.filter.report([])
            if report is not None:errors.append(float(np.linalg.norm(report[2]-pos)))
        if out.state=="STOP":
            status="runtime_stop";why=out.reason
            report=controller.filter.report([]) if controller.filter is not None else None
            terminal_snapshot=dict(true_s_m=float(true_s%model.total),
                previous_pwm_pct=duty,actual_speed_mps=v,mapped_steering_rad=steer,
                proposed_pwm_pct=100*out.proposal.motor_pwm,
                proposed_steering_rad=out.proposal.steering_rad,
                posterior_mean=report[0].tolist() if report is not None else None,
                posterior_std=report[1].tolist() if report is not None else None,
                echoes={n:dict(status=q.status.value,distance_m=q.distance_m,
                               age_s=now-q.captured_at_s) for n,q in latest.items()})
            break
        duty=100*out.guarded.motor_pwm
        if handoff is None:peak_entry=max(peak_entry,duty)
        else:peak_tracking=max(peak_tracking,duty)
        goal=out.guarded.steering_rad
        steer+=float(np.clip(goal-steer,-6*dt,6*dt))
        target=speed(duty)*scale
        v+=float(np.clip(target-v,-3*dt,2*dt))
        speed_sum+=v;motion_ticks+=1
        dh=v*math.tan(steer)/.18*dt
        pos+=v*dt*np.array([math.cos(h+dh/2),math.sin(h+dh/2)])
        h+=dh
        true_s=float(model.project(pos[None,:],np.array([true_s+v*dt]))[0])
        gap=.21-DISK_RADIUS-cloud.query(pos+DISKS[:,None]*[math.cos(h),math.sin(h)])[0].max()
        min_gap=min(min_gap,float(gap))
        if gap<=0:
            status="footprint_bound_violation";why="sampled_gap";break
        if true_s-initial_s>=3*model.total:
            status="complete";why="three_model_laps";break
    return dict(status=status,reason=why,seed=seed,start_s=start_s,offset=offset,heading=heading,
                scale=scale,drop=drop,entry_cap=entry_cap,straight_cap=straight_cap,corner_cap=corner_cap,
                peak_entry_pct=peak_entry,peak_tracking_pct=peak_tracking,
                mean_plant_speed_mps=speed_sum/max(1,motion_ticks),terminal_snapshot=terminal_snapshot,
                narrow_prefix=narrow_prefix,map_timeout=map_timeout,reason_counts=dict(reasons),synthetic_prefix_s=21*dt,transitions=transitions,counts=dict(counts),
                handoff_s=handoff,time_s=round((i+1)*dt,3),
                synthetic_elapsed_s=round((i+22)*dt,3),distance_m=round(true_s-initial_s,4),
                laps=(true_s-initial_s)/model.total,minimum_sampled_gap_m=min_gap if math.isfinite(min_gap) else None,
                median_pose_error_m=float(np.median(errors)) if errors else None,
                compute_ms_p95=float(np.percentile(controller.compute_ms,95)),
                simulated_only=True,entrance_geometry_verified=False,actuation_enabled=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--quick",action="store_true")
    ap.add_argument("--profile",choices=("low","80/50","100/80"),default="low")
    ap.add_argument("--narrow-prefix",action="store_true")
    ap.add_argument("--map-timeout",action="store_true",help="simulation-only map clearance for front timeout")
    ap.add_argument("--entry-cap",type=int,choices=(30,50,60,80),default=30)
    args=ap.parse_args()
    model=LocalMap(Dimensions(width=.42));ref=Reference(generate(margin=.075))
    cases=[dict(seed=7),dict(seed=19,start_s=.12,offset=.02,heading=.08,scale=.93,drop=.10)]
    if not args.quick:
        cases.extend([dict(seed=41,start_s=.20,offset=-.02,heading=-.08,scale=1.07,drop=.10),
                      dict(seed=11,start_s=.02,noise=0.)])
    straight,corner={"low":(30,25),"80/50":(80,50),"100/80":(100,80)}[args.profile]
    for kw in cases:
        print(json.dumps(benchmark(model,ref,entry_cap=args.entry_cap,straight_cap=straight,corner_cap=corner,narrow_prefix=args.narrow_prefix,map_timeout=args.map_timeout,**kw),allow_nan=False),flush=True)


if __name__=="__main__":
    main()
