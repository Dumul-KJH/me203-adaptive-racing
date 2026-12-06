"""Deterministic low-speed pose-estimation experiment; synthetic truth only.

The filter sees nominal command-derived speed, not the simulated true speed.
Each tick contains one completed sonar capture at that tick's time.
Does not simulate capture/delivery delay, vehicle collision, camera or control.
"""
import argparse
import json
import math
import random
from dataclasses import replace

from racing.interfaces import RangeSample, RangeStatus
from racing.simulation.measured_track import Dimensions, simulator_track, advance
from racing.simulation.pose_filter import PoseFilter, Mount, wrap
from racing.simulation.geometry import world, ray_hit


def benchmark(case="nominal", seed=42, count=64, ensemble=False):
    if case not in ("nominal","dropout","reassembled","unmodeled_lengths"):
        raise ValueError("unknown synthetic case")
    dims=Dimensions()
    truth_dims=replace(dims,radius=.40,width=.42) if case=="reassembled" else dims
    if case=="unmodeled_lengths":
        truth_dims=replace(dims,top=.819,bottom=1.50,long_side=3.21,width=.435)
    track=simulator_track(dims)
    truth_track=simulator_track(truth_dims)
    # Mount positions from repository field measurements; not independently
    # remeasured. Start at the first left bend tangent, not an official start.
    mounts={"left":Mount(.18,.075,math.pi/2),
            "front":Mount(.261,0.,0.),
            "right":Mount(.18,-.075,-math.pi/2)}
    truth=(dims.top,-.03,0.)
    start=(truth[0]-.025,truth[1]+.015,.03)
    if ensemble:
        from racing.simulation.map_ensemble import MapEnsemble
        pf=MapEnsemble(mounts,start,count=count,seed=seed,dimensions=dims)
    else:
        pf=PoseFilter(track,mounts,start,count=count,seed=seed)
    rng=random.Random(seed+101)
    dead=start
    speed=.30
    steer=math.atan(.18/.50)
    dt=.04
    steps=50
    errors,dead_errors,nominal_errors=[],[],[]
    statuses={}
    for i in range(steps+1):
        now=i*dt
        if i:
            truth=advance(truth,.27*dt,math.tan(steer)/.18)
            dead=advance(dead,speed*dt,math.tan(steer)/.18)
        pf.predict(now,speed,steer)
        name=("left","front","right")[i%3]
        mount=mounts[name]
        yaw=truth[2]+mount.yaw_rad
        hit=ray_hit(world((mount.x_m,mount.y_m),truth),
                    (math.cos(yaw),math.sin(yaw)),truth_track.walls,1.)
        # A dropout window exercises the abstention gate. Far or grazing
        # returns are unavailable, not asserted as free space.
        distance=None if hit is None else hit[0]+rng.gauss(0,.012)
        if (case=="dropout" and .60<=now<=1.40) or hit is None or hit[1]<.25 or not .02<=distance<=1.:
            sample=RangeSample(now,RangeStatus.TIMEOUT)
        else:
            sample=RangeSample(now,RangeStatus.OK,distance)
        status=pf.observe(name,sample)
        statuses[status]=statuses.get(status,0)+1
        report=pf.report()
        error=math.hypot(report["x_m"]-truth[0],report["y_m"]-truth[1])
        errors.append(error)
        dead_errors.append(math.hypot(dead[0]-truth[0],dead[1]-truth[1]))
        if report["nominal_hypothesis"]:
            nominal_errors.append(error)
        if case=="dropout" and .84<=now<=1.40:
            assert not report["nominal_hypothesis"]
    return dict(case=case,seed=seed,count=count,ensemble=ensemble,ticks=steps+1,
                rmse_m=math.sqrt(sum(e*e for e in errors)/len(errors)),
                dead_reckoning_rmse_m=math.sqrt(sum(e*e for e in dead_errors)/len(errors)),
                final_error_m=errors[-1],max_error_m=max(errors),
                nominal_ticks=len(nominal_errors),
                nominal_max_error_m=max(nominal_errors,default=None),
                nominal_over_10cm=sum(e>.10 for e in nominal_errors),
                truth_rear_axle_inside=truth_track.contains(truth[:2]),
                statuses=statuses,usable_for_control=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--particles",type=int,default=64)
    ap.add_argument("--seed",type=int,default=42)
    ap.add_argument("--ensemble",action="store_true")
    args=ap.parse_args()
    for case in ("nominal","dropout","reassembled","unmodeled_lengths"):
        print(json.dumps(benchmark(case,args.seed,args.particles,ensemble=args.ensemble),allow_nan=False),flush=True)


if __name__=="__main__":
    main()
