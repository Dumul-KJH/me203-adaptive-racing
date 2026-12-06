"""Offline local-control benchmark on measured-geometry hypotheses.

The SensorRig camera is a geometry surrogate in the rear-axle frame, not the
real low-mounted camera or a replay of its errors. Front TIMEOUT is unknown.
All dynamics except nominal dimensions and the low-speed cap are assumptions.
Ground truth is used only by the simulator, sensors and evaluation.
"""
import argparse
from collections import Counter
from dataclasses import replace
import json
import math

from racing.simulation.measured_track import Dimensions, simulator_spec
from racing.simulation.tracks import build_track
from racing.simulation.vehicle import Vehicle
from racing.simulation.geometry import clearance
from racing.simulation.sensors import SensorRig
from racing.simulation.local_arc_control import LocalArcController,MOUNTS
from racing.simulation.temporal_arc_control import TemporalArcController
from racing.interfaces import STOP_REQUEST


def environment(case):
    noisy=case in ("delayed","reassembled")
    ranges={}
    for name,(x,y,yaw) in MOUNTS.items():
        ranges[name]=dict(x_m=x,y_m=y,yaw_rad=yaw,period_s=.12,
            delay_s=.04 if noisy else 0.,noise_std_m=.012 if noisy else 0.,
            timeout_probability=.05 if noisy else 0.,missing_probability=0.,
            min_incidence_cos=.25,max_range_m=1.,
            drop_probability=.05 if noisy else 0.,drop_windows=[],
            timeout_windows=[(1.,2.)] if case=="dropout" and name=="front" else [],
            missing_windows=[])
    ranges["camera"]=dict(period_s=.08,delay_s=.08 if noisy else 0.,
        noise_std_m=.012 if noisy else 0.,drop_probability=.05 if noisy else 0.,
        invalid_probability=0.,invalid_windows=[],drop_windows=[],
        range_m=.65,sample_spacing_m=.04,fov_rad=math.radians(54))
    vehicle=dict(wheelbase_m=.18,width_m=.15,length_m=.31,front_extent_m=.27,
                 max_steering_rad=math.atan(.18/.465),speed_per_pwm_mps=.317/.30,
                 pwm_deadzone=0.,max_speed_mps=.317,acceleration_mps2=.6,
                 deceleration_mps2=.6,max_substep_m=.025,max_substep_yaw_rad=.03)
    return ranges,vehicle


def benchmark(case="nominal",mode="arc",seed=42,duration=120.):
    if case not in ("nominal","delayed","dropout","reassembled") or not 0<duration<=180:
        raise ValueError("invalid scenario")
    d=Dimensions()
    if case=="reassembled":
        d=replace(d,width=.42,radius=.40,top=.80,long_side=3.18)
    spec=simulator_spec(d)
    spec["arc_step_deg"]=5.
    track=build_track(spec)
    start=.25
    x,y=track.at(start); a,b=track.at(start+.001)
    car=Vehicle(x,y,math.atan2(b-y,a-x))
    cfg,plant=environment(case)
    rig=SensorRig(cfg,seed)
    temporal=mode in ('adaptive','temporal')
    controller=TemporalArcController(memory=mode=='temporal') if temporal else LocalArcController(mode)
    previous_cmd=STOP_REQUEST
    previous=start; progress=0.; elapsed=0.; blocked=0.; min_gap=clearance(car.footprint(plant),track.walls)
    reasons=Counter(); outcome="time_limit"; moving_ticks=0; dt=.04
    if min_gap<=0 or not all(track.contains(p) for p in car.footprint(plant)):
        outcome="initial_collision"
    else:
        for i in range(math.ceil(duration/dt)):
            now=i*dt
            sonar,camera=rig.sample(now,car,track)
            if temporal:
                cmd=controller.step(sonar,camera,now,nominal_speed=.317*previous_cmd.motor_pwm/.30,
                                    applied_steer=previous_cmd.steering_rad)
            else:
                cmd=controller.step(sonar,camera,now)
            previous_cmd=cmd
            reasons[controller.last_reason]+=1
            moving_ticks+=int(cmd.motor_pwm>0)
            hit,gap,used=car.advance(cmd,dt,plant,track.walls)
            elapsed=now+used
            min_gap=min(min_gap,gap)
            current,_=track.project((car.x,car.y))
            progress+=(current-previous+track.length/2)%track.length-track.length/2
            previous=current
            blocked=blocked+1 if cmd.motor_pwm==0 and car.speed<.01 else 0
            if hit:
                outcome="collision";break
            if progress>=3*track.length:
                outcome="completed";break
            if blocked*dt>=1.:
                outcome="blocked";break
    return dict(case=case,mode=mode,seed=seed,outcome=outcome,
                elapsed_s=elapsed,progress_m=progress,track_length_m=track.length,
                laps_completed=max(0,min(3,int(progress/track.length))),
                minimum_model_wall_clearance_m=min_gap,moving_ticks=moving_ticks,
                reasons=dict(reasons),path_sources=controller.source_counts if temporal else {},
                geometry_camera_surrogate=True,
                actual_camera_verified=False,usable_for_control=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--duration",type=float,default=120.)
    args=ap.parse_args()
    for case in ("nominal","delayed","dropout","reassembled"):
        for mode in ("pursuit","arc","adaptive","temporal"):
            print(json.dumps(benchmark(case,mode,duration=args.duration),allow_nan=False),flush=True)


if __name__=="__main__":
    main()
