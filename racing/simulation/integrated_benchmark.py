"""Matched low-speed baseline vs integrated strategy; synthetic geometry only."""
import argparse
from collections import Counter
from dataclasses import replace
import json
import math

from racing.interfaces import ControlCommand
from racing.fusion.controller import FusionController
from racing.fusion.params import FusionParams
from racing.field.supervisor import SupervisedController, SupervisorParams, SupervisorStop
from racing.simulation.integrated_racing import IntegratedFusion,StrategyConfig
from racing.simulation.local_arc_benchmark import environment
from racing.simulation.measured_track import Dimensions,simulator_spec,segments
from racing.simulation.tracks import build_track
from racing.simulation.vehicle import Vehicle
from racing.simulation.sensors import SensorRig
from racing.simulation.forward_camera import ForwardCameraRig
from racing.simulation.geometry import clearance


def field_hypothesis():
    # slow-08 field configuration; no changes to the actual hardware profile.
    p=FusionParams()
    p.vehicle.max_steering_rad=math.atan(.18/.5475)
    p.ultrasonic.max_range_m=1.
    p.steering.lookahead_m=.55
    p.corner.side_near_m=.10
    return p


class CameraRequired(FusionController):
    def step(self,sensors,track,now):
        cmd=super().step(sensors,track,now)
        if not self.debug.camera_ok:
            self.debug.mode="CAMERA_UNAVAILABLE"
            return ControlCommand(0.,cmd.steering_rad)
        return cmd


def mapped_command(cmd):
    # Existing slow-08 25--30% moving-duty interval. Steering ratio
    # interpolated from the two measured circle limits; no motor dynamics fit.
    duty=0. if cmd.motor_pwm<=0 else max(25.,min(30.,cmd.motor_pwm*100))
    wheel=cmd.steering_rad
    if wheel<0:
        wheel*=math.atan(.18/.465)/math.atan(.18/.5475)
    return ControlCommand(duty/100,wheel)


def benchmark(case="nominal",mode="integrated",seed=42,duration=120.,strict_front=True,config=StrategyConfig(),mounted_camera=False,post_s_trial=False):
    if case not in ("nominal","delayed","dropout","reassembled") or mode not in ("baseline","integrated") or not 0<duration<=180:
        raise ValueError("invalid benchmark")
    d=Dimensions()
    if case=="reassembled":
        d=replace(d,width=.42,radius=.40,top=.80,long_side=3.18)
    spec=simulator_spec(d);spec["arc_step_deg"]=5.
    track=build_track(spec)
    start=.25
    goal=3*track.length
    if post_s_trial:
        # Use the polyline track's segment lengths (the arc chord approximation
        # differs slightly from the analytical centreline). Locate upper_right
        # by its known simulator generation order, not by controller truth.
        # Initial position in the middle of the post-S straight, target after C6.
        segs=segments(d)
        straight=next(i for i,s in enumerate(segs) if s.label=="upper_right")
        before=sum(s.length for s in segs[:straight])
        start=before+segs[straight].length/2
        goal=track.length-start+.25
    x,y=track.at(start);a,b=track.at(start+.001)
    car=Vehicle(x,y,math.atan2(b-y,a-x))
    cfg,plant=environment(case)
    rig=(ForwardCameraRig if mounted_camera else SensorRig)(cfg,seed)
    p=field_hypothesis()
    inner=IntegratedFusion(p,config) if mode=="integrated" else CameraRequired(p)
    # Strict default: TIMEOUT is unknown. Optional comparison mirrors the
    # existing field supervisor's range assumption, NOT an echo guarantee.
    sup=SupervisedController(inner,SupervisorParams(.20,.3962,None if strict_front else 1.))
    if post_s_trial and mode=="integrated":
        # Test-only hypothesis: this isolates C6 control from the upstream
        # landmark detector, not an automatic localization success.
        inner.landmark.state="post_s_candidate"
        inner.landmark.candidate_at=0.
    reasons=Counter();strategies=Counter();transitions=[]
    dt=.04;elapsed=0.;progress=0.;previous=start
    gap=clearance(car.footprint(plant),track.walls)
    outcome="time_limit";last_state=None
    if gap<=0 or not all(track.contains(q) for q in car.footprint(plant)):
        outcome="initial_collision"
    else:
        for i in range(math.ceil(duration/dt)):
            now=i*dt
            sonar,camera=rig.sample(now,car,track)
            if mode=="integrated":inner.observe_raw(sonar,now)
            try:
                proposed=sup.step(sonar,camera,now)
            except SupervisorStop as exc:
                outcome="supervisor_stop:"+exc.reason
                break
            applied=mapped_command(proposed)
            reasons[sup.debug.mode]+=1
            if mode=="integrated":
                inner.record_applied(now,applied.motor_pwm*100,applied.steering_rad)
                report=inner.report()
                strategies[report["reason"]]+=1
                state=(report["state"],report["direction"],report["post_s_candidate"])
                if state!=last_state:
                    transitions.append(dict(at_s=now,progress_m=progress,**report))
                    last_state=state
            hit,gap_now,used=car.advance(applied,dt,plant,track.walls)
            gap=min(gap,gap_now);elapsed=now+used
            s,_=track.project((car.x,car.y))
            progress+=(s-previous+track.length/2)%track.length-track.length/2
            previous=s
            if hit:
                outcome="collision";break
            if progress>=goal:
                outcome="completed";break
    return dict(case=case,mode=mode,strict_front=strict_front,mounted_camera=mounted_camera,post_s_trial=post_s_trial,goal_progress_m=goal,assumed_post_s=bool(post_s_trial and mode=="integrated"),outcome=outcome,elapsed_s=elapsed,
                progress_m=progress,laps_completed=max(0,min(3,int(progress/track.length))),
                minimum_model_wall_clearance_m=gap,reasons=dict(reasons),strategies=dict(strategies),
                transitions=transitions,geometry_camera_surrogate=True,usable_for_control=False)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--duration",type=float,default=120.)
    ap.add_argument("--field-timeout-assumption",action="store_true")
    ap.add_argument("--mounted-camera",action="store_true")
    ap.add_argument("--post-s-trial",action="store_true",help="conditional isolated final-corner experiment")
    args=ap.parse_args()
    for case in ("nominal","delayed","dropout","reassembled"):
        for mode in ("baseline","integrated"):
            print(json.dumps(benchmark(case,mode,duration=args.duration,
                             strict_front=not args.field_timeout_assumption,mounted_camera=args.mounted_camera,post_s_trial=args.post_s_trial),allow_nan=False),flush=True)
