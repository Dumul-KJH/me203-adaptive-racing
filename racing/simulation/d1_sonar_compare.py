"""Sonar controller comparison reusing existing track, ray and footprint models.
Closed track only: excludes entry, traffic light, servo mapping and gate closure.
No hardware. Model completion is NOT physical completion.
"""
import argparse,json,math
from collections import Counter
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from racing.simulation.measured_track import Dimensions,samples,simulator_track
from racing.simulation.segment_closed_loop import LocalMap,DISKS,DISK_RADIUS
from racing.simulation.segment_raceline import MOUNTS,NAMES,speed
from racing.simulation.geometry import ray_hit,world
from racing.field.angled_race import AngledController,AngledCalibration,AngledTuning,resolve_m1
from racing.field.angled_pace import FastPacePlan,SegmentFastPacePlan,PacedSupervisor,corrected_copy
from racing.field.supervisor import SupervisorStop
from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState

def run(data,profile,seed,scale=1.,drop=0.):
    p,_,sp,_=resolve_m1(corrected_copy(data),AngledTuning())
    plan=(FastPacePlan(straight_pct=80,corner_pct=50,early_turn_enabled=1) if profile=='v6-config'
          else SegmentFastPacePlan(straight_pct=100,corner_pct=80,early_turn_enabled=1,age_prediction=int(profile=='d1')))
    c=AngledCalibration(general_arc_relax_fraction=.08,early_turn_enabled=True,
        segment_fast_approach=profile!='v6-config',segment_s_exit=profile!='v6-config',
        straight_right_offset_m=.015 if profile!='v6-config' else 0.)
    sup=PacedSupervisor(AngledController(p,c),sp,plan)
    d=Dimensions(width=.45);model=LocalMap(d);walls=simulator_track(d).walls
    cloud=cKDTree(np.asarray([q[:2] for q in samples(d,.005)]))
    pos=np.array([0.,0.]);heading=0.;progress=0.;v=steer=duty=0.;dt=.032
    rng=np.random.default_rng(seed);latest={n:RangeSample(10.,RangeStatus.MISSING) for n in NAMES}
    # Stationary first triplet is ray-cast at the same pose, no fabricated ranges.
    def read(j,now):
        mx,my,mh=MOUNTS[j];hit=ray_hit(world((mx,my),(*pos,heading)),(math.cos(heading+mh),math.sin(heading+mh)),walls,1.)
        distance=hit[0]+rng.normal(0,.003) if hit and hit[0]>.02 and hit[1]>=.35 and rng.random()>=drop else None
        latest[NAMES[j]]=RangeSample(now-.008,RangeStatus.OK,distance) if distance is not None and distance>0 else RangeSample(now-.008,RangeStatus.TIMEOUT)
    for j in range(3):read(j,10.)
    counts=Counter();duties=[];gap=math.inf;status='time_limit';reason='';reversals=0;old=0.
    for i in range(int(120/dt)):
        now=10.+(i+1)*dt;read(i%3,now)
        try:cmd=sup.step(SensorData(*(latest[n] for n in NAMES)),TrackState(now),now)
        except SupervisorStop as e:status='supervisor_stop';reason=e.reason;break
        goal=cmd.steering_rad
        reversals+=int(old*goal<0 and abs(old)>.08 and abs(goal)>.08);old=goal
        # Same outer actuator ramp used by HybridControl on segment modes.
        duty=100*cmd.motor_pwm if profile=='v6-config' else min(100*cmd.motor_pwm,max(25.,duty+(150 if profile=='d1' else 100)*dt))
        counts[sup.debug.pace_reason]+=dt;duties.append(duty)
        steer+=float(np.clip(goal-steer,-6*dt,6*dt))
        v+=float(np.clip(speed(duty)*scale-v,-3*dt,2*dt))
        dh=v*math.tan(steer)/.18*dt
        pos+=v*dt*np.array([math.cos(heading+dh/2),math.sin(heading+dh/2)]);heading+=dh
        progress=float(model.project(pos[None,:],np.array([progress+v*dt]))[0])
        current=.225-DISK_RADIUS-cloud.query(pos+DISKS[:,None]*[math.cos(heading),math.sin(heading)])[0].max();gap=min(gap,float(current))
        if gap<=0:status='footprint_bound_violation';break
        if progress>=3*model.total:status='complete';break
    return dict(profile=profile,seed=seed,scale=scale,drop=drop,status=status,reason=reason,
        time_s=(i+1)*dt,laps=progress/model.total,mean_pwm=float(np.mean(duties)) if duties else None,
        below50_fraction=float(np.mean(np.array(duties)<50)) if duties else None,
        minimum_gap_m=gap if math.isfinite(gap) else None,sign_reversals=reversals,
        reason_seconds=counts,physical_test=False,entry_tested=False)

def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--measurements',type=Path,required=True);a=ap.parse_args()
    data=json.loads(a.measurements.read_text())
    print(json.dumps([run(data,p,seed,scale,drop) for p in ('v6-config','latest','d1')
        for seed,scale,drop in ((7,1.,0.),(19,.85,.05),(29,1.15,.05))],indent=2))
if __name__=='__main__':main()
