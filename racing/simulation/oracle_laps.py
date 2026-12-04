"""Offline exact-pose path tracking on an ideal tube; never a hardware controller.
The reference is an optimizer result on a registered model, not a measured map.
Speed/acceleration/steering dynamics are illustrative, not PWM calibration.
"""
import argparse
from dataclasses import asdict
import json
import math

from racing.simulation.measured_track import Dimensions, advance, length, samples
from racing.simulation.min_curvature import optimize


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def steering_request(curvature, lateral, heading, left_radius=.5475, right_radius=.465):
    raw=math.atan(.18*(curvature+8*lateral+4*wrap(heading)))
    return max(-math.atan(.18/right_radius),min(math.atan(.18/left_radius),raw))


def speed_envelope(curvatures, distances, vmax, lateral_accel, accel, decel):
    """Periodic curvature cap and forward/backward longitudinal acceleration bounds."""
    if not curvatures or len(curvatures)!=len(distances) or not all(
            math.isfinite(v) and v>0 for v in [vmax,lateral_accel,accel,decel,*distances]):
        raise ValueError('invalid speed envelope')
    if not all(math.isfinite(k) for k in curvatures):
        raise ValueError('invalid curvature')
    v2=[min(vmax*vmax,lateral_accel/max(abs(k),1e-9)) for k in curvatures]
    n=len(v2)
    for _ in range(n):
        changed=False
        for i in range(n):
            j=(i+1)%n
            a=min(v2[j],v2[i]+2*accel*distances[i])
            changed|=a<v2[j]-1e-12
            v2[j]=a
        for i in range(n-1,-1,-1):
            j=(i+1)%n
            a=min(v2[i],v2[j]+2*decel*distances[i])
            changed|=a<v2[i]-1e-12
            v2[i]=a
        if not changed:break
    return [math.sqrt(v) for v in v2]


def guarded_step(speed, steer, request, target, dt, lateral_accel, accel, decel, steer_rate):
    """Limit curvature at current speed, then choose a reachable next speed.

    Applies to a kinematic model with piecewise constant steering and linear
    speed. No instantaneous braking; infeasible prior state raises ValueError.
    """
    if not all(math.isfinite(v) for v in (speed,steer,request,target,dt,lateral_accel,accel,decel,steer_rate)) or min(speed,target)<0 or min(dt,lateral_accel,accel,decel,steer_rate)<=0 or max(abs(steer),abs(request))>=math.pi/2:
        raise ValueError('invalid guarded step')
    slew=steer_rate*dt
    reachable_speed=max(0.,speed-decel*dt)
    # Prior speed is the peak if slowing. A newly requested turn cannot rely
    # on braking which has not yet happened.
    angle_cap=math.atan(.18*lateral_accel/max(speed**2,1e-12))
    low=max(steer-slew,-angle_cap)
    high=min(steer+slew,angle_cap)
    if low>high+1e-10:
        raise ValueError('prior steering and speed infeasible')
    applied=max(low,min(high,request))
    curvature=abs(math.tan(applied)/.18)
    cap=math.sqrt(lateral_accel/max(curvature,1e-12))
    speed_next=min(speed+accel*dt,max(reachable_speed,min(target,cap)))
    if max(speed,speed_next)**2*curvature>lateral_accel+1e-9:
        raise ValueError('infeasible lateral limit')
    return applied,speed_next


def reference(d, offsets, step=.01):
    import numpy as np
    from scipy.interpolate import CubicSpline
    knots=len(offsets); total=length(d)
    stride=max(1,math.ceil(total/(knots*.08)))
    nodes=np.array([p[:3] for p in samples(d,total/(knots*stride-.01))[::stride]])
    if len(nodes)!=knots or not np.isfinite(offsets).all():
        raise ValueError('invalid optimized offsets')
    xy=nodes[:,:2]+np.asarray(offsets)[:,None]*np.column_stack((-np.sin(nodes[:,2]),np.cos(nodes[:,2])))
    spline=CubicSpline(np.linspace(0,total,knots+1),np.vstack((xy,xy[0])),bc_type='periodic')
    u=np.linspace(0,total,math.ceil(total/step),endpoint=False)
    p,v,a=spline(u),spline(u,1),spline(u,2)
    k=(v[:,0]*a[:,1]-v[:,1]*a[:,0])/np.linalg.norm(v,axis=1)**3
    return p,np.arctan2(v[:,1],v[:,0]),k


def simulate(d, offsets, vmax=.317, lateral_accel=.6, accel=.6, decel=.6,
             steer_rate=1.5, laps=3, dt=.02, initial_lateral=0., initial_yaw=0., truth=None, guarded=False, reserve=.80):
    """Oracle feedback, finite acceleration and servo slew, ideal constant-width corridor.

    Five disks cover the rectangular footprint. Nearest sampled centre distance
    yields a lower bound on clearance within the ideal tube; subtract a bound
    on intermediate footprint motion. No actual wall/traction/sensor model.
    """
    import numpy as np
    from scipy.spatial import cKDTree
    if not 1<=laps<=3 or not .005<=dt<=.04 or not all(math.isfinite(v) and v>0 for v in
            (vmax,lateral_accel,accel,decel,steer_rate)) or vmax>2.5:
        raise ValueError('invalid simulation settings')
    if not math.isfinite(reserve) or not 0<reserve<=1:
        raise ValueError('invalid lateral reserve')
    truth=d if truth is None else truth
    path,yaws,k=reference(d,offsets)
    n=len(path); ds=np.linalg.norm(np.roll(path,-1,axis=0)-path,axis=1)
    cumulative=np.r_[0.,np.cumsum(ds)]; total=float(cumulative[-1])
    speeds=speed_envelope(k.tolist(),ds.tolist(),vmax,lateral_accel*(reserve if guarded else 1.),accel,decel)
    tree=cKDTree(np.array([p[:2] for p in samples(truth,.005)]))
    disks=-.04+(np.arange(5)+.5)*.31/5
    disk_radius=math.hypot(.031,.075)
    body_radius=math.hypot(.27,.075)
    def gap(pose):
        x,y,h=pose
        centres=np.array([x,y])+disks[:,None]*np.array([math.cos(h),math.sin(h)])
        return float(truth.width/2-disk_radius-tree.query(centres)[0].max())
    def project(pose, idx):
        # Local search only. Never jump to another nearby arm of the S bend.
        ids=np.arange(idx-12,idx+25); i=ids%n
        a=path[i]; ab=path[(i+1)%n]-a
        f=np.clip(np.sum((np.array(pose[:2])-a)*ab,axis=1)/ds[i]**2,0.,1.)
        q=a+f[:,None]*ab
        j=int(np.argmin(np.sum((q-np.array(pose[:2]))**2,axis=1)))
        unwrapped=int(ids[j]); i=int(i[j]); h=float(yaws[i])+float(f[j])*wrap(float(yaws[(i+1)%n]-yaws[i]))
        dx,dy=q[j]-np.array(pose[:2]); lateral=-math.sin(h)*dx+math.cos(h)*dy
        s=float(cumulative[i]+f[j]*ds[i]+(unwrapped//n)*total)
        return unwrapped,i,h,float(lateral),s,float(np.hypot(dx,dy))
    pose=(float(path[0,0]-math.sin(yaws[0])*initial_lateral),
          float(path[0,1]+math.cos(yaws[0])*initial_lateral),float(yaws[0]+initial_yaw))
    speed=0.; steer=0.; idx=0; time=0.; lap_times=[]; progress=0.
    minimum=gap(pose); previous_gap=minimum; max_error=0.; max_speed=0.; max_lat_accel=0.; reason='time_limit'
    lateral_guard_ticks=0
    limit=math.ceil((laps*total/max(.05,min(speeds))*2+10)/dt)
    if minimum<=0:reason='initial_margin_violation'; limit=0
    for _ in range(limit):
        idx,i,h,lateral,s,error=project(pose,idx)
        if s-progress>.20 or s-progress<-.15 or error>.15:
            reason='tracking_lost';break
        progress=max(progress,s);max_error=max(max_error,error)
        while progress>=(len(lap_times)+1)*total and len(lap_times)<laps:
            lap_times.append(time)
        if len(lap_times)==laps:reason='completed';break
        request=steering_request(float(k[i]),lateral,h-pose[2])
        target=speeds[i]
        nominal_steer=steer+max(-steer_rate*dt,min(steer_rate*dt,request-steer))
        nominal_speed=speed+max(-decel*dt,min(accel*dt,target-speed))
        if guarded:
            try:
                steer,speed_next=guarded_step(speed,steer,request,target,dt,lateral_accel,accel,decel,steer_rate)
            except ValueError:
                reason='dynamic_limit_infeasible';break
            lateral_guard_ticks+=int(abs(steer-nominal_steer)>1e-9 or abs(speed_next-nominal_speed)>1e-9)
        else:
            steer,speed_next=nominal_steer,nominal_speed
        travel=(speed+speed_next)*dt/2; curvature=math.tan(steer)/.18
        next_pose=advance(pose,travel,curvature)
        next_gap=gap(next_pose)
        bound=min(previous_gap,next_gap)-travel*(1+abs(curvature)*body_radius)/2
        minimum=min(minimum,bound);pose=next_pose;previous_gap=next_gap
        max_speed=max(max_speed,speed_next)
        max_lat_accel=max(max_lat_accel,max(speed,speed_next)**2*abs(curvature))
        speed=speed_next;time+=dt
        if bound<=0:reason='tube_margin_violation';break
    return dict(reason=reason,laps_completed=len(lap_times),elapsed_s=time,lap_crossings_s=lap_times,
                path_length_m=total,min_tube_clearance_bound_m=minimum,max_tracking_error_m=max_error,
                max_speed_mps=max_speed,max_lateral_accel_mps2=max_lat_accel,
                speed_cap_mps=vmax,lateral_accel_assumed=lateral_accel,accel_assumed=accel,
                decel_assumed=decel,steer_rate_assumed=steer_rate,initial_lateral_m=initial_lateral,
                initial_yaw_rad=initial_yaw,truth_dimensions=asdict(truth),
                guarded=guarded,planning_reserve=reserve if guarded else 1.,
                lateral_guard_ticks=lateral_guard_ticks,
                lateral_limit_met=max_lat_accel<=lateral_accel+1e-9,
                exact_pose=True,usable_for_control=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--vmax',type=float,default=.317)
    ap.add_argument('--laps',type=int,default=3)
    args=ap.parse_args()
    d=Dimensions(); r=optimize(d,margin=.04)
    if not r['solver_success'] or not r['candidate']['sampled_conditions_met']:
        raise SystemExit('reference optimization failed')
    print(json.dumps(simulate(d,r['knot_offsets_m'],vmax=args.vmax,laps=args.laps),allow_nan=False))


if __name__=='__main__':main()
