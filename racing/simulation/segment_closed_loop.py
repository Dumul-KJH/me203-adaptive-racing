"""Sonar-only closed-loop raceline benchmark. Offline, no actuator imports.

The sonar controller sees only its registered initial pose prior, delayed
range observations and nominal applied motion commands. Truth is used only
by the plant, virtual sensors, scoring, and explicitly labelled oracle mode.
No real pose or baseline turn label is used to reset the sonar estimator.
This is a matched-model feasibility experiment, NOT physical safety approval.
"""
import argparse
from collections import Counter
from dataclasses import replace
import json
import math

import numpy as np
from scipy.spatial import cKDTree

from racing.simulation.geometry import ray_hit, world
from racing.simulation.measured_track import Dimensions, advance, length, samples, segments, simulator_track
from racing.simulation.segment_localization import Lookup
from racing.simulation.segment_raceline import generate, MOUNTS, WHEELBASE, LIMIT, RIGHT_LIMIT, speed

DT=.032
DISKS=-.04+(np.arange(5)+.5)*.31/5
DISK_RADIUS=math.hypot(.31/10,.075)


def wrap(x):
    return (x+np.pi)%(2*np.pi)-np.pi


class LocalMap:
    def __init__(self,d):
        self.total=length(d)
        self.table=Lookup(d)
        self.cc=self.table.center[:,:3]
        self.ds=self.table.ds
        self.pieces=[]
        s=0.; pose=(0.,0.,0.)
        for seg in segments(d):
            self.pieces.append((s,pose,seg.length,seg.curvature))
            pose=advance(pose,seg.length,seg.curvature)
            s+=seg.length

    def center(self,progress):
        s=np.asarray(progress)%self.total
        out=np.zeros((len(s),3))
        for a,(x,y,h),length_m,k in self.pieces:
            ix=(s>=a)&(s<a+length_m)
            d=s[ix]-a
            yaw=h+d*k
            if k:
                out[ix]=np.c_[x+(np.sin(yaw)-math.sin(h))/k,
                              y-(np.cos(yaw)-math.cos(h))/k,yaw]
            else:
                out[ix]=np.c_[x+d*math.cos(h),y+d*math.sin(h),yaw]
        return out

    def project(self,q,prior):
        """Project only onto a local band around the predicted progress."""
        base=np.rint(prior/self.ds).astype(int)
        ids=base[:,None]+np.arange(-5,7)[None,:]
        a=self.cc[ids%len(self.cc),:2]
        b=self.cc[(ids+1)%len(self.cc),:2]
        edge=b-a
        u=np.clip(np.sum((q[:,None,:]-a)*edge,axis=2)/np.sum(edge**2,axis=2),0.,1.)
        distance=np.sum((q[:,None,:]-(a+u[:,:,None]*edge))**2,axis=2)
        row=np.arange(len(q)); j=np.argmin(distance,axis=1)
        return (ids[row,j]+u[row,j])*self.ds

    def pose(self,p):
        c=self.center(p[:,0])
        xy=c[:,:2]+p[:,1,None]*np.c_[-np.sin(c[:,2]),np.cos(c[:,2])]
        return xy,c[:,2]+p[:,2]

    def propagate(self,p,v,steer,dt=DT):
        xy,h=self.pose(p)
        travel=v*p[:,3]*dt
        dh=travel*math.tan(steer)/WHEELBASE
        q=xy+travel[:,None]*np.c_[np.cos(h+dh/2),np.sin(h+dh/2)]
        s=self.project(q,p[:,0]+travel)
        c=self.center(s)
        e=np.sum((q-c[:,:2])*np.c_[-np.sin(c[:,2]),np.cos(c[:,2])],axis=1)
        return np.c_[s,e,wrap(h+dh-c[:,2]),p[:,3]]


def stationary_prior(model,reference,batches):
    """One robust observation per channel, with a registered local start prior.

    Cannot establish longitudinal position on a featureless straight. Reject
    insufficient sides, close returns and inconsistent map hypotheses.
    Repeated static readings reduce measurement noise, not state ambiguity.
    """
    measured={}
    for j in range(3):
        values=[float(v) for v in batches.get(j,[]) if v is not None and math.isfinite(v) and 0<v<=1.]
        if any(v<(.15 if j==1 else .05) for v in values):
            return None,"close_return"
        if len(values)>=3:
            measured[j]=float(np.median(values))
    if not all(j in measured and .05<=measured[j]<=.65 for j in (0,2)):
        return None,"paired_stationary_echoes_required"
    base_e=float(reference.xy[0,1]); base_h=float(reference.yaw[0])
    grid=np.meshgrid(np.arange(-.08,.081,.02),
                     base_e+np.arange(-.07,.071,.01),
                     base_h+np.arange(-.24,.241,.04),indexing="ij")
    states=np.column_stack([g.ravel() for g in grid]+[np.ones(grid[0].size)])
    valid=(abs(states[:,1])<=.12)&(abs(states[:,2])<=.60)
    score=-.5*((states[:,0]/.05)**2+((states[:,1]-base_e)/.05)**2+
               ((states[:,2]-base_h)/.16)**2)
    for j,z in measured.items():
        pred=model.table.expected(states,j)
        sigma=.045 if j==1 else .030
        err=np.where(np.isfinite(pred),abs(pred-z),np.inf)
        valid&=err<=3*sigma
        score-=.5*(err/sigma)**2
    if not np.any(valid):
        return None,"stationary_map_mismatch"
    states=states[valid]
    score=score[valid]
    weights=np.exp(score-score.max()); weights/=weights.sum()
    mean=weights@states; spread=np.sqrt(weights@((states-mean)**2))
    if spread[1]>.045 or spread[2]>.18:
        return None,"stationary_pose_ambiguous"
    return (states,weights),"accepted"


class RollingFilter:
    """Local Frenet particles, overlapping segment windows, no oracle anchors."""
    def __init__(self,model,reference,seed,count=512):
        self.model=model
        self.rng=np.random.default_rng(seed)
        self.n=count
        self.p=np.c_[self.rng.normal(0,.03,count),
                     self.rng.normal(reference.xy[0,1],.018,count),
                     self.rng.normal(reference.yaw[0],.07,count),
                     self.rng.uniform(.7,1.3,count)]
        self.w=np.full(count,1/count)
        self.stats=Counter()
        self.lost=False

    def initialize_stationary(self,reference,batches):
        prior,reason=stationary_prior(self.model,reference,batches)
        if prior is None:
            return reason
        states,weights=prior
        self.p=states[self.rng.choice(len(states),size=self.n,p=weights)].copy()
        self.p[:,:3]+=self.rng.normal(0,[.005,.004,.015],(self.n,3))
        self.p[:,3]=self.rng.uniform(.7,1.3,self.n)
        self.w.fill(1/self.n)
        return reason

    def resample(self):
        if 1/np.dot(self.w,self.w)>=self.n*.55:
            return
        c=np.cumsum(self.w); c[-1]=1.
        ids=np.searchsorted(c,(self.rng.random()+np.arange(self.n))/self.n,side="right")
        self.p=self.p[ids].copy()
        self.w.fill(1/self.n)

    def step(self,v,steer,dt=DT):
        if not math.isfinite(dt) or not 0<dt<=.15:
            raise ValueError("invalid particle propagation interval")
        if self.lost:
            return
        p=self.model.propagate(self.p,v,steer,dt=dt)
        p[:,:3]+=self.rng.normal(0,[.018,.009,.05],(self.n,3))*math.sqrt(dt)
        p[:,3]=np.clip(p[:,3]+self.rng.normal(0,.04*math.sqrt(dt),self.n),.55,1.45)
        prior=self.w@self.p[:,0]
        valid=(abs(p[:,1])<.12)&(abs(p[:,2])<.60)&(abs(p[:,0]-prior)<.50)
        self.p=p
        self.w*=valid
        if self.w.sum()<.03:
            self.lost=True
            return
        self.w/=self.w.sum()
        self.resample()

    def observe(self,j,z,transition=False):
        if self.lost or z is None or not .04<z<=1.:
            return
        pred=self.model.table.expected(self.p,j)
        error=np.where(np.isfinite(pred),abs(pred-z),np.inf)
        sigma=.045 if j==1 else .023 if z<.30 else .055
        # Wider measurement uncertainty near turns: finite beam width,
        # discrete lookup and assembly error make a single ray approximate.
        # Still require nontrivial support for the genuine measurement.
        if transition:
            sigma=max(sigma,.065 if j==1 else .040)
        if self.w[error<3*sigma].sum()<.07:
            self.stats["mismatch"]+=1
            return
        self.w*=.08+.92*np.exp(-.5*(error/sigma)**2)
        self.w/=self.w.sum()
        self.stats["accepted"]+=1
        self.resample()

    def observe_timeout(self,j):
        """Weak censored observation: no echo is more likely where the LUT
        predicts no return. Never substitute a numerical range or count it
        as an accepted real echo. A finite predicted ray can still drop out.
        """
        if self.lost:
            return
        pred=self.model.table.expected(self.p,j)
        likelihood=np.where(np.isfinite(pred),.35,.75)
        self.w*=likelihood
        self.w/=self.w.sum()
        self.stats["timeout_observations"]+=1
        self.resample()

    def report(self,motion):
        if self.lost:
            return None
        p=self.p.copy()
        for v,steer in motion:
            p=self.model.propagate(p,v,steer)
        mean=self.w@p
        spread=np.sqrt(self.w@((p-mean)**2))
        xy,yaw=self.model.pose(mean[None,:])
        return mean,spread,xy[0],yaw[0]


class Reference:
    def __init__(self,ref):
        self.xy=np.asarray([[r["x_m"],r["y_m"]] for r in ref["rows"]])
        self.yaw=np.asarray([r["yaw_rad"] for r in ref["rows"]])
        self.k=np.asarray([r["curvature"] for r in ref["rows"]])
        self.n=len(self.xy)
        self.center_total=ref["center_length_m"]
        self.ds=np.linalg.norm(np.roll(self.xy,-1,axis=0)-self.xy,axis=1)
        self.s=np.r_[0,np.cumsum(self.ds)]

    def plan(self,straight,corner=None,lat=2.):
        v=np.minimum(speed(straight),np.sqrt(lat/np.maximum(abs(self.k),1e-6)))
        if corner is not None:
            v=np.minimum(v,np.where(abs(self.k)>=.6,speed(corner),speed(straight)))
        for _ in range(3):
            for i in range(self.n):
                j=(i+1)%self.n
                v[j]=min(v[j],math.sqrt(v[i]**2+4*self.ds[i]))
            for i in range(self.n-1,-1,-1):
                v[i]=min(v[i],math.sqrt(v[(i+1)%self.n]**2+6*self.ds[i]))
        return v

    def command(self,xy,yaw,progress,v,plan):
        i0=round(progress/self.center_total*self.n)
        ids=(i0+np.arange(-20,21))%self.n
        i=ids[np.argmin(np.linalg.norm(self.xy[ids]-xy,axis=1))]
        target_s=(self.s[i]+.24+.05*v)%self.s[-1]
        j=np.searchsorted(self.s,target_s,side="right")-1
        u=(target_s-self.s[j])/self.ds[j]
        target=(1-u)*self.xy[j]+u*self.xy[(j+1)%self.n]
        dx,dy=target-xy
        y=-math.sin(yaw)*dx+math.cos(yaw)*dy
        steer=math.atan2(2*WHEELBASE*y,dx*dx+dy*dy)
        return float(np.clip(steer,-RIGHT_LIMIT,LIMIT)),float(plan[i])


def run(model,reference,plan,mode="sonar",seed=7,scale=1.,drop=.10,
        sensor_ticks=1,command_ticks=2,offset=0.,yaw_error=0.,noise=.01,
        physical_width=.42,max_seconds=176.,stationary_calibration=False):
    if mode not in ("oracle","sonar") or not 0<=sensor_ticks<=4 or not 0<=command_ticks<=4:
        raise ValueError("invalid benchmark mode or lag")
    rng=np.random.default_rng(seed)
    pf=RollingFilter(model,reference,seed) if mode=="sonar" else None
    # Only the simulated plant and scorer receive the actual initial offset.
    d=Dimensions(width=physical_width)
    track=simulator_track(d)
    cloud=cKDTree(np.asarray([p[:2] for p in samples(d,.005)]))
    h=reference.yaw[0]+yaw_error
    pos=reference.xy[0]+offset*np.array([-math.sin(reference.yaw[0]),math.cos(reference.yaw[0])])
    v=vn=steer=truth_s=0.
    calibration="disabled"
    if pf is not None and stationary_calibration:
        # 18 stationary pings, six per channel, from an independent RNG.
        # Do not change the dynamic noise sequence across A/B comparisons.
        init_rng=np.random.default_rng(seed+1000003)
        batches={0:[],1:[],2:[]}
        for tick in range(18):
            j=tick%3
            mx,my,mh=MOUNTS[j]
            hit=ray_hit(world((mx,my),(*pos,h)),(math.cos(h+mh),math.sin(h+mh)),track.walls,1.)
            n=init_rng.normal(0,noise*(2 if j==1 else 1))
            dropped=init_rng.random()<drop
            batches[j].append(hit[0]+n if hit and hit[0]>.02 and hit[1]>=.35 and not dropped else None)
        calibration=pf.initialize_stationary(reference,batches)
        if calibration!="accepted":
            return dict(mode=mode,seed=seed,scale=scale,status="start_rejected",
                        time_s=0.,laps=0.,stationary_calibration=calibration,
                        simulated_only=True,physical_pose_verified=False,
                        actuation_enabled=False,live_supervisor_verified=False)
    commands=[]; motion=[]; observations=[]; latest={}
    gmin=math.inf; pose_errors=[]; progress_errors=[]; heading_errors=[]
    uncertain=slow=0; status="timeout"; stop_channels=[]
    for i in range(max(1,int(max_seconds/DT))):
        t=i*DT
        j=i%3
        mx,my,mh=MOUNTS[j]
        ray=ray_hit(world((mx,my),(*pos,h)),(math.cos(h+mh),math.sin(h+mh)),track.walls,1.)
        # Draw noise independently of geometry, including no-return rays.
        n=rng.normal(0,noise*(2 if j==1 else 1)); dropped=rng.random()<drop
        z=ray[0]+n if ray and ray[0]>.02 and ray[1]>=.35 and not dropped else None
        observations.append((j,z,t))
        k=i-sensor_ticks
        if pf is not None and k>=0:
            if k>0:
                pf.step(*motion[k-1])
            oj,oz,ot=observations[k]
            pf.observe(oj,oz); latest[oj]=(oz,ot)
        if pf is None:
            xy,yaw,s=pos,h,truth_s
        else:
            report=pf.report(motion[max(0,k):i])
            if report is None:
                status="localization_lost"; break
            mean,spread,xy,yaw=report
            s=mean[0]
            pose_errors.append(float(np.linalg.norm(pos-xy)))
            progress_errors.append(abs(s-truth_s))
            heading_errors.append(abs(wrap(h-yaw)))
            if spread[0]>.16 or spread[1]>.04 or spread[2]>.20:
                uncertain+=1
        a,b=reference.command(xy,yaw,s,vn,plan)
        if pf is not None:
            # Simplified simulation-only range gate; NOT the live supervisor.
            stop_channels=[(q,round(float(z0),3)) for q,(z0,t0) in latest.items()
                           if z0 is not None and 0<=t-t0<.16 and z0<(.15 if q==1 else .05)]
            if stop_channels:
                status="range_stop"; break
            if spread[0]>.23 or spread[1]>.055 or spread[2]>.28:
                b=min(b,.317); slow+=1
        commands.append((a,b))
        a,b=commands[i-command_ticks] if i>=command_ticks else (0.,0.)
        steer+=float(np.clip(a-steer,-6*DT,6*DT))
        vn+=float(np.clip(b-vn,-3*DT,2*DT))
        v+=float(np.clip(b*scale-v,-3*DT,2*DT))
        motion.append((vn,steer))
        dh=v*math.tan(steer)/WHEELBASE*DT
        pos=pos+v*DT*np.array([math.cos(h+dh/2),math.sin(h+dh/2)])
        h+=dh
        truth_s=float(model.project(pos[None,:],np.array([truth_s+v*DT]))[0])
        gap=physical_width/2-DISK_RADIUS-cloud.query(pos+DISKS[:,None]*[math.cos(h),math.sin(h)])[0].max()
        gmin=min(gmin,float(gap))
        if gap<=0:
            status="footprint_bound_violation"; break
        if truth_s>=3*model.total:
            status="complete"; break
    return dict(mode=mode,seed=seed,scale=scale,status=status,time_s=round((i+1)*DT,3),
                laps=round(truth_s/model.total,3),sampled_gap_m=gmin if math.isfinite(gmin) else None,
                pose_median_error_m=float(np.median(pose_errors)) if pose_errors else None,
                progress_median_error_m=float(np.median(progress_errors)) if progress_errors else None,
                heading_median_error_rad=float(np.median(heading_errors)) if heading_errors else None,
                uncertain_fraction=uncertain/max(1,len(pose_errors)),slow_ticks=slow,
                stop_channels=stop_channels,sensor_delay_ms=sensor_ticks*32,command_delay_ms=command_ticks*32,
                physical_width_m=physical_width,filter_stats=dict(pf.stats) if pf is not None else {},
                simulated_only=True,physical_pose_verified=False,actuation_enabled=False,
                stationary_calibration=calibration,stationary_preflight_s=.576 if stationary_calibration and pf is not None else 0.,
                initial_pose_prior="registered_reference",swept_clearance_verified=False,
                live_supervisor_verified=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--profile",choices=["30/25","80/50","100/80","curvature","all"],default="80/50")
    ap.add_argument("--stress",action="store_true")
    ap.add_argument("--robust-reference",action="store_true",help="7.5cm sampled footprint margin")
    ap.add_argument("--stationary-calibration",action="store_true",help="stationary sonar prior before movement")
    ap.add_argument("--quick",action="store_true",help="one matched oracle and one sonar scenario")
    args=ap.parse_args()
    model=LocalMap(Dimensions(width=.42))
    margin=.075 if args.robust_reference else .05
    ref=Reference(generate(margin=margin))
    profiles={"30/25":(30,25),"80/50":(80,50),"100/80":(100,80),"curvature":(100,None)}
    for name,(a,b) in profiles.items():
        if args.profile not in (name,"all"):
            continue
        plan=ref.plan(a,b)
        cases=[dict(mode="oracle"),dict(seed=7)]
        if not args.quick:
            cases.extend([dict(seed=19,scale=.93),dict(seed=41,scale=1.07)])
        if args.stress:
            cases.extend([dict(seed=19,scale=.93,offset=.025,yaw_error=math.radians(5)),
                          dict(seed=19,scale=1.07,offset=-.025,yaw_error=-math.radians(5)),
                          dict(seed=19,scale=.93,sensor_ticks=2,command_ticks=3),
                          dict(seed=19,scale=.93,noise=.02),
                          dict(seed=19,physical_width=.39),dict(seed=19,physical_width=.45)])
        for case in cases:
            print(json.dumps(dict(profile=name,reference_margin_m=margin,**run(model,ref,plan,stationary_calibration=args.stationary_calibration,**case)),allow_nan=False),flush=True)


if __name__=="__main__":
    main()
