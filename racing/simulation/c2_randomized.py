"""Offline C2 closed-loop stress experiment. Never drives hardware.
Compare oracle pose (upper bound), uncertain filter pose (diagnostic), and
an abstaining filter policy. Synthetic wall rays and pixel edges are NOT
real image segmentation. No live supervisor or full-track claim.
"""
import argparse
from collections import Counter
import heapq
import json
import math
import numpy as np
from scipy.integrate import cumulative_trapezoid
from racing.simulation.c2_temporal import C2Filter, quant

DT=.04
L=.18
MAX_STEER=math.atan(L/.445)
F=120/math.tan(math.radians(41.4)/2)
U=np.arange(24,300,16)
NAMES=('left','front','right')
MOUNTS=((.18,.075,math.pi/2),(.261,0,0),(.18,-.075,-math.pi/2))


def reference():
    r,ramp=.485,.18
    total=math.pi*r/2+ramp
    s=np.linspace(0,total,400)
    k=np.minimum(1,np.minimum(s/ramp,(total-s)/ramp))/r
    h=cumulative_trapezoid(k,s,initial=0)
    h*=math.pi/2/h[-1]
    x=cumulative_trapezoid(np.cos(h),s,initial=0)
    y=cumulative_trapezoid(np.sin(h),s,initial=0)
    x+=.38-x[-1]
    pre=np.linspace(-1.6,x[0],180,endpoint=False)
    post=np.linspace(y[-1],1.25,120)[1:]
    pts=np.column_stack((np.r_[pre,x,np.full_like(post,x[-1])],np.r_[np.zeros_like(pre),y,post]))
    ds=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pts,axis=0),axis=1))]
    return pts,ds


PTS,ARC=reference()


def pursuit(pose,look=.30):
    x,y,h=pose
    i=int(np.argmin(np.sum((PTS-[x,y])**2,axis=1)))
    s=ARC[i]+look
    dx=np.interp(s,ARC,PTS[:,0])-x
    dy=np.interp(s,ARC,PTS[:,1])-y
    lateral=-math.sin(h)*dx+math.cos(h)*dy
    return float(np.clip(math.atan2(2*L*lateral,dx*dx+dy*dy),-MAX_STEER,MAX_STEER))


def wall_segments(r,w):
    # Independent polygonal truth, rather than the estimator's analytic rays.
    a=np.linspace(-math.pi/2,0,61)
    lines=[]
    for off in (-w/2,w/2):
        rr=r-off
        p=np.array([[-3.,off],*zip(rr*np.cos(a),r+rr*np.sin(a)),[rr,2.]])
        lines.extend(zip(p[:-1],np.diff(p,axis=0)))
    return np.array(lines)[:,0],np.array(lines)[:,1]


def raycast(walls,origin,bearing):
    a,d=walls
    direction=np.stack((np.cos(bearing),np.sin(bearing)),axis=-1).reshape(-1,2)
    q=a-np.asarray(origin)
    den=direction[:,0,None]*d[:,1]-direction[:,1,None]*d[:,0]
    with np.errstate(divide='ignore',invalid='ignore'):
        t=(q[:,0]*d[:,1]-q[:,1]*d[:,0])/den
        s=(q[:,0]*direction[:,1,None]-q[:,1]*direction[:,0,None])/den
    return np.min(np.where((t>0)&(s>=0)&(s<=1),t,10.),axis=1)


def mount(pose,x,y):
    a,b,h=pose
    return a+x*math.cos(h)-y*math.sin(h),b+x*math.sin(h)+y*math.cos(h)


def camera(walls,pose,pitch,height,roll,rng,noise,drop):
    # Project ray hits through pinhole camera. Resample columns after roll.
    bearings=np.linspace(-.62,.62,145)
    rr=raycast(walls,mount(pose,.21,.005),pose[2]+bearings)
    x,y=rr*np.cos(bearings),rr*np.sin(bearings)
    z=x*math.cos(pitch)+height*math.sin(pitch)
    a=-y/z; b=(-x*math.sin(pitch)+height*math.cos(pitch))/z
    u=159.5+F*(a*math.cos(roll)+b*math.sin(roll))
    v=119.5+F*(-a*math.sin(roll)+b*math.cos(roll))
    good=(rr<5)&(z>0)&(v>=0)&(v<240)
    u,v=u[good],v[good]
    # Fixed draws per capture, so comparisons share perturbations.
    errors=rng.normal(0,noise,len(U)); mask=rng.random(len(U))>=drop
    if len(u)<3:return None
    order=np.argsort(u); u,v=u[order],v[order]
    mask&=(U>=u[0])&(U<=u[-1])
    if mask.sum()<8:return None
    return U[mask],(np.interp(U,u,v)+errors)[mask]


def center_distance(x,y,r):
    a=np.hypot(np.maximum(x,0),y)
    b=np.hypot(x-r,np.minimum(y-r,0))
    h=np.clip(np.arctan2(y-r,x),-math.pi/2,0)
    c=np.hypot(x-r*np.cos(h),y-r-r*np.sin(h))
    return np.minimum(np.minimum(a,b),c)


def gap(pose,r,w):
    # Full body including assumed narrower sensor protrusion. Disk cover.
    x,y,h=pose; out=[]
    for rear,front,half,n in ((-.04,.21,.075,10),(.21,.27,.025,3)):
        slab=(front-rear)/n
        off=rear+(np.arange(n)+.5)*slab
        out.append(np.min(w/2-center_distance(x+off*np.cos(h),y+off*np.sin(h),r)-math.hypot(slab/2,half)))
    return float(min(out))


def moved(pose,s,steer):
    x,y,h=pose
    dh=s*math.tan(steer)/L
    if abs(dh)<1e-10:return np.array([x+s*math.cos(h),y+s*math.sin(h),h])
    k=dh/s
    return np.array([x+(math.sin(h+dh)-math.sin(h))/k,y-(math.cos(h+dh)-math.cos(h))/k,h+dh])


def scenario(seed,stress,near_start=False):
    g=np.random.default_rng(seed)
    return dict(r=g.uniform(.34,.42) if stress else .38,
                w=g.uniform(.42,.48) if stress else .45,
                speed_scale=g.uniform(.7,1.3) if stress else 1.,
                lag=g.uniform(.04,.15) if stress else .08,
                pitch=math.radians(11.8+g.uniform(-2,2)) if stress else math.radians(11.8),
                roll=math.radians(g.uniform(-2,2)) if stress else 0.,
                height=g.uniform(.022,.028) if stress else .025,
                noise=g.uniform(.01,.03) if stress else .005,
                drop=g.uniform(0,.15) if stress else 0.,
                x=(-.60 if near_start else -1.0)+g.uniform(-.12,.12),y=g.uniform(-.06,.06) if stress else 0.,
                yaw=g.uniform(-.1745,.1745) if stress else 0.)


class AdaptiveFilter(C2Filter):
    """Offline nuisance-state extension; not a field-ready estimator."""
    def __init__(self,seed,count,start):
        super().__init__(seed,count,start)
        g=self.rng
        self.p[:,3]=g.uniform(.65,1.35,count)
        self.p[:,4]=g.uniform(.34,.42,count)
        self.p[:,5]=g.uniform(.42,.48,count)
        self.p[:,6]=g.uniform(math.radians(9.6),math.radians(14),count)
        # roll, lens height, steering response, estimated speed, wheel angle
        self.p=np.column_stack((self.p,g.uniform(-.04,.04,count),g.uniform(.022,.028,count),g.uniform(.04,.15,count),np.zeros((count,2))))

    def advance(self,t):
        if self.now is None:self.now=t;return
        dt=t-self.now
        if not 0<=dt<=.25:raise ValueError('invalid event dt')
        self.now=t
        if not dt:return
        p,g=self.p,self.rng
        # Include acceleration/coast and steering lag even if PWM is zero.
        v=p[:,10].copy(); wheel=p[:,11].copy()
        p[:,10]+=np.clip(.011*self.duty*p[:,3]-v,-1.2*dt,1.2*dt)
        p[:,11]+=np.clip((self.steer-wheel)*(1-np.exp(-dt/p[:,9])),-8*dt,8*dt)
        ds=np.maximum(0,(v+p[:,10])*dt/2+g.normal(0,.012*math.sqrt(dt),len(p))*(v>0))
        dh=ds*np.tan((wheel+p[:,11])/2)/L
        p[:,0]+=ds*np.cos(p[:,2]+dh/2)
        p[:,1]+=ds*np.sin(p[:,2]+dh/2)
        p[:,2]+=dh+g.normal(0,.025*math.sqrt(dt),len(p))*(v>0)
        p[:,3]=np.clip(p[:,3]+g.normal(0,.035*math.sqrt(dt),len(p)),.45,1.55)
        p[:,6]=np.clip(p[:,6]+g.normal(0,.003*math.sqrt(dt),len(p)),.16,.25)
        p[:,7]=np.clip(p[:,7]+g.normal(0,.002*math.sqrt(dt),len(p)),-.05,.05)

    def camera_rows(self,u):
        from racing.simulation.c2_temporal import rays
        x,y,h,_,r,w,pitch,roll,height,*_=self.p.T[:,:,None]
        q=(u-159.5)/F
        a=np.arctan(-q*np.cos(pitch))
        ox=x+.21*np.cos(h)-.005*np.sin(h)
        oy=y+.21*np.sin(h)+.005*np.cos(h)
        for _ in range(4):
            rr=rays(ox,oy,h+a,r,w)
            xx=np.maximum(.015,rr*np.cos(a))
            z=xx*np.cos(pitch)+height*np.sin(pitch)
            b=(-xx*np.sin(pitch)+height*np.cos(pitch))/z
            aa=(q-b*np.sin(roll))/np.cos(roll)
            a=np.arctan(-aa*z/xx)
        rr=rays(ox,oy,h+a,r,w)
        xx=np.maximum(.015,rr*np.cos(a)); yy=rr*np.sin(a)
        z=xx*np.cos(pitch)+height*np.sin(pitch)
        aa=-yy/z; b=(-xx*np.sin(pitch)+height*np.cos(pitch))/z
        return 119.5+F*(-aa*np.sin(roll)+b*np.cos(roll))

    def update(self,name,t,value):
        from racing.simulation.c2_temporal import sonar
        if t<=self.last.get(name,-math.inf):return 'duplicate'
        self.advance(t);self.last[name]=t;self.good.pop(name,None)
        if value is None:result='unavailable'
        else:
            if name=='camera':
                u,v=value
                residual=self.camera_rows(u)-v
                # Use robust absolute and demeaned shape errors; prevents a
                # uniform illumination/edge shift from dominating geometry.
                absolute=np.median(abs(residual),axis=1)
                shape=np.median(abs(residual-np.median(residual,axis=1)[:,None]),axis=1)
                err=np.hypot(.7*absolute,shape); sigma,limit=3.5,9.
            else:
                err=abs(sonar(self.p[:,:7],name)-value);sigma,limit=.045,.12
            support=float(self.w[err<=limit].sum())
            if support<.10:result='map_mismatch'
            else:
                self.w*=.12+.88*np.exp(-.5*(err/sigma)**2);self.w/=self.w.sum()
                self.good[name]=t;result='accepted'
                if 1/(self.w@self.w)<len(self.w)*.55:
                    u=(self.rng.random()+np.arange(len(self.w)))/len(self.w)
                    self.p=self.p[np.minimum(np.searchsorted(np.cumsum(self.w),u),len(self.w)-1)].copy()
                    self.w.fill(1/len(self.w))
        self.status[result]=self.status.get(result,0)+1
        return result

    def predict_mean(self,t,commands):
        est=self.w@self.p[:,:3]; v=float(self.w@self.p[:,10]);wheel=float(self.w@self.p[:,11]);scale=float(self.w@self.p[:,3]);lag=float(self.w@self.p[:,9]);prev=self.now;d,delta=self.duty,self.steer
        future=[(ct,cd,cs) for ct,cd,cs in commands if ct>prev]+[(t,d,delta)]
        for ct,cd,cs in future:
            dt=ct-prev
            if dt<0:raise ValueError('future command')
            vn=v+float(np.clip(.011*d*scale-v,-1.2*dt,1.2*dt))
            wn=wheel+float(np.clip((delta-wheel)*(1-math.exp(-dt/lag)),-8*dt,8*dt))
            est=moved(est,(v+vn)*dt/2,(wheel+wn)/2)
            v,wheel,prev,d,delta=vn,wn,ct,cd,cs
        return est


def benchmark(seed=42,stress=True,speed=.55,mode='guarded',near_start=False):
    cfg=scenario(seed,stress,near_start)
    r,w=cfg['r'],cfg['w']; walls=wall_segments(r,w)
    truth=np.array([cfg['x'],cfg['y'],cfg['yaw']])
    f=(AdaptiveFilter if mode.startswith('adaptive') else C2Filter)(seed,count=600,start=(-.9,-.3) if near_start else (-1.3,-.7))
    events=[]; pending=[]; seq=0
    if mode in ('local_geometry','local_geometry_diagnostic'):
        from racing.simulation.c2_local_geometry import LocalGeometry
        local=LocalGeometry(PTS,ARC,MAX_STEER,U)
    duty=steer=actual_steer=velocity=0.; commands=[]; reasons=Counter()
    errors=[]; widths=[]; minimum=gap(truth,r,w); end='time_limit'; narrow=0; moving=0
    # Fixed-lag fusion: never consume observations before their delivery or
    # use future commands. Late measurements are discarded; no retrospective
    # future truth is available to the control policy.
    lag=.12
    last_observed={}
    for i in range(251):
        t=round(i*DT,8)
        rng=np.random.default_rng(seed*100003+i)
        n=i%3; name=NAMES[n]; mx,my,yaw=MOUNTS[n]
        dist=raycast(walls,mount(truth,mx,my),np.array([truth[2]+yaw+rng.normal(0,.025 if stress else 0.)]))[0]
        val=dist+rng.normal(0,cfg['noise'])
        if dist>1 or val<=.02 or rng.random()<cfg['drop']:val=None
        delay=float(rng.uniform(.02,.07)) if stress else .02
        seq+=1; heapq.heappush(pending,(t+delay,seq,t,name,val))
        if i%2==0:
            value=camera(walls,truth,cfg['pitch'],cfg['height'],cfg['roll'],rng,2.5 if stress else .7,cfg['drop'])
            if rng.random()<cfg['drop']:value=None
            seq+=1; heapq.heappush(pending,(t+(float(rng.uniform(.04,.12)) if stress else .04),seq,t,'camera',value))
        while pending and pending[0][0]<=t+1e-9:
            _,j,captured,name,value=heapq.heappop(pending)
            last_observed[name]=(captured,value)
            if f.now is None or captured>=f.now-1e-9:heapq.heappush(events,(captured,j,name,value))
            else:reasons['late_drop']+=1
        while events and events[0][0]<=t-lag+1e-9:
            captured,_,name,value=heapq.heappop(events)
            if f.now is not None and captured<f.now-1e-9:continue
            if name=='command':
                f.advance(captured);f.duty,f.steer=value
            else:f.update(name,captured,value)
        est=None; confident=False
        if f.now is not None:
            # Extrapolate posterior mean using issued commands through the lag.
            rep=f.report(); est=np.array([rep['x'],rep['y'],rep['yaw']]); prev=f.now; d,delta=f.duty,f.steer
            for ct,cd,cs in commands:
                if ct<=prev:continue
                est=moved(est,.011*d*float(f.w@f.p[:,3])*(ct-prev),delta)
                prev,d,delta=ct,cd,cs
            est=moved(est,.011*d*float(f.w@f.p[:,3])*(t-prev),delta)
            if isinstance(f,AdaptiveFilter):est=f.predict_mean(t,commands)
            width=rep['x90'][1]-rep['x90'][0]; widths.append(width)
            errors.append(float(np.linalg.norm(est[:2]-truth[:2])))
            fresh=all(n in last_observed and last_observed[n][1] is not None and t-last_observed[n][0]<=.16 for n in ('left','right','camera'))
            confident=rep['narrow_candidate'] and fresh and width+.30*speed*(t-f.now)<=.08
            narrow+=int(confident)
        duty=speed/.011; steer=0.
        if t<.6 or est is None:duty=0.;reasons['warmup']+=1
        elif mode=='oracle':steer=pursuit(truth);reasons['oracle']+=1
        elif mode in ('filter','adaptive'):steer=pursuit(est);reasons['ungated']+=1
        elif mode in ('local_geometry','local_geometry_diagnostic'):
            duty,steer,reason=local.select(last_observed,t,speed)
            reasons[reason]+=1
        elif mode in ('ensemble','ensemble_diagnostic'):
            from racing.simulation.c2_ensemble import select
            duty,steer,reason=select(f.p,f.w,t,f.now,f.duty,f.steer,commands,speed,PTS,ARC,MAX_STEER)
            reasons[reason]+=1
        elif mode in ('guarded','adaptive_guarded'):
            if confident:steer=pursuit(est);reasons['path']+=1
            elif rep['x90'][1]+max(0.,est[0]-rep['x'])+.30*speed*(t-f.now)<-.60 and all(n in last_observed and last_observed[n][1] is not None and t-last_observed[n][0]<=.16 for n in ('left','right')):
                l=last_observed['left'][1];rr=last_observed['right'][1]
                # Straight fallback only while all inferred near poses are
                # well before bend; no fixed time turn. Left-positive steer.
                steer=float(np.clip(1.5*(l-rr)/2,-.08,.08));reasons['straight']+=1
            else:duty=0.;reasons['uncertain']+=1
        else:raise ValueError('unknown mode')
        # Conservative simulated proximity guard; not the live Supervisor.
        # Oracle and ungated filter are deliberately exempt: isolated
        # geometric and localization diagnostics, NOT safety candidates.
        if mode in ('guarded','adaptive_guarded','ensemble','local_geometry') and t>=.6:
            def fresh_range(n):
                a=last_observed.get(n)
                return a[1] if a and t-a[0]<=.16 else None
            l,front,rr=(fresh_range(n) for n in NAMES)
            if front is None or front<=.20 or any(z is not None and z<=.05 for z in (l,rr)):
                duty=0.;reasons['proximity_stop']+=1
        duty=min(100.,duty)
        commands.append((t,duty,steer));seq+=1;heapq.heappush(events,(t,seq,'command',(duty,steer)))
        moving+=int(duty>0)
        target=.011*duty*cfg['speed_scale']; vnext=velocity+float(np.clip(target-velocity,-1.2*DT,1.2*DT))
        actual_steer+=float(np.clip((steer-actual_steer)*min(1.,DT/cfg['lag']),-8*DT,8*DT))
        travel=(velocity+vnext)*DT/2
        oldgap=gap(truth,r,w);truth=moved(truth,travel,actual_steer);velocity=vnext
        minimum=min(minimum,oldgap,gap(truth,r,w))
        if minimum<=0:end='model_margin_violation';break
        if truth[1]>=.85 and abs(truth[0]-.38)<.12 and abs(truth[2]-math.pi/2)<.25:
            end='completed';break
    return dict(seed=seed,stress=stress,near_start=near_start,speed=speed,mode=mode,outcome=end,elapsed_s=t+DT,
                min_sampled_gap_m=minimum,rmse_m=float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
                median_x90_width_m=float(np.median(widths)) if widths else None,
                narrow_ticks=narrow,moving_ticks=moving,reasons=dict(reasons),usable_for_control=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seeds',type=int,nargs='+',default=[7,19,42])
    p.add_argument('--speeds',type=float,nargs='+',default=[.35,.55,.8])
    p.add_argument('--modes',nargs='+',choices=['oracle','filter','guarded','adaptive','adaptive_guarded','ensemble','ensemble_diagnostic','local_geometry','local_geometry_diagnostic'],default=['oracle','filter','guarded','adaptive','adaptive_guarded'])
    p.add_argument('--nominal',action='store_true')
    p.add_argument('--near-start',action='store_true')
    a=p.parse_args()
    for speed in a.speeds:
        if not .1<=speed<=1.1:p.error('speed outside modeled duty range')
        for seed in a.seeds:
            for mode in a.modes:
                print(json.dumps(benchmark(seed,not a.nominal,speed,mode,a.near_start),allow_nan=False),flush=True)


if __name__=='__main__':main()
