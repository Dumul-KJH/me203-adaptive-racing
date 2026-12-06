"""Offline local wall-geometry action lookup, not image memorization or live control.

A fixed synthetic bank spans relative C2 pose, track width/radius and camera
mount nuisance. Maps current observed geometry to steering candidates,
without integrating PWM into global position. C2 left turn only.
"""
import math
import numpy as np
from racing.simulation.c2_temporal import sonar


class LocalGeometry:
    def __init__(self, reference, arc, max_steer, columns, count=8000, seed=2026):
        from racing.simulation.c2_randomized import AdaptiveFilter
        g=np.random.default_rng(seed)
        radius=g.uniform(.34,.42,count)
        width=g.uniform(.42,.48,count)
        s=g.uniform(-1.6,1.5,count)
        h=np.clip(s/radius,0,math.pi/2)
        x=np.where(s<0,s,radius*np.sin(h))
        y=radius*(1-np.cos(h))+np.maximum(0,s-radius*math.pi/2)
        lateral=g.uniform(-.12,.12,count)
        x-=lateral*np.sin(h); y+=lateral*np.cos(h)
        h+=g.uniform(-.32,.32,count)
        p=np.column_stack((x,y,h,np.ones(count),radius,width,
            g.uniform(math.radians(9.8),math.radians(13.8),count),
            g.uniform(-.035,.035,count),g.uniform(.022,.028,count)))
        surrogate=object.__new__(AdaptiveFilter)
        surrogate.p=p
        self.columns=np.asarray(columns)
        self.visual=surrogate.camera_rows(self.columns).astype(np.float32)
        self.ranges=np.column_stack([sonar(p[:,:7],n) for n in ('left','right')]).astype(np.float32)
        steer=[]
        for xx,yy,hh in zip(np.array_split(x,16),np.array_split(y,16),np.array_split(h,16)):
            i=np.argmin((reference[None,:,0]-xx[:,None])**2+(reference[None,:,1]-yy[:,None])**2,axis=1)
            goal=arc[i]+.30
            dx=np.interp(goal,arc,reference[:,0])-xx
            dy=np.interp(goal,arc,reference[:,1])-yy
            steer.extend(np.clip(np.arctan2(.36*(-np.sin(hh)*dx+np.cos(hh)*dy),dx*dx+dy*dy),-max_steer,max_steer))
        self.steer=np.asarray(steer); self.maximum=max_steer
        self.last=0.; self.last_key=None; self.last_diag={}

    def select(self, observed, now, speed):
        def fresh(name):
            sample=observed.get(name)
            return sample if sample is not None and 0<=now-sample[0]<=.18 and sample[1] is not None else None
        camera=fresh('camera'); l=fresh('left'); r=fresh('right')
        if camera is None or l is None or r is None:
            return 0.,0.,'local_observation_missing'
        key=(camera[0],l[0],r[0]); u,v=camera[1]
        col=np.searchsorted(self.columns,u)
        if len(u)<8 or np.any(col>=len(self.columns)) or not np.array_equal(self.columns[col],u):
            return 0.,0.,'local_columns_missing'
        if key!=self.last_key:
            residual=self.visual[:,col]-v
            offset=np.mean(residual,axis=1)
            shape=np.mean(abs(residual-offset[:,None]),axis=1)
            visual=np.hypot(.6*offset,shape)
            side=abs(self.ranges-np.array([l[1],r[1]]))
            cost=(visual/4.)**2+np.sum((side/.045)**2,axis=1)
            ids=np.argpartition(cost,31)[:32]
            best=float(np.min(cost[ids])); angles=self.steer[ids]
            lo,med,hi=np.quantile(angles,[.1,.5,.9])
            self.last_diag=dict(cost=best,low=float(lo),high=float(hi))
            if best>9:
                self.last=0.;self.last_key=None
                return 0.,0.,'local_map_mismatch'
            # Signed consensus, or bounded lateral feedback when ambiguous.
            if hi-lo>.24:
                cmd=np.clip(1.5*(l[1]-r[1])/2,-.12,.12)
            else:
                cmd=med
            # Do not reduce an existing away-wall request.
            if r[1]<.12:cmd=max(cmd,min(self.maximum,4*(.12-r[1])))
            if l[1]<.12:cmd=min(cmd,-min(self.maximum,4*(.12-l[1])))
            self.last=float(np.clip(cmd,-self.maximum,self.maximum)); self.last_key=key
        slow=(abs(self.last)>.16 or min(l[1],r[1])<.12 or self.last_diag['high']-self.last_diag['low']>.24)
        duty=min(speed/.011, max(25.,.7*speed/.011)) if slow else speed/.011
        return duty,self.last,'local_geometry_slow' if slow else 'local_geometry'
