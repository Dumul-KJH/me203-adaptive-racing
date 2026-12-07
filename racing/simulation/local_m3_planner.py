"""Offline common-action connection/braking diagnostics. No actuator authority."""
import math,time
import numpy as np
from racing.simulation.local_corner_geometry import footprint_clearance,LEFT_LIMIT,RIGHT_LIMIT
from racing.simulation.local_clearance_compare import advance,pp


def gaps(cells):
    result=np.empty(len(cells))
    for direction in (1,-1):
        mask=cells[:,9]==direction
        if not mask.any():continue
        q=cells[mask,:5].copy();q[:,1:3]*=direction
        result[mask]=footprint_clearance(q)
    return result


def rollout(cells,goal,speed,duration=.24,brake=False):
    s=cells.copy();minimum=float(gaps(s).min());initial=minimum;future=np.inf
    steps=max(1,math.ceil(duration/.06));dt=duration/steps
    for _ in range(steps):
        target=speed*s[:,5]
        if brake:target=np.zeros(len(s))
        s[:,8]+=np.clip(target-s[:,8],-2.*dt,2.*dt)
        s[:,7]+=np.clip((goal-s[:,7])*np.minimum(1.,dt/s[:,6]),-6*dt,6*dt)
        ds=s[:,8]*dt;dh=ds*np.tan(s[:,7])/.18
        s[:,0]+=ds*np.cos(s[:,2]+dh/2);s[:,1]+=ds*np.sin(s[:,2]+dh/2);s[:,2]+=dh
        g=float(gaps(s).min());minimum=min(minimum,g);future=min(future,g)
    return s,minimum,initial,future


class ActionPlanner:
    def __init__(self,preferred_cm=6):self.preferred=preferred_cm/100;self.previous=0.;self.latency=[];self.interventions=0
    def choose(self,est,speed,q,tree,arc):
        t=time.perf_counter();support=est.support();center=est.representative()
        direction=1 if float(np.sum(est.cells[:,9]*est.weights))>=0 else -1
        local=center.copy();local[1:3]*=direction
        goal=direction*pp(local,q,tree,arc)
        options=np.unique(np.clip([goal-.10,goal,goal+.10,self.previous,0.],-RIGHT_LIMIT,LEFT_LIMIT))
        records=[]
        for delta in options:
            future,g,initial,after=rollout(support,float(delta),speed)
            stop_time=max(.24,float(future[:,8].max())/2.+.06)
            stopped,stop_gap,_,_=rollout(future,float(delta),0.,duration=stop_time,brake=True)
            # Is there a positive-clearance continuation after the first command?
            continuations=[]
            for next_delta in (delta,0.):
                _,gg,_,_=rollout(future,float(next_delta),speed,.18)
                continuations.append(gg)
            connected=max(continuations)
            records.append(dict(delta=float(delta),gap=g,initial=initial,future_gap=after,
                                stop_gap=stop_gap,next_gap=connected,viable=min(g,stop_gap,connected)>=0.))
        valid=[r for r in records if r['viable']]
        if valid:
            # 6/5/4cm are preference bands; never silently label 4cm as 6cm.
            def score(r):return (min(r['gap'],self.preferred)-.10*abs(r['delta']-goal)-.04*abs(r['delta']-self.previous))
            chosen=max(valid,key=score);target=speed;reason='connected_action'
        else:
            chosen=max(records,key=lambda r:r['stop_gap']);target=0.;reason='brake_no_connected_action';self.interventions+=1
        if est.veto=='model_inconsistent':target=0.;reason='brake_model_inconsistent';self.interventions+=1
        self.previous=chosen['delta'];self.latency.append((time.perf_counter()-t)*1000)
        return chosen['delta'],target,dict(reason=reason,**chosen)
