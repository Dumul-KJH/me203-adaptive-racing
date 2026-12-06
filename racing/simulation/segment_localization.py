"""Offline sonar-only segment-constrained particle localization.

The corridor, motion model and baseline turn labels are hypotheses.
A concentrated posterior does not certify physical pose. No actuation.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np
from racing.simulation.measured_track import Dimensions, length, samples, simulator_track
from racing.simulation.segment_raceline import PhaseTracker, phase_bounds, read_archive, speed, MOUNTS, NAMES


class Lookup:
    def __init__(self, d):
        self.total=length(d)
        self.center=np.asarray([p[:4] for p in samples(d,.04)])
        self.ds=self.total/len(self.center)
        self.e=np.linspace(-.12,.12,13)
        self.h=np.linspace(-.60,.60,17)
        self.bounds={f'{c}:{p}':ab for (c,p),ab in phase_bounds(d).items()}
        grid=np.indices((len(self.center),len(self.e),len(self.h))).reshape(3,-1).T
        c=self.center[grid[:,0]]
        yaw=c[:,2]+self.h[grid[:,2]]
        xy=c[:,:2]+self.e[grid[:,1],None]*np.c_[-np.sin(c[:,2]),np.cos(c[:,2])]
        walls=np.asarray(simulator_track(d).walls)
        a=walls[:,0]; edge=walls[:,1]-a
        norm=np.linalg.norm(edge,axis=1)
        out=np.full((len(grid),3),np.nan,dtype=np.float32)
        for i in range(0,len(grid),256):
            sl=slice(i,i+256)
            q=xy[sl]; angle=yaw[sl]
            for j,(mx,my,mh) in enumerate(MOUNTS):
                origin=q+np.c_[mx*np.cos(angle)-my*np.sin(angle),mx*np.sin(angle)+my*np.cos(angle)]
                dx=np.cos(angle+mh)[:,None]; dy=np.sin(angle+mh)[:,None]
                delta=a[None,:,:]-origin[:,None,:]
                den=dx*edge[:,1]-dy*edge[:,0]
                with np.errstate(divide='ignore',invalid='ignore'):
                    t=(delta[:,:,0]*edge[:,1]-delta[:,:,1]*edge[:,0])/den
                    u=(delta[:,:,0]*dy-delta[:,:,1]*dx)/den
                good=(abs(den)>1e-9)&(t>.02)&(t<=1)&(u>=0)&(u<=1)
                hit=np.where(good,t,np.inf)
                k=np.argmin(hit,axis=1); row=np.arange(len(q))
                v=hit[row,k]
                out[sl,j]=np.where(np.isfinite(v)&(abs(den[row,k])/norm[k]>=.35),v,np.nan)
        self.ranges=out.reshape(len(self.center),len(self.e),len(self.h),3)

    def indices(self,p):
        return (np.rint(p[:,0]/self.ds).astype(int)%len(self.center),
                np.clip(np.rint((p[:,1]+.12)/.02).astype(int),0,len(self.e)-1),
                np.clip(np.rint((p[:,2]+.60)/.075).astype(int),0,len(self.h)-1))

    def expected(self,p,j):
        return self.ranges[self.indices(p)+(j,)]


class SegmentFilter:
    def __init__(self,table,count=512,seed=42):
        if count<64:
            raise ValueError('need >=64 hypotheses')
        self.table=table; self.n=count; self.rng=np.random.default_rng(seed)
        self.key=None; self.now=None; self.p=None; self.w=None
        self.evidence={}; self.last={}; self.stats=Counter()

    def anchor(self,key,now):
        self.key=key; self.now=now; self.evidence={}
        self.p=None; self.w=None
        if key not in self.table.bounds:
            return
        a,_=self.table.bounds[key]
        self.p=np.column_stack((a+self.rng.uniform(-.30,.30,self.n),
                    self.rng.uniform(-.10,.10,self.n),self.rng.uniform(-.45,.45,self.n),
                    self.rng.uniform(.70,1.30,self.n)))
        self.w=np.full(self.n,1/self.n)
        self.stats['anchors']+=1

    def predict(self,now,duty,steering):
        if self.now is None:
            self.now=now; return
        dt=now-self.now
        if not math.isfinite(dt) or dt<0 or dt>.15:
            self.anchor(None,now); self.stats['clock_gap']+=1; return
        self.now=now
        if self.p is None or dt==0:
            return
        if not math.isfinite(steering) or abs(steering)>.42:
            self.anchor(None,now); self.stats['bad_steering']+=1; return
        p=self.p; v=speed(duty)*p[:,3]
        k=self.table.center[self.table.indices(p)[0],3]
        ds=v*np.cos(p[:,2])/np.maximum(.55,1-k*p[:,1])*dt
        p[:,0]+=ds; p[:,1]+=v*np.sin(p[:,2])*dt
        p[:,2]+=v*math.tan(steering)/.18*dt-k*ds
        if duty>0:
            p[:,:3]+=self.rng.normal(0,[.025,.010,.060],(self.n,3))*math.sqrt(dt)
            p[:,3]=np.clip(p[:,3]+self.rng.normal(0,.045*math.sqrt(dt),self.n),.55,1.45)
        a,b=self.table.bounds[self.key]
        valid=(p[:,0]>=a-.35)&(p[:,0]<=b+.35)&(abs(p[:,1])<=.12)&(abs(p[:,2])<=.60)
        self.w*=valid
        if self.w.sum()<.05:
            self.p=self.w=None; self.evidence={}; self.stats['phase_lost']+=1; return
        self.w/=self.w.sum()
        self.resample_if_needed()

    def resample_if_needed(self):
        if 1/np.dot(self.w,self.w)>=self.n*.55:
            return
        c=np.cumsum(self.w); c[-1]=1.
        idx=np.searchsorted(c,(self.rng.random()+np.arange(self.n))/self.n,side='right')
        self.p=self.p[idx].copy(); self.w.fill(1/self.n)

    def observe(self,j,stamp,status,value):
        if stamp<=self.last.get(j,-math.inf):
            return 'duplicate'
        self.last[j]=stamp; self.evidence.pop(j,None)
        if self.now is None or abs(stamp-self.now)>1e-6 or self.p is None:
            return 'unlocalized_or_timing'
        # Long/oblique returns and TIMEOUT are not free-space evidence.
        if status!='ok' or value is None or not .04<=value<=(.65 if j==1 else .30):
            return 'unavailable'
        pred=self.table.expected(self.p,j)
        err=np.where(np.isfinite(pred),np.abs(pred-value),np.inf)
        sigma=.075 if j==1 else .035
        if float(self.w[err<=2.5*sigma].sum())<.10:
            self.stats['map_mismatch']+=1
            return 'map_mismatch'
        self.w*=.10+.90*np.exp(-.5*(err/sigma)**2)
        self.w/=self.w.sum(); self.evidence[j]=stamp
        self.stats['accepted']+=1; self.resample_if_needed()
        return 'accepted'

    def report(self):
        out=dict(phase=self.key,usable_for_control=False,physical_pose_verified=False)
        if self.p is None:
            return dict(out,status='unlocalized')
        mean=self.w@self.p; std=np.sqrt(self.w@((self.p-mean)**2))
        channels=sum(0<=self.now-t<=.20 for t in self.evidence.values())
        quality=channels>=2 and std[0]<=.10 and std[1]<=.035 and std[2]<=.15
        return dict(out,status='model_consistent' if quality else 'uncertain',
                    s_m=float(mean[0]),lateral_m=float(mean[1]),heading_rad=float(mean[2]),
                    s_std_m=float(std[0]),lateral_std_m=float(std[1]),heading_std_rad=float(std[2]),
                    recent_channels=channels)


def events(rows):
    """Retrospective capture-time replay, optimistic versus live latency.
    Controller labels and commands take effect only at their control tick.
    """
    out=[]; last={}
    for i,row in enumerate(rows):
        now=float(row['now_s'])
        out.append((now,1,i,row))
        for j,name in enumerate(NAMES):
            t=float(row[name+'_captured_at_s'])
            if t<=last.get(j,-math.inf) or not 0<=now-t<=.18:
                continue
            last[j]=t
            raw=row[name+'_m']
            out.append((t,0,j,(row[name+'_status'],float(raw) if raw else None)))
    return sorted(out,key=lambda q:(q[0],q[1],q[2]))


def replay(table,rows,count=512,seed=42,trace=None):
    pf=SegmentFilter(table,count,seed); tracker=PhaseTracker()
    duty=steer=0.; counts=Counter(); errors=[]; spreads=[]
    for now,kind,i,data in events(rows):
        pf.predict(now,duty,steer)
        if kind==0:
            counts['echo_'+pf.observe(i,now,*data)]+=1
            continue
        previous=tracker.key
        tracker.feed(now,data['duty_applied'],data['debug']['turn_dir'])
        if tracker.key!=previous:
            report=pf.report()
            if tracker.key in table.bounds and previous and 's_m' in report:
                expected=table.bounds[tracker.key][0]
                error=(report['s_m']-expected+table.total/2)%table.total-table.total/2
                errors.append(abs(error))
            pf.anchor(tracker.key,now)
        duty=data['duty_applied']; steer=float(data.get('wheel_expected_rad',data['steering_rad']))
        report=pf.report(); counts[report['status']]+=1
        if 's_std_m' in report: spreads.append(report['s_std_m'])
        if trace: trace.write(json.dumps(dict(now_s=now,**report),allow_nan=False)+'\n')
    return dict(rows=len(rows),counts=dict(counts),filter_stats=dict(pf.stats),
                proxy_transition_count=len(errors),
                proxy_transition_median_m=float(np.median(errors)) if errors else None,
                s_std_median_m=float(np.median(spreads)) if spreads else None,
                physical_pose_verified=False,actuation_enabled=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('archives',nargs='+',type=Path)
    ap.add_argument('--width',type=float,default=.42)
    ap.add_argument('--particles',type=int,default=512)
    ap.add_argument('--seed',type=int,default=42)
    args=ap.parse_args()
    table=Lookup(Dimensions(width=args.width))
    for path in args.archives:
        print(json.dumps(dict(archive=str(path),width_m=args.width,
              **replay(table,read_archive(path),args.particles,args.seed)),allow_nan=False),flush=True)


if __name__=='__main__':main()
