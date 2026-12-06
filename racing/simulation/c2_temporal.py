"""C2 offline particle audit; never returns live-control authorization.
Retrospective capture-order replay, not an online delayed-measurement filter.
Local analytic map, central rays, approximate speed/servo and camera pose.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np

MOUNTS = {'left': (.18,.075,math.pi/2), 'front': (.261,0.,0.), 'right': (.18,-.075,-math.pi/2)}
F = 120/math.tan(math.radians(41.4)/2)


def rays(x,y,a,r,w):
    vx,vy=np.cos(a),np.sin(a)
    out=np.full(np.broadcast(x,y,a,r,w).shape,10.)
    with np.errstate(divide='ignore',invalid='ignore'):
        for off in (-w/2,w/2):
            rad=r-off
            t=(off-y)/vy
            out=np.minimum(out,np.where((t>0)&(x+t*vx<=0),t,10.))
            t=(rad-x)/vx
            out=np.minimum(out,np.where((t>0)&(y+t*vy>=r),t,10.))
            b=x*vx+(y-r)*vy
            disc=b*b-x*x-(y-r)**2+rad*rad
            for sign in (-1,1):
                t=-b+sign*np.sqrt(np.maximum(0,disc))
                out=np.minimum(out,np.where((disc>=0)&(t>0)&(x+t*vx>=0)&(y+t*vy<=r),t,10.))
    return out


def sonar(p,name):
    x,y,h,_,r,w,_=p.T
    a,b,yaw=MOUNTS[name]
    return rays(x+a*np.cos(h)-b*np.sin(h),y+a*np.sin(h)+b*np.cos(h),h+yaw,r,w)


def pixels(p,u):
    x,y,h,_,r,w,pitch=p.T[:,:,None]
    # Horizontal bearing depends on the ground height and pitch. Solve the
    # observed image column relation by three fixed-point refinements.
    q=(u-159.5)/F
    a=np.arctan(-q*np.cos(pitch))
    ox=x+.21*np.cos(h)-.005*np.sin(h)
    oy=y+.21*np.sin(h)+.005*np.cos(h)
    for _ in range(3):
        rr=rays(ox,oy,h+a,r,w)
        a=np.arctan(-q*(np.cos(pitch)+.025*np.sin(pitch)/np.maximum(.02,rr*np.cos(a))))
    rr=rays(ox,oy,h+a,r,w)
    xx=rr*np.cos(a)
    return 119.5+F*(-xx*np.sin(pitch)+.025*np.cos(pitch))/(xx*np.cos(pitch)+.025*np.sin(pitch))


def quant(v,w,q):
    i=np.argsort(v)
    return float(np.interp(q,np.cumsum(w[i]),v[i]))


class C2Filter:
    def __init__(self,seed=42,count=1200,start=(-2.5,-.4)):
        if count<100 or start[0]>=start[1]:
            raise ValueError('invalid particle count/start interval')
        self.rng=np.random.default_rng(seed)
        g=self.rng
        self.p=np.column_stack([g.uniform(*start,count),g.uniform(-.07,.07,count),
            g.normal(0,.10,count),g.uniform(.45,1.35,count),g.uniform(.36,.40,count),
            g.uniform(.42,.46,count),g.uniform(math.radians(11),math.radians(12.6),count)])
        self.w=np.full(count,1/count)
        self.now=None
        self.duty=self.steer=0.
        self.last={}
        self.good={}
        self.status={}

    def advance(self,t):
        if self.now is None:
            self.now=t
            return
        dt=t-self.now
        if dt<0 or dt>.25:
            raise ValueError('nonmonotonic or excessive event gap')
        self.now=t
        if not dt or not self.duty:
            return
        p,g=self.p,self.rng
        # Unmeasured at 30–50%: broad scale prior, not wheel odometry.
        s=np.maximum(0,.011*self.duty*p[:,3]*dt+g.normal(0,.025*math.sqrt(dt),len(p)))
        dh=s*np.tan(self.steer+g.normal(0,.025,len(p)))/.18
        p[:,0]+=s*np.cos(p[:,2]+dh/2)
        p[:,1]+=s*np.sin(p[:,2]+dh/2)
        p[:,2]+=dh+g.normal(0,.035*math.sqrt(dt),len(p))
        p[:,3]=np.clip(p[:,3]+g.normal(0,.06*math.sqrt(dt),len(p)),.3,1.6)
        p[:,6]=np.clip(p[:,6]+g.normal(0,.003*math.sqrt(dt),len(p)),math.radians(11),math.radians(12.6))

    def update(self,name,t,value):
        if t<=self.last.get(name,-math.inf):
            return 'duplicate'
        self.advance(t)
        self.last[name]=t
        self.good.pop(name,None)
        if value is None:
            result='unavailable'
        else:
            if name=='camera':
                u,v=value
                err=np.median(abs(pixels(self.p,u)-v),axis=1)
                sigma,limit=4.,10.
            else:
                err=abs(sonar(self.p,name)-value)
                sigma,limit=.04,.12
            support=float(self.w[err<=limit].sum())
            if support<.10:
                result='map_mismatch'
            else:
                self.w*=.10+.90*np.exp(-.5*(err/sigma)**2)
                self.w/=self.w.sum()
                self.good[name]=t
                result='accepted'
                if 1/(self.w@self.w)<len(self.w)*.55:
                    u=(self.rng.random()+np.arange(len(self.w)))/len(self.w)
                    self.p=self.p[np.minimum(np.searchsorted(np.cumsum(self.w),u),len(self.w)-1)].copy()
                    self.w.fill(1/len(self.w))
        self.status[result]=self.status.get(result,0)+1
        return result

    def report(self):
        p,w=self.p,self.w
        q=[(quant(p[:,i],w,.05),quant(p[:,i],w,.95)) for i in range(3)]
        recent=[n for n,t in self.good.items() if self.now-t<=.20]
        return dict(x=float(w@p[:,0]),y=float(w@p[:,1]),yaw=float(w@p[:,2]),
            x90=q[0],y90=q[1],yaw90=q[2],recent=recent,
            narrow_candidate=(all(n in recent for n in ('camera','left','right')) and
                q[0][1]-q[0][0]<=.08 and q[1][1]-q[1][0]<=.05 and q[2][1]-q[2][0]<=.15),
            usable_for_control=False)


def synthetic(seed=42,case='nominal'):
    f=C2Filter(seed,start=(-1.1,-.7))
    g=np.random.default_rng(seed+100)
    truth=np.array([[-.9,0.,0.,.8,.38,.45,math.radians(11.8)]])
    if case=='geometry':
        truth[0,4:6]=.40,.42
    f.duty=35
    u=np.arange(24,300,16)
    errors=[]; narrow=[]
    for i in range(121):
        t=i*.04
        if i:
            x,y,h=truth[0,:3]
            steer=.30 if x>=-.15 else 0.
            ds=.011*35*.8*.04
            dh=ds*math.tan(steer)/.18
            truth[0,:3]=x+ds*math.cos(h+dh/2),y+ds*math.sin(h+dh/2),h+dh
            f.steer=steer
        name=('left','front','right')[i%3]
        r=float(sonar(truth,name)[0])
        dropout=case=='dropout' and 1.6<=t<=2.4
        f.update(name,t,None if dropout or r>1 else max(.02,r+g.normal(0,.01)))
        if i%2==0:
            f.update('camera',t,None if dropout else (u,pixels(truth,u)[0]+g.normal(0,1.5,len(u))))
        a=f.report()
        e=math.hypot(a['x']-truth[0,0],a['y']-truth[0,1])
        errors.append(e)
        if a['narrow_candidate']:
            narrow.append(e)
        if dropout and t>=1.84:
            assert not a['narrow_candidate']
    return dict(case=case,seed=seed,rmse=float(np.sqrt(np.mean(np.square(errors)))),
                max_error=max(errors),narrow_ticks=len(narrow),narrow_over_5cm=sum(e>.05 for e in narrow),status=f.status)


def replay(run,seed):
    import cv2
    from racing.field.camera_boundary import extract_boundary
    from racing.fusion.params import BoundaryParams
    def rows(name):
        with (run/name).open() as fh:
            return list(csv.DictReader(fh))
    cmd=rows('command.csv'); base=float(cmd[0]['t'])
    events=[]
    for row in cmd:
        events.append((float(row['t']),0,'command',(float(row['duty_applied']),float(row['wheel_expected_rad']))))
    for row in rows('ultrasonic.csv'):
        events.append((float(row['captured_at_s']),1,row['sensor'],float(row['distance_m']) if row['status']=='ok' else None))
    cap=cv2.VideoCapture(str(run/'video.mp4'))
    frame_rows={int(row['video_index']):float(row['captured_at_s']) for row in rows('frames.csv') if row['video_index']}
    i=0
    try:
        while True:
            ok,fr=cap.read()
            if not ok: break
            if i in frame_rows:
                fr=cv2.rotate(cv2.resize(fr,(320,240)),cv2.ROTATE_180)
                uv=np.asarray([(u,v) for u,v in extract_boundary(fr,BoundaryParams()) if v is not None])[::3]
                events.append((frame_rows[i],2,'camera',(uv[:,0],uv[:,1]) if len(uv)>=8 else None))
            i+=1
    finally:
        cap.release()
    f=C2Filter(seed)
    trace=[]
    for t,_,name,value in sorted(events,key=lambda e:(e[0],e[1])):
        if name=='command':
            f.advance(t)
            f.duty,f.steer=value
            trace.append(dict(t=t-base,duty=f.duty,**f.report()))
        else:
            f.update(name,t,value)
    return dict(seed=seed,decoded=i,commands=len(trace),status=f.status,
                narrow_ticks=sum(r['narrow_candidate'] for r in trace),trace=trace)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path)
    p.add_argument('--seed',type=int,default=42)
    args=p.parse_args()
    if args.run:
        print(json.dumps(replay(args.run,args.seed),allow_nan=False))
    else:
        for case in ('nominal','geometry','dropout'):
            print(json.dumps(synthetic(args.seed,case),allow_nan=False))


if __name__=='__main__':
    main()
