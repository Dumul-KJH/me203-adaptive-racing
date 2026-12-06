"""Offline photo S-map candidate and temporal registration diagnostic.

Photo trace: operator overhead image, 1408x1056 display coordinates / 4.
Visible floor edges are hand-traced. 600 mm ruler interval ~418 display px.
Single scale and rotation only; perspective and obscured edges remain uncertain.
Requires NumPy/SciPy/pandas/matplotlib on PC; never imports hardware.
No output is authorized for live control or a real collision certificate.
"""
import argparse
import json
import math
import tarfile

import numpy as np
from scipy.interpolate import UnivariateSpline
from scipy.spatial import cKDTree
from matplotlib.path import Path

LEFT_PIX=[(0,174.2),(50,171.8),(87.5,169.8),(105,167.2),(113,162.5),
          (120.8,158),(127.8,151.8),(132.8,144),(135.8,137),(137,130.5),
          (137.5,117.5),(141,98),(148,79.5),(159.2,59),(175.2,41.2),
          (194.8,28.2),(224.2,17.5),(242.5,14.5),(290,12.5),(351.8,9.8)]
RIGHT_PIX=[(0,256.8),(50,253.5),(87.5,250.8),(112.5,248.5),(137.5,243.8),
           (159,236),(179.5,222.8),(197.5,203.8),(209.5,183.8),
           (216.2,163.8),(219,145.2),(220,131),(220.8,121.5),(224,112.5),
           (230,107.2),(238.2,102.5),(246.2,97.2),(256.2,93.5),(300,91.5),(351.8,89)]
SEED_PIX=[(20.4,218.3),(31.6,217.7),(42.8,217),(53.8,216.4),(64.9,215.6),
          (76,214.5),(87.3,213.4),(98.6,211.8),(109.6,209.1),(120.2,205),
          (130.1,199.7),(139.2,193.5),(147.2,186.3),(154.2,178.4),
          (160.2,169.9),(165.2,161),(169.1,151.6),(172.3,141.5),
          (175.2,130.7),(178.8,119.7),(183.1,109.2),(188.3,99.7),
          (194.5,91.1),(201.6,83.3),(209.4,76.4),(218,70.4),
          (227.5,65.2),(237.4,61.2),(247.5,58.3),(258.2,55.8),
          (269.2,53.9),(280.4,53.1),(291.6,52.9)]
SCALE=.6/418*4
ANGLE=math.atan2(2.7,50.)
ROT=np.array([[math.cos(ANGLE),math.sin(ANGLE)],[-math.sin(ANGLE),math.cos(ANGLE)]])


def world(points):
    return ((np.asarray(points)-[0.,215.5])*[1,-1])@ROT.T*SCALE


L,R,P=map(world,(LEFT_PIX,RIGHT_PIX,SEED_PIX))
A=np.vstack((L[:-1],R[:-1]))
E=np.vstack((np.diff(L,axis=0),np.diff(R,axis=0)))
LENS=(E*E).sum(1)
POLY=Path(np.vstack((L,R[::-1])))


def wall_dist(p):
    d=np.asarray(p)[...,None,:]-A
    t=np.clip((d*E).sum(-1)/LENS,0,1)
    return np.sqrt(((d-t[...,None]*E)**2).sum(-1).min(-1))


def ray(o,v):
    d=A-o[...,None,:]
    den=v[...,None,0]*E[:,1]-v[...,None,1]*E[:,0]
    with np.errstate(divide="ignore",invalid="ignore"):
        t=(d[...,0]*E[:,1]-d[...,1]*E[:,0])/den
        u=(d[...,0]*v[...,None,1]-d[...,1]*v[...,None,0])/den
    return np.where((t>=0)&(u>=0)&(u<=1),t,np.inf).min(-1)


def reference():
    """Smooth the photo-derived seed and check sampled modeled footprint."""
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))]
    u=np.linspace(0,s[-1],int(s[-1]/.005)+1)
    off,rad=[],[]
    for lo,hi,w,n in [(-.04,.21,.075,10),(.21,.27,.025,3)]:
        slab=(hi-lo)/n
        off.extend(lo+(np.arange(n)+.5)*slab)
        rad.extend([math.hypot(slab/2,w)]*n)
    for smooth in [1e-5,3e-5,1e-4,3e-4,.001,.003]:
        sp=[UnivariateSpline(s,P[:,j],s=smooth) for j in (0,1)]
        p=np.stack([f(u) for f in sp],-1)
        v=np.stack([f.derivative()(u) for f in sp],-1)
        acc=np.stack([f.derivative(2)(u) for f in sp],-1)
        h=np.arctan2(v[:,1],v[:,0])
        k=(v[:,0]*acc[:,1]-v[:,1]*acc[:,0])/np.linalg.norm(v,axis=1)**3
        disks=p[:,None,:]+np.asarray(off)[None,:,None]*np.c_[np.cos(h),np.sin(h)][:,None,:]
        gap=float((wall_dist(disks)-np.asarray(rad)).min())
        inside=POLY.contains_points(disks.reshape(-1,2)).all()
        if inside and max(abs(k))<=math.tan(.384)/.18 and gap>=.04:
            return p,h,k,gap
    raise ValueError("no feasible sampled photo candidate")


def replay(archive):
    """Retrospective C4 interval only. Pose beam is NOT a confidence interval."""
    import pandas as pd
    p,h,k,gap=reference()
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    n=np.c_[-np.sin(h),np.cos(h)]
    l,r=ray(p,n),ray(p,-n)
    good=np.isfinite(l)&np.isfinite(r)&((l+r)<.65)&((l+r)>.30)
    cent=p[good]+n[good]*(l[good]-r[good])[:,None]/2
    tree=cKDTree(cent)
    i,o,b=np.meshgrid(np.arange(0,len(p),5),np.arange(-.15,.151,.025),
                      np.arange(-.50,.501,.10),indexing="ij")
    i,o,b=i.ravel(),o.ravel(),b.ravel()
    xy=p[i]+o[:,None]*n[i]
    yaw=h[i]+b
    cos,sin=np.cos(yaw),np.sin(yaw)
    ok=POLY.contains_points(xy)&(wall_dist(xy)>.06)
    i,o,b,xy,yaw,cos,sin=[v[ok] for v in (i,o,b,xy,yaw,cos,sin)]
    origins=xy[:,None,:]+np.stack([
        cos[:,None]*[.18,.261,.18]-sin[:,None]*[.075,0,-.075],
        sin[:,None]*[.18,.261,.18]+cos[:,None]*[.075,0,-.075]],axis=-1)
    th=yaw[:,None]+[math.pi/2,0,-math.pi/2]
    ranges=np.minimum(1.,ray(origins,np.stack([np.cos(th),np.sin(th)],axis=-1)))
    with tarfile.open(archive) as t:
        c=pd.read_csv(t.extractfile("./control.csv"))
        ev=pd.read_csv(t.extractfile("./events.csv"))
        q=pd.json_normalize(ev[ev.event=="priority_control"].detail.map(json.loads))
        m=q.merge(c,on="now_s",suffixes=("_e","_c"))
    m["time"]=m.now_s-m.now_s.iloc[0]
    turns=m[(m.corner==4)&(m.phase_e=="TURN")]
    if turns.empty:
        return []
    start=turns.now_s.iloc[0]-.8
    end=turns.now_s.iloc[-1]
    rows=m[(m.now_s>=start)&(m.now_s<=end)]
    last_t=None
    last_stamp=-1.
    beam=cost=None
    out=[]
    for _,row in rows.iterrows():
        stamp=row.track_captured_at_s
        if not np.isfinite(stamp) or stamp<=last_stamp or row.now_s-stamp>.15:
            continue
        if row.perception_mode not in ("BEND","STRAIGHT") or row.track_confidence<.6:
            continue
        try:
            pts=np.asarray(json.loads(row.track_centerline),float)
        except (TypeError,ValueError):
            continue
        if pts.ndim!=2 or pts.shape[1]!=2:
            continue
        d=np.linalg.norm(pts,axis=1)
        pts=pts[np.isfinite(pts).all(1)&(pts[:,0]>0)&(d>.15)&(d<.85)]
        if len(pts)<3:
            continue
        obs=np.array([row.left_m,row.front_m_c,row.right_m])
        ss=np.array([row.left_captured_at_s,row.front_captured_at_s,row.right_captured_at_s])
        valid=(np.array([row.left_status,row.front_status,row.right_status])=="ok")
        valid=valid&np.isfinite(obs)&(row.now_s-ss<=.15)&(row.now_s-ss>=0)
        if not valid[[0,2]].all():
            continue
        last_stamp=stamp
        pred=xy[:,None,:]+np.stack([
            cos[:,None]*pts[:,0]-sin[:,None]*pts[:,1],
            sin[:,None]*pts[:,0]+cos[:,None]*pts[:,1]],axis=-1)
        cam=tree.query(pred)[0]
        side=ranges[:,[0,2]]-obs[[0,2]]
        emission=np.mean(np.minimum((cam/.065)**2,16),axis=1)
        emission+=np.mean(np.minimum((side/.04)**2,16),axis=1)
        if beam is not None:
            dt=row.now_s-last_t
            interval=m[(m.now_s>=last_t)&(m.now_s<row.now_s)]
            # Weak command-derived motion prior, not measured odometry.
            travel=.317*dt*float((interval.motor_pwm_c>0).mean()) if len(interval) else 0.
            steer=float(interval.steering_rad_c.mean()) if len(interval) else 0.
            dyaw=travel*math.tan(steer)/.18
            ph=yaw[beam]+dyaw/2
            predxy=xy[beam]+travel*np.c_[np.cos(ph),np.sin(ph)]
            dif=xy[:,None,:]-predxy[None,:,:]
            hd=np.arctan2(np.sin(yaw[:,None]-yaw[beam]-dyaw),
                          np.cos(yaw[:,None]-yaw[beam]-dyaw))
            motion=(dif*dif).sum(-1)/(.035+.15*dt)**2+hd*hd/(.12+.25*dt)**2
            ds=arc[i][:,None]-arc[i[beam]][None,:]
            motion=np.where((ds>=-.055)&(ds<=.60*dt+.08),motion,np.inf)
            total=emission+np.min(motion+cost[None,:],axis=1)
        else:
            total=emission.copy()
        best=np.argsort(total)[:80]
        best=best[np.isfinite(total[best])]
        if not len(best):
            beam=cost=None
            last_t=None
            continue
        beam=best
        cost=total[best]-total[best[0]]
        last_t=row.now_s
        j=best[0]
        alts=best[cost<=2.]
        out.append(dict(t=round(float(row.time),3),s=float(arc[i[j]]),
                        span=float(np.ptp(arc[i[alts]])),lat=float(o[j]),yaw=float(b[j]),
                        cam=float(np.sqrt(np.mean(cam[j]**2))),side=float(np.max(abs(side[j]))),
                        front=float(abs(ranges[j,1]-obs[1])) if valid[1] else None,
                        phase=row.phase_e))
    return out


def report(archive=None):
    p,h,k,gap=reference()
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    rows=replay(archive) if archive else []
    # Provisional diagnostic gates, not statistically calibrated.
    passed=lambda r:(r["span"]<=.10 and r["cam"]<=.07 and r["side"]<=.05
                     and r["front"] is not None and r["front"]<=.10)
    return dict(schema="me203-photo-s-offline/1",
                source="hand-traced overhead photo, single ruler scale, no homography",
                length_m=float(s[-1]),min_radius_m=float(1/max(abs(k))),
                nominal_sampled_gap_m=gap,
                reference=[dict(s_m=float(t),x_m=float(x),y_m=float(y),yaw_rad=float(a),
                                curvature_inv_m=float(c),steering_rad=math.atan(.18*c))
                           for t,(x,y),a,c in zip(s,p,h,k)],
                left_wall_m=L.tolist(),right_wall_m=R.tolist(),
                frames=len(rows),diagnostic_pass_frames=sum(passed(r) for r in rows),
                records=rows,registration_verified=False,usable_for_control=False)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--archive",help="single run tar.gz with ./control.csv and ./events.csv")
    args=ap.parse_args()
    print(json.dumps(report(args.archive),indent=2,allow_nan=False))
