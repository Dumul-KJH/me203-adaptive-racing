"""Offline independent-frame C2 registration diagnostic, not a pose estimator.

Requires numpy, scipy, pandas, OpenCV. Run on an extracted real run directory.
Approximate analytic local wall rays, no beam/echo association or delayed
pose correction. Front range is reported as a held-out consistency check.
"""
import argparse
import math
from pathlib import Path
import cv2
import numpy as np
import pandas as pd
from scipy.optimize import least_squares
from racing.field.camera_boundary import extract_boundary
from racing.fusion.params import BoundaryParams
from racing.fusion.camera_model import CameraPose,PinholeCamera
from racing.simulation.measured_track import Dimensions

R=Dimensions().radius
W=Dimensions().width


def rays(orig,ang):
    orig=np.asarray(orig)
    ang=np.asarray(ang)
    vx,vy=np.cos(ang),np.sin(ang)
    x,y=orig[...,0],orig[...,1]
    ans=np.full_like(ang,10.,dtype=float)
    with np.errstate(divide="ignore",invalid="ignore"):
        for off in [-W/2,W/2]:
            rad=R-off
            t=(off-y)/vy
            ans=np.minimum(ans,np.where((t>0)&(x+t*vx<=0),t,10.))
            t=(rad-x)/vx
            ans=np.minimum(ans,np.where((t>0)&(y+t*vy>=R),t,10.))
            b=x*vx+(y-R)*vy
            c=x*x+(y-R)**2-rad*rad
            d=b*b-c
            for sign in [-1,1]:
                t=-b+sign*np.sqrt(np.maximum(0,d))
                xx,yy=x+t*vx,y+t*vy
                ans=np.minimum(ans,np.where((d>=0)&(t>0)&(xx>=0)&(yy<=R),t,10.))
    return ans


def world(x,y,h,xx,yy):
    return np.stack([x+np.cos(h)*xx-np.sin(h)*yy,
                     y+np.sin(h)*xx+np.cos(h)*yy],axis=-1)


def audit(run):
    c=pd.read_csv(run/"control.csv")
    f=pd.read_csv(run/"frames.csv").dropna(subset=["video_index"]).copy()
    t0=c.now_s.iloc[0]
    f["rel"]=f.captured_at_s-t0
    cam=PinholeCamera(320,240,math.radians(41.4))
    cap=cv2.VideoCapture(str(run/"video.mp4"))
    frames=[]
    try:
        while True:
            ok,fr=cap.read()
            if not ok:
                break
            frames.append(cv2.rotate(cv2.resize(fr,(320,240)),cv2.ROTATE_180))
    finally:
        cap.release()
    print("video decoded",len(frames))
    mount=np.array([[.18,.075],[.261,0],[.18,-.075]])
    yaw=np.array([math.pi/2,0,-math.pi/2])
    for ts in [1.8,2.81,3.13,3.46,3.79,3.95,4.37]:
        row=f.iloc[np.argmin(abs(f.rel-ts))]
        tm=row.rel
        fr=frames[int(row.video_index)]
        cols=extract_boundary(fr,BoundaryParams())
        uv=np.array([(u,v) for u,v in cols if v is not None])
        if len(uv)<8:
            print("t",tm,"insufficient boundary points")
            continue
        a=c.iloc[np.argmin(abs(c.now_s-row.captured_at_s))]
        sonar=np.array([a[n+"_m"] if a[n+"_status"]=="ok" and
                        abs(a[n+"_captured_at_s"]-row.captured_at_s)<=.12 else np.nan
                        for n in ["left","front","right"]])
        side=np.isfinite(sonar)&np.array([True,False,True])

        def res(q):
            x,y,h,pitch=q
            pose=CameraPose(pitch,0.,.025)
            gp=np.array([cam.ground_from_pixel(u,v,pose) or (10.,0.) for u,v in uv])
            bear=np.arctan2(gp[:,1],gp[:,0])
            rr=rays(world(x,y,h,.21,.005),bear+h)
            pp=np.array([cam.project_ground(r*math.cos(b),r*math.sin(b),pose) or (0,120)
                         for r,b in zip(rr,bear)])
            px=(pp[:,1]-uv[:,1])/3
            sr=rays(world(x,y,h,mount[:,0],mount[:,1]),h+yaw)
            side_res=(np.minimum(sr[side],1.)-sonar[side])/.025
            return np.r_[px/np.sqrt(len(px))*2,side_res,
                         (pitch-math.radians(11.8))/math.radians(.8)]

        sols=[]
        for x in [-1.2,-.75,-.4,-.15,.05,.25,.45]:
            for h in [0,.35,.8,1.4]:
                q=least_squares(res,[x,-.03,h,math.radians(11.8)],
                    bounds=([-1.6,-.16,-.35,math.radians(11.)],
                            [.55,.95,1.85,math.radians(12.6)]),
                    loss="soft_l1",max_nfev=70)
                sols.append((q.cost,q.x))
        sols.sort(key=lambda x:x[0])
        best=sols[0]
        q=best[1]
        sr=rays(world(*q[:3],mount[:,0],mount[:,1]),q[2]+yaw)
        alts=[v for v in sols if v[0]<=best[0]+.5]
        print("t",round(tm,3),"pts",len(uv),"sonar",np.round(sonar,3),
              "best",np.round(q,3),"cost",round(best[0],3),
              "alt x span",round(min(v[1][0] for v in alts),3),
              round(max(v[1][0] for v in alts),3),"pred sonar",np.round(sr,3),
              flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    audit(p.parse_args().run)
