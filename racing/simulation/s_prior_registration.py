"""Offline independent-frame S map-registration diagnostic.

Uses stored camera centreline points and side sonar; the front echo is
held out for consistency. Ambiguity is an empirical multistart diagnostic,
not a confidence interval. No real pose ground truth or live use.
Requires NumPy, SciPy and pandas. Run on an existing race directory.
"""
import argparse
import json
import math
from pathlib import Path

from racing.simulation.measured_track import Dimensions
from racing.simulation.s_prior import displacement,geometry,center


def audit(run,stride=30):
    import numpy as np
    import pandas as pd
    from scipy.optimize import least_squares
    from scipy.spatial import cKDTree
    d=Dimensions()
    dx,dy=displacement(d)
    total=geometry(dx,dy)[4]
    cp,hh=center(np.linspace(-d.lower_right,total+d.upper_right,601),dx,dy)
    normal=np.c_[-np.sin(hh),np.cos(hh)]
    left=cp+d.width/2*normal
    right=cp-d.width/2*normal
    a=np.vstack([left[:-1],right[:-1]])
    e=np.vstack([np.diff(left,axis=0),np.diff(right,axis=0)])
    tree=cKDTree(cp)
    # Approximate side/front transducer positions from field_measurements.
    mount=np.array([[.18,.075],[.261,0],[.18,-.075]])
    angles=np.array([np.pi/2,0,-np.pi/2])

    def raycast(pose):
        x,y,h=pose
        rot=np.array([[np.cos(h),-np.sin(h)],[np.sin(h),np.cos(h)]])
        o=mount@rot.T+[x,y]
        v=np.c_[np.cos(h+angles),np.sin(h+angles)]
        diff=a[None,:,:]-o[:,None,:]
        den=v[:,None,0]*e[None,:,1]-v[:,None,1]*e[None,:,0]
        with np.errstate(divide="ignore",invalid="ignore"):
            t=(diff[:,:,0]*e[None,:,1]-diff[:,:,1]*e[None,:,0])/den
            u=(diff[:,:,0]*v[:,None,1]-diff[:,:,1]*v[:,None,0])/den
        return np.minimum(1.,np.where((t>=0)&(u>=0)&(u<=1),t,np.inf).min(axis=1))

    def pose_from(q):
        p,h=center([q[0]],dx,dy)
        return np.array([*(p[0]+q[1]*np.array([-np.sin(h[0]),np.cos(h[0])])),
                         h[0]+q[2]])

    control=pd.read_csv(run/"control.csv")
    events=pd.read_csv(run/"events.csv")
    priority=pd.json_normalize(events[events.event=="priority_control"].detail.map(json.loads))
    rows=priority.merge(control,on="now_s",suffixes=("_e","_c"))
    rows["time"]=rows.now_s-rows.now_s.iloc[0]
    rows=rows[(rows.corner==4)&(rows.phase_e=="TURN")].iloc[::stride]
    results=[]
    for _,row in rows.iterrows():
        if row.perception_mode not in ("BEND","STRAIGHT") or not isinstance(row.track_centerline,str):
            continue
        pts=np.array(json.loads(row.track_centerline),dtype=float)
        if pts.ndim!=2 or pts.shape[1]!=2:
            continue
        r=np.linalg.norm(pts,axis=1)
        pts=pts[(pts[:,0]>0)&(r>.15)&(r<.85)&np.isfinite(pts).all(axis=1)]
        if len(pts)<3:
            continue
        sonar=np.array([row.left_m,row.front_m_c,row.right_m])
        valid=np.array([row.left_status,row.front_status,row.right_status])=="ok"
        stamps=np.array([row.left_captured_at_s,row.front_captured_at_s,row.right_captured_at_s])
        valid=valid&np.isfinite(sonar)&(row.now_s-stamps>=0)&(row.now_s-stamps<=.15)
        side=valid&np.array([True,False,True])
        if side.sum()<2 or not 0<=row.now_s-row.track_captured_at_s<=.15:
            continue

        def residual(q):
            x,y,h=pose_from(q)
            rot=np.array([[np.cos(h),-np.sin(h)],[np.sin(h),np.cos(h)]])
            cam=tree.query(pts@rot.T+[x,y])[0]
            ranges=raycast([x,y,h])
            return np.r_[cam/.07/np.sqrt(len(pts))*2,(ranges[side]-sonar[side])/.035]

        sols=[]
        for ss in np.linspace(-.55,total+.35,10):
            for ang in (-.25,0.,.25):
                opt=least_squares(residual,[ss,0.,ang],
                    bounds=([-.72,-.14,-.6],[total+.5,.14,.6]),
                    loss="soft_l1",max_nfev=55)
                if np.isfinite(opt.cost):
                    sols.append((float(opt.cost),opt.x))
        if not sols:
            continue
        sols.sort(key=lambda z:z[0])
        cost,q=sols[0]
        alts=[b for c,b in sols if c<=cost+.5]
        span=float(np.ptp([b[0] for b in alts]))
        pred=raycast(pose_from(q))
        front_error=float(abs(pred[1]-sonar[1])) if valid[1] else None
        results.append(dict(time_s=float(row.time),cost=cost,
                    progress_m=float(q[0]),lateral_m=float(q[1]),heading_error_rad=float(q[2]),
                    near_optimal_progress_span_m=span,front_abs_error_m=front_error,
                    observed_points=len(pts),predicted_ranges_m=pred.tolist(),
                    observed_ranges_m=[float(v) if ok else None for v,ok in zip(sonar,valid)]))
    return dict(run=str(run),frames_used=len(results),
                ambiguous_frames=sum(q["near_optimal_progress_span_m"]>.30 for q in results),
                front_error_over_10cm=sum(q["front_abs_error_m"] is not None
                                         and q["front_abs_error_m"]>.10 for q in results),
                records=results,registration_verified=False,usable_for_control=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("--stride",type=int,default=30)
    args=p.parse_args()
    if args.stride<1:
        p.error("positive stride required")
    print(json.dumps(audit(args.run,args.stride),indent=2,allow_nan=False))


if __name__=="__main__":
    main()
