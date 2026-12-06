"""Offline C4+C5 reference search on the existing measured-track hypothesis.

The dimensions constrain a symmetric S, not surveyed wall coordinates.
All checks are sampled in an ideal tube; oracle tracking is not localization.
No GPIO, live controller imports, speed authorization or automatic deployment.
Run on a PC with NumPy/SciPy.
"""
import argparse
import json
import math
from pathlib import Path

from racing.simulation.measured_track import Dimensions

WHEELBASE=.18
MAX_STEER=.384
RMIN=.445
PRE=.60
POST=.65


def displacement(d):
    """Forward, left displacement in metres in the C4 tangent frame."""
    return d.long_side-d.lower_right-d.upper_right,d.bottom-d.top


def geometry(dx,dy):
    if not all(math.isfinite(v) and v>0 for v in (dx,dy)):
        raise ValueError("positive displacement required")
    phi=min(math.pi/2,2*math.atan2(dy,dx))
    radius=dx/(2*math.sin(phi))
    arc=radius*phi
    connector=max(0.,dy-dx)
    return phi,radius,arc,connector,2*arc+connector


def center(s,dx,dy):
    import numpy as np
    phi,r,a,c,total=geometry(dx,dy)
    s=np.asarray(s,dtype=float)
    z=np.clip(s,0,a)
    h=z/r
    x=r*np.sin(h)
    y=r*(1-np.cos(h))
    t=np.clip(s-a,0,c)
    x+=t*np.cos(phi)
    y+=t*np.sin(phi)
    z=np.clip(s-a-c,0,a)
    h=phi-z/r
    x+=r*(np.sin(phi)-np.sin(h))
    y+=r*(np.cos(h)-np.cos(phi))
    x+=np.minimum(s,0)+np.maximum(s-total,0)
    yaw=np.where(s<0,0,np.where(s<a,s/r,
                 np.where(s<a+c,phi,np.where(s<total,(total-s)/r,0))))
    return np.c_[x,y],yaw


def footprint():
    import numpy as np
    off=[]
    rad=[]
    # Body + narrower front sensor protrusion. Rear axle datum and
    # front/rear offsets are estimates, explicitly not certified.
    for rear,front,half,n in [(-.04,.21,.075,10),(.21,.27,.025,3)]:
        slab=(front-rear)/n
        off.extend(rear+(np.arange(n)+.5)*slab)
        rad.extend([math.hypot(slab/2,half)]*n)
    return np.asarray(off),np.asarray(rad)


def make_model(dx,dy,width):
    import numpy as np
    from scipy.spatial import cKDTree
    if width<=0 or width/2>=geometry(dx,dy)[1]:
        raise ValueError("invalid tube width")
    cloud=center(np.linspace(-1.1,geometry(dx,dy)[4]+1.2,2001),dx,dy)[0]
    return cKDTree(cloud),width


def setup(dx,dy,width):
    import numpy as np
    from scipy.interpolate import CubicSpline
    knots=np.linspace(-PRE,geometry(dx,dy)[4]+POST,21)
    base,h=center(knots,dx,dy)
    normals=np.c_[-np.sin(h),np.cos(h)]
    off,rad=footprint()
    nominal=make_model(dx,dy,width)

    def evaluate(z,step=.005,truth=None):
        xy=base+np.asarray(z)[:,None]*normals
        spline=CubicSpline(knots,xy,bc_type=((1,[1.,0.]),(1,[1.,0.])))
        u=np.linspace(knots[0],knots[-1],
                      math.ceil((knots[-1]-knots[0])/step)+1)
        p,v,a=spline(u),spline(u,1),spline(u,2)
        speed=np.maximum(np.linalg.norm(v,axis=1),1e-9)
        k=(v[:,0]*a[:,1]-v[:,1]*a[:,0])/speed**3
        tangent=v/speed[:,None]
        disks=p[:,None,:]+off[None,:,None]*tangent[:,None,:]
        tree,w=nominal if truth is None else truth
        gaps=w/2-rad-tree.query(disks)[0]
        _,h0=center(u,dx,dy)
        forward=np.sum(v*np.c_[np.cos(h0),np.sin(h0)],axis=1)
        return p,tangent,k,gaps,forward
    return knots,evaluate,nominal


def oracle(p,tangent,k,truth,shift,angle,lag=.08):
    """Illustrative exact-pose tracking at measured 30% speed.
    The servo lag, feedback gains and geometry are assumptions.
    """
    import numpy as np
    off,rad=footprint()
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    yaw=np.arctan2(tangent[:,1],tangent[:,0])
    pos=p[0].copy()+shift*np.array([-tangent[0,1],tangent[0,0]])
    h=yaw[0]+angle
    steer=0.
    idx=0
    dt=.0327
    v=.317
    tree,w=truth
    gmin=math.inf
    error=0.
    passed=False
    for n in range(400):
        ids=np.arange(max(0,idx-8),min(len(p),idx+20))
        idx=int(ids[np.argmin(np.sum((p[ids]-pos)**2,axis=1))])
        c,s=math.cos(h),math.sin(h)
        gap=float(np.min(w/2-rad-tree.query(pos+off[:,None]*np.array([c,s]))[0]))
        gmin=min(gmin,gap)
        lateral=float(np.dot(p[idx]-pos,[-math.sin(yaw[idx]),math.cos(yaw[idx])]))
        heading=math.atan2(math.sin(yaw[idx]-h),math.cos(yaw[idx]-h))
        error=max(error,abs(lateral))
        if gap<=0:
            break
        if idx>=len(p)-3:
            passed=True
            break
        j=min(len(k)-1,int(np.searchsorted(arc,arc[idx]+v*lag)))
        request=np.clip(math.atan(WHEELBASE*(k[j]+8*lateral+4*heading)),
                        -MAX_STEER,MAX_STEER)
        steer+=np.clip((request-steer)*min(1.,dt/lag),-8*dt,8*dt)
        curvature=math.tan(steer)/WHEELBASE
        nh=h+v*dt*curvature
        if abs(curvature)<1e-8:
            pos+=v*dt*np.array([c,s])
        else:
            pos+=np.array([(math.sin(nh)-s)/curvature,(c-math.cos(nh))/curvature])
        h=nh
    return dict(passed=passed,sampled_gap_m=gmin,max_lateral_error_m=error,
                elapsed_s=n*dt,initial_shift_m=shift,initial_heading_rad=angle)


def search(d=None,maxiter=100,run_oracle=True):
    import numpy as np
    from scipy.optimize import minimize
    d=Dimensions() if d is None else d
    dx,dy=displacement(d)
    knots,evaluate,nominal=setup(dx,dy,d.width)
    # Illustrative assembly stress, not empirical distribution.
    cases=[(dx,dy),(dx-.025,dy),(dx+.025,dy),(dx,dy-.025),(dx,dy+.025)]
    stress_width=d.width-.03
    truths=[make_model(x,y,stress_width) for x,y in cases]
    limit=.90/RMIN  # leave room below measured maximum on coarse solve
    def constraints(z):
        _,_,k,_,forward=evaluate(z[:-1],.035)
        gaps=[evaluate(z[:-1],.035,tr)[3].ravel()-z[-1] for tr in truths]
        return np.r_[limit-k,limit+k,*gaps,forward-.45]
    def objective(z):
        return -z[-1]+.01*np.mean(z[:-1]**2)+.003*np.mean(np.diff(z[:-1],n=2)**2)
    result=minimize(objective,np.r_[np.zeros(len(knots)),.03],
                    method="SLSQP",bounds=[(-.13,.13)]*len(knots)+[(-.2,.15)],
                    constraints=[{"type":"ineq","fun":constraints}],
                    options={"maxiter":maxiter,"ftol":1e-8})
    z=result.x[:-1]
    p,tangent,k,gap,forward=evaluate(z)
    gaps=[float(evaluate(z,.005,tr)[3].min()) for tr in truths]
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    steering=np.arctan(WHEELBASE*k)
    sample_pass=bool(result.success and max(abs(steering))<=MAX_STEER
                     and float(gap.min())>=.02 and min(gaps)>=.02
                     and float(forward.min())>=.45)
    audit=[]
    if run_oracle and sample_pass:
        for i,tr in enumerate(truths):
            for shift in (-.03,0.,.03):
                for angle in (-.08,0.,.08):
                    audit.append(dict(case=i,**oracle(p,tangent,k,tr,shift,angle)))
    return dict(schema="me203-s-prior-offline/1",frame="C4 tangent; x forward y left",
                geometry_source="existing measured-track closure hypothesis; not surveyed S walls",
                forward_displacement_m=dx,left_displacement_m=dy,
                inferred_center_radius_m=geometry(dx,dy)[1],
                nominal_width_m=d.width,stress_width_m=stress_width,stress_displacements_m=cases,
                solver_success=bool(result.success),solver_message=str(result.message),
                iterations=int(result.nit),sampled_conditions_met=sample_pass,
                length_m=float(arc[-1]),entry_offset_m=float(z[0]),
                max_left_steer_deg=float(np.degrees(max(steering))),
                max_right_steer_deg=float(np.degrees(-min(steering))),
                min_radius_m=float(1/max(abs(k))),
                nominal_sampled_gap_m=float(gap.min()),stress_sampled_gaps_m=gaps,
                oracle_count=len(audit),oracle_pass_count=sum(a["passed"] for a in audit),
                oracle_min_sampled_gap_m=min((a["sampled_gap_m"] for a in audit),default=None),
                oracle_cases=audit,knots_s_m=knots.tolist(),offsets_m=z.tolist(),
                reference=[dict(s_m=float(s),x_m=float(x),y_m=float(y),
                                yaw_rad=math.atan2(v[1],v[0]),curvature_inv_m=float(c),
                                steering_rad=float(delta))
                           for s,(x,y),v,c,delta in zip(arc,p,tangent,k,steering)],
                usable_for_control=False,registration_verified=False,
                continuous_feasibility_verified=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,help="offline report JSON, never a live config")
    parser.add_argument("--maxiter",type=int,default=100)
    parser.add_argument("--no-oracle",action="store_true")
    args=parser.parse_args()
    if not 1<=args.maxiter<=300:
        parser.error("maxiter in [1,300]")
    report=search(maxiter=args.maxiter,run_oracle=not args.no_oracle)
    if args.output:
        args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print(json.dumps({k:v for k,v in report.items() if k not in
                      ("reference","oracle_cases")},indent=2,allow_nan=False))
    if not report["sampled_conditions_met"]:
        raise SystemExit(1)


if __name__=="__main__":
    main()
