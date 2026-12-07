"""Offline isolated quarter-corner, rear-axle coordinates; no global map or PF.
+x incoming tangent; origin is its start, +y left. State [x,y,psi,R,W].
Analytic wall intersection reuses c2_temporal.rays, NOT its obsolete mounts.
Beam and geometry bounds are illustrative assumptions, not calibrated sonar physics.
"""
import math
import numpy as np
from racing.field.angled_race import AngledCalibration
from racing.simulation.c2_temporal import rays
from racing.simulation.c2_feasibility import center_dist

CAL=AngledCalibration()
MOUNTS=((CAL.left_x_m,CAL.left_y_m,math.radians(CAL.left_yaw_deg)),
        (CAL.front_x_m,0.,0.),(CAL.right_x_m,CAL.right_y_m,math.radians(CAL.right_yaw_deg)))
NAMES=('left','front','right')
LEFT_LIMIT=.3844
RIGHT_LIMIT=.4049
L=.18


def predict(states,direction=1,beam_deg=0.):
    """Returns finite central ray ranges or NaN beyond actual 1m model range.
    direction=0 is a competing infinite straight-corridor hypothesis.
    """
    s=np.atleast_2d(states);x,y,h,r,w=s.T
    ans=[]
    for mx,my,yaw in MOUNTS:
        ox=x+mx*np.cos(h)-my*np.sin(h);oy=y+mx*np.sin(h)+my*np.cos(h)
        angle=h+yaw+math.radians(beam_deg)
        if direction:
            distance=rays(ox,direction*oy,direction*angle,r,w)
        else:
            vy=np.sin(angle)
            with np.errstate(divide='ignore',invalid='ignore'):
                aa=(w/2-oy)/vy;bb=(-w/2-oy)/vy
            distance=np.minimum(np.where(aa>0,aa,10.),np.where(bb>0,bb,10.))
        ans.append(np.where((distance>.02)&(distance<=1.),distance,np.nan))
    return np.array(ans).T


def beam_bounds(states,direction=1,half_angle_deg=5.):
    a=np.stack([predict(states,direction,v) for v in np.linspace(-half_angle_deg,half_angle_deg,11 if half_angle_deg else 1)])
    finite=np.isfinite(a)
    lower=np.min(np.where(finite,a,np.inf),axis=0)
    upper=np.max(np.where(finite,a,-np.inf),axis=0)
    return lower,upper


def observe_async(state,speed=.317,steer=0.,ages=(.064,.032,0.),direction=1):
    """Synthetic capture at individual times, exact bicycle constant-motion rewind."""
    state=np.asarray(state,dtype=float);out=[];k=math.tan(steer)/L
    for j,age in enumerate(ages):
        q=state.copy();travel=-speed*age;dh=travel*k
        q[0]+=travel*math.cos(q[2]+dh/2);q[1]+=travel*math.sin(q[2]+dh/2);q[2]+=dh
        out.append(predict(q,direction)[0,j])
    return np.array(out)


def grid(xmin=-.86,xmax=.16):
    return np.array(np.meshgrid(np.arange(xmin,xmax+.001,.02),np.arange(-.06,.061,.02),
        np.arange(-.12,.121,.03),[.36,.38,.40],[.42,.45,.48],indexing='ij')).reshape(5,-1).T


def compatible(states,observation,direction=1,error_m=.015,beam_deg=5.,ages=(.064,.032,0.),v_bound=.60,drop_index=None):
    lo,hi=beam_bounds(states,direction,beam_deg)
    obs=np.asarray(observation).copy()
    if drop_index is not None:obs[drop_index]=np.nan
    ok=np.isfinite(obs);margin=error_m+v_bound*np.asarray(ages)+1e-9
    # A timeout supplies NO positive/free-space evidence and removes no hypothesis.
    good=np.all(~ok[None,:]|((lo-margin<=obs)&(obs<=hi+margin)),axis=1)
    return good,int(ok.sum())


def jacobian(state,direction=1):
    q=np.asarray(state,dtype=float);eps=np.array([.0001,.0001,.0001]);cols=[]
    for j,e in enumerate(eps):
        d=np.zeros(5);d[j]=e;cols.append((predict(q+d,direction)[0]-predict(q-d,direction)[0])/(2*e))
    J=np.array(cols).T
    valid=np.isfinite(J).all(axis=1)
    # Scale to pose changes of 1cm,1cm,.03rad per column for interpretable SVD.
    singular=np.linalg.svd(J[valid]*[.01,.01,.03],compute_uv=False) if valid.any() else np.array([])
    return J,valid,singular


def footprint_clearance(states,direction=1):
    """Conservative rectangular slab disk cover at poses, same c2 gap geometry.
    Covers body [-.04,.21]x±.075 and front protrusion [.21,.27]x±.025.
    Spatial samples are NOT a continuous swept certificate.
    """
    q=np.atleast_2d(states);x,y,h,r,w=q.T;co,si=np.cos(h),np.sin(h);g=np.full(len(q),np.inf)
    for rear,front,half,n in ((-.04,.21,.075,10),(.21,.27,.025,3)):
        slab=(front-rear)/n;off=rear+(np.arange(n)+.5)*slab;rad=math.hypot(slab/2,half)
        xx=x[:,None]+co[:,None]*off;yy=y[:,None]+si[:,None]*off
        center=center_dist(xx,direction*yy,r[:,None]) if direction else abs(yy)
        g=np.minimum(g,np.min(w[:,None]/2-center-rad,axis=1))
    return g
