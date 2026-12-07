"""Offline curvature-ramp library and bounded common-action tests.
Reuses existing local C2 path/body model. No actuator or hardware imports.
"""
import itertools,math
import numpy as np
from racing.simulation.c2_feasibility import path,gap
from racing.simulation.local_corner_geometry import footprint_clearance,L,LEFT_LIMIT,RIGHT_LIMIT


def geometry_set():return list(itertools.product((.36,.38,.40),(.42,.45,.48)))


def curve(bias=0.,radius=.485,ramp=.18,e=0.,psi=0.):
    """Quintic straight-entry join with zero initial curvature; analytic ramp bend.
    Entry pose x=-.55,y=e,heading=psi. Endpoint derivatives match tangent.
    """
    X,Y,H,_,start,total=path(bias,radius,ramp)
    bend=X>=start-1e-9;Xb,Yb,Hb=X[bend],Y[bend],H[bend]
    n=max(30,math.ceil((start+.55)/.003));xp=np.linspace(-.55,start,n,endpoint=False)
    D=start+.55
    if D<=.02:raise ValueError('insufficient entry join distance')
    # y(t)=a0+a1*t+a3*t^3+a4*t^4+a5*t^5; y''(0)=y''(1)=0.
    a0=e;a1=D*math.tan(psi)
    a3,a4,a5=np.linalg.solve([[1,1,1],[3,4,5],[6,12,20]],[-bias-a0-a1,-a1,0])
    u=(xp+.55)/D
    yp=a0+a1*u+a3*u**3+a4*u**4+a5*u**5
    dy=(a1+3*a3*u**2+4*a4*u**3+5*a5*u**4)/D
    return np.vstack((np.r_[xp,Xb],np.r_[yp,Yb],np.r_[np.arctan(dy),Hb]))


def metrics(q):
    x,y,h=q;s=np.r_[0,np.cumsum(np.hypot(np.diff(x),np.diff(y)))];k=np.gradient(h,s)
    steer=np.arctan(L*k);rate=np.gradient(steer,s)
    return dict(length_m=float(s[-1]),max_curvature=float(max(abs(k))),max_left_rad=float(max(0.,max(steer))),
        max_right_rad=float(max(0.,-min(steer))),initial_steer_rad=float(steer[0]),
        max_steer_per_m=float(max(abs(rate))),max_curvature_per_m=float(max(abs(np.gradient(k,s)))),
        time_at_0317_s=float(s[-1]/.317),time_at_110_s=float(s[-1]/1.10),
        moving_turn_length_m=float(sum(np.diff(s)[abs((k[:-1]+k[1:])/2)>.01])),
        nominal_gap_m=gap(q),geometry_gap_m=min(gap(q,r,w) for r,w in geometry_set()),
        steering_feasible=bool(max(steer)<=LEFT_LIMIT+1e-4 and min(steer)>=-RIGHT_LIMIT-1e-4))


def rigid_path(q,initial):
    """Same robot-relative spatial curvature schedule executed from another pose."""
    x,y,h=initial[:3];dx=q[0]-q[0,0];dy=q[1]-q[1,0];angle=h-q[2,0]
    return np.vstack((x+np.cos(angle)*dx-np.sin(angle)*dy,
                      y+np.sin(angle)*dx+np.cos(angle)*dy,q[2]+angle))


def envelope_gap(q,states,stride=5):
    """All supplied states and geometries, deterministic sampled minimum."""
    q=q[:,::stride];worst=np.inf
    for chunk in np.array_split(states,max(1,math.ceil(len(states)/128))):
        if not len(chunk):continue
        dx=q[0]-q[0,0];dy=q[1]-q[1,0];a=chunk[:,2]-q[2,0]
        xx=chunk[:,0,None]+np.cos(a[:,None])*dx-np.sin(a[:,None])*dy
        yy=chunk[:,1,None]+np.sin(a[:,None])*dx+np.cos(a[:,None])*dy
        hh=chunk[:,2,None]+q[2]-q[2,0]
        flat=np.column_stack((xx.ravel(),yy.ravel(),hh.ravel(),np.repeat(chunk[:,3],len(dx)),np.repeat(chunk[:,4],len(dx))))
        worst=min(worst,float(footprint_clearance(flat).min()))
    return worst


def common_actions(states,speed=.317,distance=.18,lag=.08,initial_steer=0.,step=.01,direction=1):
    """Finite action set, spatial horizon only; never implies a full-corner path.
    Tests every provided state, with steering slew <=6rad/s. No filtering of
    unsafe starting states. lag, speed and geometry are explicit hypotheses.
    """
    targets=np.array([-.10,0.,.10,.20,.30,LEFT_LIMIT]);out=[];states=np.asarray(states)
    for target in targets:
        q=states.copy();steer=initial_steer;worst=float(footprint_clearance(q,direction).min())
        ds=distance/math.ceil(distance/step);dt=ds/speed
        for _ in range(math.ceil(distance/step)):
            steer+=float(np.clip((target-steer)*min(1.,dt/max(lag,1e-9)),-6*dt,6*dt))
            dh=ds*math.tan(steer)/L
            q[:,0]+=ds*np.cos(q[:,2]+dh/2);q[:,1]+=ds*np.sin(q[:,2]+dh/2);q[:,2]+=dh
            worst=min(worst,float(footprint_clearance(q,direction).min()))
        out.append(dict(target_rad=float(target),minimum_gap_m=worst,feasible_006=bool(worst>=.06),
                        distance_m=distance,speed_mps=speed,lag_s=lag))
    return out


def oracle_tracking(speed,lag=.08,shift=0.,yaw_error=0.,rate=6.,initial_steer=0.):
    """Existing C2 PP equations, explicit field rate/asymmetric limits.
    c2_feasibility.sim hard-codes 8rad/s and symmetric limits, so cannot be
    used unchanged to validate the field's 6rad/s contract. Truth is oracle.
    No sonar/safety/slip/traction simulation. Returns model-only metrics.
    """
    from scipy.spatial import cKDTree
    q=curve();X,Y,H=q;arc=np.r_[0,np.cumsum(np.hypot(np.diff(X),np.diff(Y)))];tree=cKDTree(q[:2].T)
    x,y,h=X[0],Y[0]+shift,H[0]+yaw_error;delta=initial_steer;dt=.0327;last=0;trace=[];peak_rate=0.;peak=0.;done=False
    for _ in range(500):
        _,j=tree.query([x,y]);last=max(last,int(j));s=arc[last]+.30
        if s>=arc[-1] and y>=Y[-1]-.1:done=True;break
        tx,ty=np.interp(s,arc,X),np.interp(s,arc,Y);dx,dy=tx-x,ty-y
        yy=-dx*math.sin(h)+dy*math.cos(h)
        target=float(np.clip(math.atan2(2*L*yy,dx*dx+dy*dy),-RIGHT_LIMIT,LEFT_LIMIT))
        old=delta;delta+=float(np.clip((target-delta)*min(1.,dt/lag),-rate*dt,rate*dt))
        k=math.tan(delta)/L;nh=h+speed*k*dt
        if abs(k)<1e-9:x+=speed*dt*math.cos(h);y+=speed*dt*math.sin(h)
        else:x+=(math.sin(nh)-math.sin(h))/k;y-=(math.cos(nh)-math.cos(h))/k
        h=nh;trace.append((x,y,h));peak=max(peak,abs(delta));peak_rate=max(peak_rate,abs(delta-old)/dt)
    arr=np.array(trace).T
    return dict(nominal_gap_m=gap(arr),geometry_gap_m=min(gap(arr,r,w) for r,w in geometry_set()),
                elapsed_s=len(trace)*dt,endpoint_reached=done,max_steer_rad=peak,max_rate_rad_s=peak_rate)
