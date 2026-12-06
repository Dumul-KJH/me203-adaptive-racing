"""Offline local C2 feasibility audit. Not a live controller or safety certificate.

Requires numpy/scipy on a PC. Coordinates: incoming tangent (0,0),
incoming +x, outgoing +y; rear axle is the tracking reference.
"""
import math
import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.spatial import cKDTree

from racing.simulation.measured_track import Dimensions

R=Dimensions().radius
W=Dimensions().width
L=.18
RMIN=.445  # recorded 30% PWM full-left circle; not a high-speed limit


def center_dist(x,y,r):
    a=np.hypot(np.maximum(x,0),y)
    b=np.hypot(x-r,np.minimum(y-r,0))
    ang=np.clip(np.arctan2(y-r,x),-np.pi/2,0)
    c=np.hypot(x-r*np.cos(ang),y-r-r*np.sin(ang))
    return np.minimum(np.minimum(a,b),c)


def path(bias,radius,ramp):
    peak=1/radius
    total=np.pi/2/peak+ramp
    s=np.linspace(0,total,int(np.ceil(total/.003))+1)
    k=peak*np.minimum(1,np.minimum(s/ramp,(total-s)/ramp))
    h=cumulative_trapezoid(k,s,initial=0)
    scale=np.pi/2/h[-1]
    h*=scale
    x=cumulative_trapezoid(np.cos(h),s,initial=0)
    y=cumulative_trapezoid(np.sin(h),s,initial=0)
    start=R+bias-x[-1]
    x+=start
    y-=bias
    pre=np.linspace(-.55,start,100,endpoint=False)
    post=np.linspace(y[-1],y[-1]+.5,100)[1:]
    return (np.r_[pre,x,np.full_like(post,x[-1])],
            np.r_[np.full_like(pre,-bias),y,post],
            np.r_[np.zeros_like(pre),h,np.full_like(post,np.pi/2)],
            max(k)*scale,start,total)


def gap(p,r=R,w=W):
    x,y,h,*_=p
    co,si=np.cos(h),np.sin(h)
    g=[]
    # Cover body and narrower front protrusion with overlapping disks.
    for rear,front,half,n in [(-.04,.21,.075,10),(.21,.27,.025,3)]:
        slab=(front-rear)/n
        off=rear+(np.arange(n)+.5)*slab
        rad=math.hypot(slab/2,half)
        xx=x[:,None]+co[:,None]*off
        yy=y[:,None]+si[:,None]*off
        g.append(np.min(w/2-center_dist(xx,yy,r)-rad))
    return float(min(g))


def search():
    rows=[]
    for b in np.arange(0,.101,.005):
        for r in np.arange(.445,.551,.005):
            for ramp in [.03,.06,.09,.12,.15,.18]:
                p=path(b,r,ramp)
                if p[3]>1/RMIN+1e-6:
                    continue
                nominal=gap(p)
                stress=min(gap(p,r0,w) for r0 in [.36,.38,.40] for w in [.42,.45])
                rows.append((nominal,stress,b,r,ramp,p[4],p[5],p[3]))
    return rows


def sim(b,r,ramp,v,look,lag=.08,shift=0.,yaw_error=0.):
    """Oracle pose, constant true speed, illustrative first-order servo lag.
    No sonar supervisor, sensor delay, slip, or continuous swept certification.
    """
    X,Y,H,*_=path(b,r,ramp)
    pts=np.c_[X,Y]
    arc=np.r_[0,np.cumsum(np.hypot(np.diff(X),np.diff(Y)))]
    tree=cKDTree(pts)
    x,y,h=X[0],Y[0]+shift,H[0]+yaw_error
    delta=0.
    dt=.0327
    trace=[]
    last=0
    mx=0.
    for _ in range(400):
        _,idx=tree.query([x,y])
        last=max(last,idx)
        s=arc[last]+look
        if s>=arc[-1] and y>=Y[-1]-.1:
            break
        tx=np.interp(s,arc,X)
        ty=np.interp(s,arc,Y)
        dx,dy=tx-x,ty-y
        xx=dx*math.cos(h)+dy*math.sin(h)
        yy=-dx*math.sin(h)+dy*math.cos(h)
        target=np.clip(math.atan2(2*L*yy,xx*xx+yy*yy),-math.atan(L/RMIN),math.atan(L/RMIN))
        delta+=np.clip((target-delta)*min(1,dt/lag),-8*dt,8*dt)
        k=math.tan(delta)/L
        nh=h+v*k*dt
        if abs(k)<1e-9:
            x+=v*dt*math.cos(h)
            y+=v*dt*math.sin(h)
        else:
            x+=(math.sin(nh)-math.sin(h))/k
            y-=(math.cos(nh)-math.cos(h))/k
        h=nh
        trace.append((x,y,h))
        mx=max(mx,abs(delta))
    arr=np.asarray(trace).T
    return (gap(arr),min(gap(arr,r0,.42) for r0 in [.36,.38,.40]),
            len(trace)*dt,y>=Y[-1]-.1,mx)


def main():
    rows=search()
    print("candidates",len(rows),"nominal >=.02",sum(a[0]>=.02 for a in rows),
          "stress >=.02",sum(a[1]>=.02 for a in rows))
    print("columns: nominal_gap, stress_gap, bias, radius, ramp, start_x, turn_length, peak_curvature")
    print("best nominal",sorted(rows,reverse=True)[:5])
    print("best stress",sorted(rows,key=lambda a:a[1],reverse=True)[:5])
    for b,r,ramp in [(0,.485,.18),(.04,.46,.09),(.02,.48,.12)]:
        print("candidate",b,r,ramp)
        for v in [.35,.55,.8,1.1,1.45]:
            a=[sim(b,r,ramp,v,look,shift=sh,yaw_error=hd)
               for look in [.20,.30,.35]
               for sh,hd in [(0,0),(.02,.05),(-.02,-.05)]]
            print(v,[(look,round(min(z[0] for z in a[j*3:j*3+3])*100,1),
                      round(min(z[1] for z in a[j*3:j*3+3])*100,1),
                      all(z[3] for z in a[j*3:j*3+3]))
                     for j,look in enumerate([.20,.30,.35])])


if __name__=="__main__":
    main()
