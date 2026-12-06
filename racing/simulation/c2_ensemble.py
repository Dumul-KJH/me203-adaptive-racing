"""Offline sampled multi-hypothesis steering. No live authority."""
import math
import numpy as np


def select(particles, weights, now, stamp, prior_duty, prior_steer, commands,
           speed, reference, arc, max_steer, look=.30):
    if not (0<=now-stamp<=.25 and speed>0 and np.isfinite(particles).all()
            and np.isfinite(weights).all() and (weights>=0).all() and weights.sum()>0):
        return 0.,0.,'invalid_ensemble'
    idx=np.minimum(np.searchsorted(np.cumsum(weights/weights.sum()),
                  (np.arange(32)+.5)/32),len(weights)-1)
    x,y,h,scale,r,w=particles[idx,:6].T
    def advance(x,y,h,ds,steer):
        dh=ds*np.tan(steer)/.18
        return x+ds*np.cos(h+dh/2),y+ds*np.sin(h+dh/2),h+dh
    prev=stamp; duty,steer=prior_duty,prior_steer
    for ct,cd,cs in commands:
        if not prev<ct<=now:continue
        x,y,h=advance(x,y,h,.011*duty*scale*(ct-prev),steer)
        prev,duty,steer=ct,cd,cs
    x,y,h=advance(x,y,h,.011*duty*scale*(now-prev),steer)
    nearest=np.argmin((reference[None,:,0]-x[:,None])**2+(reference[None,:,1]-y[:,None])**2,axis=1)
    s=arc[nearest]+look
    dx=np.interp(s,arc,reference[:,0])-x
    dy=np.interp(s,arc,reference[:,1])-y
    target=np.clip(np.arctan2(.36*(-np.sin(h)*dx+np.cos(h)*dy),dx*dx+dy*dy),-max_steer,max_steer)
    candidates=np.unique(np.clip(np.r_[np.linspace(-max_steer,max_steer,9),np.quantile(target,[.1,.5,.9]),steer],-max_steer,max_steer))
    offsets=[]; radii=[]
    for rear,front,half,n in ((-.04,.21,.075,10),(.21,.27,.025,3)):
        slab=(front-rear)/n
        offsets.extend(rear+(np.arange(n)+.5)*slab)
        radii.extend([math.hypot(slab/2,half)]*n)
    off=np.asarray(offsets)[None,None,:]; rad=np.asarray(radii)[None,None,:]
    def clearance(xx,yy,hh):
        a=xx[:,:,None]+np.cos(hh)[:,:,None]*off
        b=yy[:,:,None]+np.sin(hh)[:,:,None]*off
        rr=r[None,:,None]; ww=w[None,:,None]
        ang=np.clip(np.arctan2(b-rr,a),-math.pi/2,0.)
        dist=np.minimum(np.minimum(np.hypot(np.maximum(a,0),b),np.hypot(a-rr,np.minimum(b-rr,0))),np.hypot(a-rr*np.cos(ang),b-rr-rr*np.sin(ang)))
        return np.min(ww/2-dist-rad,axis=2)
    # Worst sampled margin, not a certificate; true pose may be missing.
    for fraction in (1.,.70,.45):
        v=speed*fraction
        if v/.011<25:continue
        xx=np.broadcast_to(x,(len(candidates),len(x))).copy(); yy=np.broadcast_to(y,xx.shape).copy(); hh=np.broadcast_to(h,xx.shape).copy()
        wheel=np.full_like(xx,steer); velocity=np.broadcast_to(.011*duty*scale,xx.shape).copy()
        g=clearance(xx,yy,hh)
        for _ in range(5):
            wheel+=np.clip((candidates[:,None]-wheel)*(.064/.15),-.512,.512)
            vn=velocity+np.clip(v*scale[None,:]-velocity,-.0768,.0768)
            xx,yy,hh=advance(xx,yy,hh,.032*(velocity+vn),wheel)
            velocity=vn
            g=np.minimum(g,clearance(xx,yy,hh))
        worst=np.min(g,axis=1)
        feasible=worst>=.02
        if feasible.any():
            loss=np.mean((candidates[:,None]-target[None,:])**2,axis=1)+.08*(candidates-steer)**2-.15*np.clip(worst,0,.12)
            best=int(np.argmin(np.where(feasible,loss,np.inf)))
            return v/.011,float(candidates[best]),'ensemble_path' if fraction==1 else 'ensemble_slow'
    return 0.,float(np.median(target)),'ensemble_margin_hold'
