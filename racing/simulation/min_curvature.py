"""Offline periodic spline minimax curvature search; scipy required only here.
Optimizes rear axle geometry, not a live controller or minimum lap time.
Sampled ideal corridor checks are not real-world safety certification.
"""
import argparse
from dataclasses import asdict
import json
import math

from racing.simulation.measured_track import Dimensions, length, samples, variants


def optimize(d, left_radius=.5475, right_radius=.465, knots=60, margin=.02,
             maxiter=150, reference_offsets=None):
    import numpy as np
    from scipy.interpolate import CubicSpline
    from scipy.optimize import minimize
    from scipy.spatial import cKDTree

    if not all(math.isfinite(v) and v>0 for v in (left_radius,right_radius,margin)):
        raise ValueError('positive finite radii and margin required')
    if not 24<=knots<=120 or maxiter<1:
        raise ValueError('invalid optimization budget')
    total=length(d)
    # Use the existing sampler within its supported step range.
    stride=max(1,math.ceil(total/(knots*.08)))
    nodes=np.array([p[:3] for p in samples(d,total/(knots*stride-.01))[::stride]])
    if len(nodes)!=knots:
        raise ValueError("unexpected centre sampling size")
    t=np.linspace(0,total,knots+1)
    base=nodes[:,:2]
    normal=np.column_stack((-np.sin(nodes[:,2]),np.cos(nodes[:,2])))
    eye=np.eye(knots)
    spline=CubicSpline(t,np.vstack((eye,eye[0])),bc_type='periodic')
    cloud=np.array([p[:2] for p in samples(d,.005)])
    tree=cKDTree(cloud)
    offsets=-.04+(np.arange(5)+.5)*.31/5
    disk_radius=math.hypot(.31/10,.075)
    bound=d.width/2-disk_radius

    def matrices(step):
        u=np.linspace(0,total,math.ceil(total/step),endpoint=False)
        b=[spline(u),spline(u,1),spline(u,2)]
        heading=np.array([p[2] for p in samples(d,step)])
        refdir=np.column_stack((np.cos(heading),np.sin(heading)))
        return [(a@base,a[:,:,None]*normal[None,:,:]) for a in b],refdir

    def evaluate(z,mat,jac=False,extra=0.):
        x=z[:-1];limit=z[-1]
        basis,refdir=mat
        (p,dp),(v,dv),(a,da)=[(b+np.einsum('ijk,j->ik',j,x),j) for b,j in basis]
        forward=np.einsum("ik,ik->i",v,refdir)
        speed=np.maximum(np.linalg.norm(v,axis=1),1e-9)
        cross=v[:,0]*a[:,1]-v[:,1]*a[:,0]
        k=cross/speed**3
        tangent=v/speed[:,None]
        disks=p[:,None,:]+offsets[None,:,None]*tangent[:,None,:]
        dist,idx=tree.query(disks)
        clearance=bound-dist
        cons=np.concatenate((limit-left_radius*k,limit+right_radius*k,
                             (clearance-margin-extra).ravel(),forward-.5))
        if not jac:
            return cons,k,clearance,p,forward
        ds=np.einsum('ik,ijk->ij',tangent,dv)
        dc=dv[:,:,0]*a[:,None,1]+v[:,None,0]*da[:,:,1]-dv[:,:,1]*a[:,None,0]-v[:,None,1]*da[:,:,0]
        dk=dc/speed[:,None]**3-3*k[:,None]*ds/speed[:,None]
        dtan=(dv-tangent[:,None,:]*ds[:,:,None])/speed[:,None,None]
        ddisk=dp[:,None,:,:]+offsets[None,:,None,None]*dtan[:,None,:,:]
        unit=(disks-cloud[idx])/np.maximum(dist[:,:,None],1e-9)
        dcg=-np.einsum('imk,imjk->imj',unit,ddisk).reshape(-1,knots)
        return np.column_stack((np.vstack((-left_radius*dk,right_radius*dk,dcg,
                                           np.einsum("ik,ijk->ij",refdir,dv))),
                                np.concatenate((np.ones(2*len(k)),np.zeros(clearance.size+len(k))))))

    coarse=matrices(.05)
    dense=matrices(.01)
    initial=np.r_[np.zeros(knots),2.]
    def objective(z):return z[-1]+.005*np.mean(z[:-1]**2)
    def gradient(z):return np.r_[.01*z[:-1]/knots,1.]
    result=minimize(objective,initial,jac=gradient,method='SLSQP',
                    bounds=[(-.18,.18)]*knots+[(0.,5.)],
                    constraints=[{'type':'ineq','fun':lambda z:evaluate(z,coarse,extra=.005)[0],
                                  'jac':lambda z:evaluate(z,coarse,jac=True)}],
                    options={'maxiter':maxiter,'ftol':1e-8})
    def metrics(z):
        _,k,gap,p,forward=evaluate(z,dense)
        ratio=max(0.,float(max(k))*left_radius,float(max(-k))*right_radius)
        return dict(max_left_curvature=float(max(k)),max_right_curvature=float(max(-k)),
                    steering_limit_ratio=ratio,sampled_clearance_m=float(gap.min()),
                    min_forward_progress=float(forward.min()),
                    length_m=float(np.linalg.norm(np.roll(p,-1,axis=0)-p,axis=1).sum()),
                    sampled_conditions_met=bool(ratio<=1 and gap.min()>=margin and forward.min()>=.5))
    report=dict(dimensions=asdict(d),left_radius_m=left_radius,right_radius_m=right_radius,
                knots=knots,margin_m=margin,solver_success=bool(result.success),solver_message=str(result.message),
                iterations=int(result.nit),baseline=metrics(initial),candidate=metrics(result.x),
                knot_offsets_m=result.x[:-1].tolist(),continuous_feasibility_verified=False)
    if reference_offsets is not None:
        if len(reference_offsets)!=knots or not all(math.isfinite(v) for v in reference_offsets):
            raise ValueError("invalid reference offsets")
        report["transferred_nominal"]=metrics(np.r_[reference_offsets,2.])
    return report


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--variants',type=int,default=0)
    ap.add_argument('--left-radius',type=float,default=.5475)
    ap.add_argument('--right-radius',type=float,default=.465)
    ap.add_argument('--knots',type=int,default=60)
    ap.add_argument('--margin',type=float,default=.02)
    ap.add_argument('--maxiter',type=int,default=150)
    args=ap.parse_args()
    if not 0<=args.variants<=30:ap.error('variants in [0,30]')
    d=Dimensions()
    reference=None
    for i,case in enumerate((d,)+variants(d,args.variants)):
        r=optimize(case,args.left_radius,args.right_radius,args.knots,margin=args.margin,
                   maxiter=args.maxiter,reference_offsets=reference)
        if i==0:reference=r["knot_offsets_m"]
        print(json.dumps(dict(case=i,**r),allow_nan=False),flush=True)

if __name__=='__main__':main()
