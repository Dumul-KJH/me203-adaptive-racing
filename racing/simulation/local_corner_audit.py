"""M1/M2 offline gate: finite hypotheses and sampled path/action feasibility.
Writes reproducible JSON/figures. No field authorization or online controller.
"""
import argparse,itertools,json,math,time
from pathlib import Path
import numpy as np
from racing.simulation.local_corner_geometry import (predict,grid,compatible,jacobian,observe_async,
    footprint_clearance,MOUNTS,L,LEFT_LIMIT,RIGHT_LIMIT)
from racing.simulation.local_corner_paths import curve,metrics,geometry_set,envelope_gap,common_actions,oracle_tracking
from racing.simulation.c2_feasibility import path,gap,sim


def bounds(states):
    return np.column_stack((states.min(axis=0),states.max(axis=0))).tolist() if len(states) else None


def timed(fn,n=5):
    times=[]
    for _ in range(n):
        t=time.perf_counter();fn();times.append((time.perf_counter()-t)*1000)
    return dict(median_ms=float(np.median(times)),max_ms=max(times),repeats=n,platform='PC; not Pi')


def build(out):
    out.mkdir(parents=True,exist_ok=True);start=time.perf_counter();states=grid()
    # Array is explicit finite support, not a calibrated posterior/confidence interval.
    approach=[];clouds={};competing_clouds={}
    for x in np.round(np.arange(-.8,.001,.05),3):
        truth=[x,0,0,.38,.45];obs=observe_async(truth)
        fits={}
        for direction,label in ((1,'left'),(-1,'right'),(0,'straight')):
            keep,n=compatible(states,obs,direction)
            subset=states[keep];fits[label]=dict(count=len(subset),bounds=bounds(subset),valid_echoes=n)
            if label=='left':clouds[float(x)]=subset
            competing_clouds[(float(x),direction)]=subset
        J,valid,sv=jacobian(truth)
        approach.append(dict(x_m=float(x),d_m=float(-x),observation=[None if not np.isfinite(v) else float(v) for v in obs],
            hypotheses=fits,sv_scaled=sv.tolist(),jacobian=[[None if not np.isfinite(v) else float(v) for v in row] for row in J],
            rank_scaled=int(sum(sv>1e-5)),unique_corner_direction=bool(fits['left']['count'] and not fits['right']['count'] and not fits['straight']['count'])))
    # Separate effect axes; every case retains all matches, never forces a point pose.
    uncertainty=[];x=-.2;truth=np.array([x,0,0,.38,.45]);obs=observe_async(truth)
    cases=[('synchronous',predict(truth)[0],0.,0.,(0,0,0),None),
           ('async_central',obs,0.,0.,(.064,.032,0),None),
           ('range15mm',obs,.015,0.,(.064,.032,0),None),
           ('beam5deg',obs,.015,5.,(.064,.032,0),None),
           ('front_timeout',obs,.015,5.,(.064,.032,0),1),
           ('front_outlier_10cm',obs+np.array([0,.10,0]),.015,5.,(.064,.032,0),None)]
    for name,ob,err,beam,ages,drop in cases:
        keep,n=compatible(states,ob,error_m=err,beam_deg=beam,ages=ages,drop_index=drop)
        uncertainty.append(dict(case=name,count=int(keep.sum()),bounds=bounds(states[keep]),valid_echoes=n))
    keep,n=compatible(states,obs,v_bound=2.175)
    uncertainty.append(dict(case='high_speed_age_bound_2.175',count=int(keep.sum()),bounds=bounds(states[keep]),valid_echoes=n))
    history=[]
    for speed in (.20,.317,.50):
        keep=np.ones(len(states),dtype=bool)
        for age in (0.,.0962,.1924):
            old=states.copy();old[:,0]-=speed*age
            old_truth=truth.copy();old_truth[0]-=.317*age
            matched,_=compatible(old,observe_async(old_truth))
            keep &= matched
        history.append(dict(assumed_speed_mps=speed,count=int(keep.sum()),bounds=bounds(states[keep]),
            caveat='3-capture straight-motion diagnostic; speed and zero steering assumed, not odometry.'))
    # ±state/body/geometry library, dense path sampling, no parameter fitting to race simulator.
    library=[];paths={}
    params=list(itertools.product((-.02,0.,.02,.04),(.445,.465,.485,.505,.525),(.09,.12,.18,.24)))
    for b,r,ramp in params:
        q=curve(b,r,ramp);m=metrics(q);key=f'b{b:+.2f}-r{r:.3f}-ramp{ramp:.2f}'
        library.append(dict(id=key,bias=b,radius=r,ramp=ramp,**m));paths[key]=q
    feasible=[a for a in library if a['steering_feasible'] and a['geometry_gap_m']>=.06
              and a['max_steer_per_m']*1.45<=6. and abs(a['initial_steer_rad'])<.001]
    best=max(feasible,key=lambda a:a['geometry_gap_m']) if feasible else None
    # Entry-state-specific library search (same join, measured start pose oracle).
    entries=[]
    for e,psi in itertools.product((-.04,0,.04),(-.06,0,.06)):
        candidates=[]
        for a in library:
            q=curve(a['bias'],a['radius'],a['ramp'],e,psi);m=metrics(q)
            if m['steering_feasible'] and m['geometry_gap_m']>=.06 and m['max_steer_per_m']*1.10<=6.:
                candidates.append(dict(id=a['id'],**m))
        chosen=max(candidates,key=lambda a:a['geometry_gap_m']) if candidates else None
        entries.append(dict(e_m=e,psi_rad=psi,feasible_count=len(candidates),best=chosen))
    # Physical sensitivity of existing robust zero-bias ramp, without feedback repair.
    base=curve();sensitivity=[]
    for dx,e,psi in itertools.product((-.03,0,.03),(-.02,0,.02),(-.03,0,.03)):
        hypotheses=np.array([[base[0,0]+dx,e,psi,r,w] for r,w in geometry_set()])
        g=envelope_gap(base,hypotheses,stride=1)
        sensitivity.append(dict(dx_m=dx,e_m=e,psi_rad=psi,minimum_gap_m=g,pass_006=g>=.06))
    # Feasible-action-first: shared bounded actions before exact pose is available.
    actions=[];common_paths=[]
    for x in (-.6,-.4,-.3,-.2,-.1):
        ss=clouds[round(x,2)]
        if not len(ss):continue
        actionsets=[]
        def union_actions(speed,lag):
            combined=None
            for direction in (1,-1,0):
                support=competing_clouds[(x,direction)]
                if not len(support):continue
                current=common_actions(support,speed=speed,lag=lag,direction=direction)
                if combined is None:combined=current
                else:
                    for left,right in zip(combined,current):
                        left['minimum_gap_m']=min(left['minimum_gap_m'],right['minimum_gap_m'])
                        left['feasible_006']=left['minimum_gap_m']>=.06
            return combined
        for speed,lag in ((.317,0.),(.317,.08),(.317,.15),(.63,.08),(1.1,.08)):
            a=union_actions(speed,lag)
            actionsets.append(dict(speed_mps=speed,lag_s=lag,actions=a))
        aligned=ss[(abs(ss[:,1])<=.020001)&(abs(ss[:,2])<=.030001)]
        prior_actions=common_actions(aligned) if len(aligned) else []
        actions.append(dict(x_m=x,hypothesis_count=len(ss),initial_minimum_gap_m=float(footprint_clearance(ss).min()),cases=actionsets,
            aligned_prior_count=len(aligned),aligned_prior_actions=prior_actions,
            direction_hypothesis_counts={str(d):len(competing_clouds[(x,d)]) for d in (1,-1,0)},
            aligned_prior_caveat='Left-only conditional diagnostic: extra e +/-2cm, heading +/-0.03rad and left direction prior NOT established by current observations.'))
        # Translate the full path schedule to candidate pose at current time.
        # Each candidate has the same body-frame curvature schedule; all matches are tested.
        passed=[];screen=[]
        for a in feasible:
            full=paths[a['id']]
            # Pose-first uses the midpoint of the compatible set; B tests that
            # body's local schedule against EVERY compatible pose/geometry.
            estimate=np.median(ss[:,:3],axis=0)
            j=int(np.argmin((full[0]-estimate[0])**2+(full[1]-estimate[1])**2))
            q=full[:,j:]
            if q.shape[1]<3:continue
            initial_k=(q[2,1]-q[2,0])/max(1e-9,np.hypot(q[0,1]-q[0,0],q[1,1]-q[1,0]))
            if abs(math.atan(L*initial_k))>.05:
                screen.append(-1.);continue # cannot instantaneously impose new curvature
            # A finite counterexample at ANY checkpoint suffices to reject this candidate.
            checkpoints=q[:,np.unique(np.linspace(0,q.shape[1]-1,9).astype(int))]
            g=envelope_gap(checkpoints,ss,stride=1)
            if g>=.06:
                dense=envelope_gap(q,ss,stride=1)
                if dense>=.06:passed.append(dict(id=a['id'],minimum_gap_m=dense))
            screen.append(g)
        common_paths.append(dict(x_m=x,tested_library_count=len(feasible),passed=passed,
            best_checkpoint_gap_m=max(screen) if screen else None,
            caveat='Finite library only; failure is not proof no conceivable robust path exists.'))
    oracle=[]
    for v in (.317,.55,.8,1.1,1.45):
        result=[oracle_tracking(v,lag=lag,shift=e,yaw_error=h)
            for lag in (.04,.08,.15) for e,h in ((0,0),(.02,.05),(-.02,-.05))]
        oracle.append(dict(speed_mps=v,worst_nominal_gap_m=min(a['nominal_gap_m'] for a in result),
            worst_geometry_gap_m=min(a['geometry_gap_m'] for a in result),complete_cases=int(sum(a['endpoint_reached'] for a in result)),cases=len(result),
            max_steer_rad=max(a['max_steer_rad'] for a in result),max_rate_rad_s=max(a['max_rate_rad_s'] for a in result),physical_test=False))
    # Pose perturbation feasibility box around the nominal ramp, all sampled corners.
    robust_boxes=[]
    for dx_limit,e_limit,h_limit in ((.005,.005,.005),(.01,.01,.01),(.02,.01,.02),(.03,.02,.03),(.05,.03,.05)):
        box=np.array([[base[0,0]+dx,e,h,r,w] for dx,e,h in itertools.product((-dx_limit,dx_limit),(-e_limit,e_limit),(-h_limit,h_limit)) for r,w in geometry_set()])
        g=envelope_gap(base,box,stride=1)
        best_robust=None
        for a in feasible:
            candidate=paths[a['id']];gg=envelope_gap(candidate,box,stride=1)
            if best_robust is None or gg>best_robust['minimum_gap_m']:best_robust=dict(id=a['id'],minimum_gap_m=gg,pass_006=gg>=.06)
        robust_boxes.append(dict(dx_limit_m=dx_limit,e_limit_m=e_limit,h_limit_rad=h_limit,minimum_gap_m=g,pass_006=g>=.06,best_library=best_robust,
            caveat='Finite corners of box tested; no continuous uncertainty proof.'))
    # D1 receives identical ideal approach observations; this is a diagnostic, not D1 physical truth.
    d1=diagnostic_d1()
    # Compare uncorrected vs individually captured synthetic observations.
    async_effect=[dict(speed_mps=v,steering_rad=delta,
        max_finite_range_change_m=float(np.nanmax(abs(observe_async(truth,v,delta)-predict(truth)[0]))))
        for v,delta in ((.317,0.),(1.1,0.),(1.45,0.),(.317,.3),(1.1,.3))]
    # Coverage stress: test exact truth support, not just existence of a plausible fit.
    rng=np.random.default_rng(23);coverage=[]
    for label,beam,outlier in (('central',0.,0.),('edge5',5.,0.),('outside_assumed_beam10',10.,0.),('front_outlier10cm',0.,.10)):
        total=covered=0
        for j in range(100):
            truth0=np.array([rng.uniform(-.65,-.05),rng.uniform(-.03,.03),rng.uniform(-.06,.06),.38,.45])
            ob=observe_async(truth0,speed=.317)
            if beam:ob=predict(truth0,beam_deg=(-beam if j%2 else beam))[0]
            if np.isfinite(ob[1]):ob[1]+=outlier
            keep,n=compatible(truth0[None,:],ob)
            if n>=2:total+=1;covered+=int(keep[0])
        coverage.append(dict(case=label,tested=total,exact_truth_retained=covered,seed=23,
            caveat='Illustrative central/beam/outlier generator; not field coverage calibration.'))
    # Beam/status perturbation fit residual illustration, not an estimator benchmark against real truth.
    from racing.simulation.local_corner_geometry import beam_bounds
    cached_lo,cached_hi=beam_bounds(states)
    def cached_lookup():
        ok=np.isfinite(obs);margin=.015+.60*np.array([.064,.032,0.])+1e-9
        return np.all(~ok[None,:]|((cached_lo-margin<=obs)&(obs<=cached_hi+margin)),axis=1)
    bench=dict(grid_count=len(states),cached_interval_lookup=timed(cached_lookup,20),prediction=timed(lambda:predict(states)),
        interval_lookup=timed(lambda:compatible(states,obs)),
        small_action_check=timed(lambda:common_actions(clouds[-.2][:64]),3),
        caveat='64-hypothesis check is latency diagnostic only, not full support safety test.')
    outside_metrics=metrics(curve(.04,.46,.09))
    initial_steering_actions=[]
    for delta in (-.10,.10,.30):
        initial_steering_actions.append(dict(initial_steer_rad=delta,actions=common_actions(clouds[-.4],initial_steer=delta),
            caveat='Left-corner support only; finite short horizon, not a matched full-corner path.'))
    center=path(0.,.38,.0001);center_metrics=metrics(np.array(center[:3]));center_metrics['required_steering_rad']=math.atan(.18/.38)
    report=dict(schema='local-corner-m012/1',offline_only=True,global_map=False,physical_test=False,
        assumptions=dict(range_error_m=.015,beam_half_angle_deg=5,geometry_radius_m=[.36,.38,.40],geometry_width_m=[.42,.45,.48],
            speed_bound_mps=.60,spatial_sample_m=.003,target_body_clearance_m=.06,steering_rate_rad_s=6.,
            footprint='body axle -0.04..0.21 x +/-0.075, protrusion 0.21..0.27 x +/-0.025'),
        coverage=coverage,approach=approach,uncertainty=uncertainty,history=history,async_effect=async_effect,library=library,feasible_library_count=len(feasible),best_library=best,
        entry_states=entries,sensitivity=sensitivity,robust_boxes=robust_boxes,common_actions=actions,common_paths=common_paths,
        centerline=center_metrics,outside_candidate=outside_metrics,initial_steering_actions=initial_steering_actions,existing_ramp=metrics(base),oracle=oracle,d1_approach=d1,benchmark=bench,
        total_pc_seconds=time.perf_counter()-start,
        gate='M0 offline reproduction PASS; M1 bounded-observation feasibility HOLD; M2 oracle geometry PASS / full-support path HOLD. No M3 integration.')
    (out/'m1-m2.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    np.savez_compressed(out/'observation-library.npz',states=states,lower=cached_lo,upper=cached_hi)
    np.savez_compressed(out/'hypotheses.npz',**{f'x{int(-x*100):03d}':ss for x,ss in clouds.items()})
    plots(out,report,clouds,paths)
    return report


def diagnostic_d1():
    from dataclasses import replace
    from racing.field.angled_race import AngledController,AngledCalibration
    from racing.field.angled_pace import SegmentFastPacePlan
    from racing.fusion.params import FusionParams
    from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
    rows=[];p=FusionParams();p.vehicle=replace(p.vehicle,max_steering_rad=LEFT_LIMIT)
    c=AngledController(p,AngledCalibration(early_turn_enabled=True,first_left_only=True,segment_fast_approach=True))
    latest={};now=10.;x=-1.;i=0
    while x<=.05:
        now+=.032;x+=.317*.032;j=i%3;i+=1
        v=predict([x,0,0,.38,.45])[0,j]
        latest[j]=RangeSample(now,RangeStatus.OK,float(v)) if np.isfinite(v) else RangeSample(now,RangeStatus.TIMEOUT)
        if len(latest)<3:continue
        cmd=c.step(SensorData(*(latest[j] for j in range(3))),TrackState(now),now)
        rows.append(dict(x_m=x,steering_rad=cmd.steering_rad,mode=c.debug.mode,turn_dir=c.debug.turn_dir))
    return rows


def plots(out,r,clouds,paths):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,ax=plt.subplots(2,3,figsize=(16,9),layout='constrained')
    a=ax[0,0];theta=np.linspace(-np.pi/2,0,200)
    for radius in (.38-.45/2,.38+.45/2):
        off=.38-radius
        a.plot([-.85,0],[off,off],'k-');a.plot(radius*np.cos(theta),.38+radius*np.sin(theta),'k-');a.plot([radius,radius],[.38,.95],'k-')
    for xx,color in ((-.4,'tab:blue'),(-.2,'tab:orange')):
        obs=predict([xx,0,0,.38,.45])[0]
        for (mx,my,yaw),v in zip(MOUNTS,obs):
            if np.isfinite(v):a.plot([xx+mx,xx+mx+v*np.cos(yaw)],[my,my+v*np.sin(yaw)],color=color)
    for key,color in ((r['best_library']['id'],'tab:green'),('b+0.00-r0.485-ramp0.18','tab:red')):
        q=paths[key];a.plot(q[0],q[1],color=color,label=key)
    a.set(aspect='equal',title='Local walls, +/-60 deg rays, ramp paths',xlabel='rear axle x [m]',ylabel='y [m]');a.legend(fontsize=7)
    a=ax[0,1];xs=np.array([v['x_m'] for v in r['approach']]);obs=np.array([[np.nan if z is None else z for z in v['observation']] for v in r['approach']])
    for j,name in enumerate(('left','front','right')):a.plot(xs,obs[:,j],'.-',label=name)
    a.axvline(path(0,.485,.18)[4],color='r',ls='--',label='ramp turn-in');a.set(title='Asynchronous model returns',xlabel='x [m]',ylabel='range [m]');a.legend()
    a=ax[0,2]
    for j in range(3):a.semilogy(xs,[max(v['sv_scaled'][j],1e-12) if len(v['sv_scaled'])>j else np.nan for v in r['approach']],'.-',label=f'sigma {j+1}')
    a.axvline(path(0,.485,.18)[4],color='r',ls='--');a.set(title='Scaled Jacobian singular values',xlabel='x [m]');a.legend()
    a=ax[1,0];ss=clouds[-.2];sc=a.scatter(ss[:,0],ss[:,1],c=ss[:,2],s=3,cmap='coolwarm',alpha=.5)
    a.plot(-.2,0,'k*',ms=12);a.set(title='All matching poses at x=-0.20 m',xlabel='candidate x [m]',ylabel='candidate y [m]');fig.colorbar(sc,ax=a,label='heading [rad]')
    a=ax[1,1]
    for e,psi in ((-.04,0),(0,0),(.04,.06)):
        row=next(v for v in r['entry_states'] if v['e_m']==e and v['psi_rad']==psi)
        if row['best']:
            entry=next(z for z in r['library'] if z['id']==row['best']['id']);q=curve(entry['bias'],entry['radius'],entry['ramp'],e,psi)
            a.plot(q[0],q[1],label=f'e={e}, psi={psi}')
    a.set(aspect='equal',title='Oracle entry-specific local paths',xlabel='x [m]',ylabel='y [m]');a.legend(fontsize=8)
    a=ax[1,2];q=curve();s=np.r_[0,np.cumsum(np.hypot(np.diff(q[0]),np.diff(q[1])))];delta=np.arctan(.18*np.gradient(q[2],s));a.plot(s,delta,label='ramp steering')
    a.axhline(LEFT_LIMIT,color='r',ls='--',label='left limit');a.axhline(math.atan(.18/.38),color='k',ls=':',label='R.38 centerline requirement');a.set(title='Steering vs distance',xlabel='path s [m]',ylabel='steering [rad]');a.legend()
    fig.suptitle('M1/M2 OFFLINE GEOMETRY — no physical completion or safety claim');fig.savefig(out/'overview.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(16,5),layout='constrained')
    a=axes[0]
    for label in ('left','right','straight'):a.plot(xs,[v['hypotheses'][label]['count'] for v in r['approach']],label=label)
    a.set(title='Competing observation-compatible sets',xlabel='x [m]',ylabel='finite candidates');a.legend()
    a=axes[1]
    for idx,target in enumerate((-.10,0,.10,.20,.30,LEFT_LIMIT)):
        a.plot([v['x_m'] for v in r['common_actions']],[v['cases'][1]['actions'][idx]['minimum_gap_m'] for v in r['common_actions']],'.-',label=f'{target:.2f} rad')
    a.axhline(.06,color='k',ls='--');a.set(title='Common action: all left/right/straight matches, 0.18m',xlabel='observed x [m]',ylabel='worst sampled body gap [m]');a.legend(fontsize=7)
    a=axes[2];dx=[v['dx_m'] for v in r['sensitivity']];ee=[v['e_m'] for v in r['sensitivity']];g=[v['minimum_gap_m'] for v in r['sensitivity']]
    im=a.scatter(dx,ee,c=g,s=100,vmin=.02,vmax=.10,cmap='RdYlGn');a.set(title='Ramp open-loop pose sensitivity\nmultiple headings overlap',xlabel='longitudinal error [m]',ylabel='lateral error [m]');fig.colorbar(im,ax=a,label='minimum gap [m]')
    fig.savefig(out/'uncertainty-actions.png',dpi=160);plt.close(fig)
    fig,a=plt.subplots(figsize=(9,4),layout='constrained')
    xx=np.array([v['x_m'] for v in r['d1_approach']]);steer=[v['steering_rad'] for v in r['d1_approach']]
    a.plot(xx,steer,label='D1 nominal synthetic approach (not resulting trajectory)')
    a.axvline(path(0,.485,.18)[4],color='r',ls='--',label='ramp curvature starts')
    a.axhline(LEFT_LIMIT,color='k',ls=':');a.set(title='Turn-in timing diagnostic: vehicle forced on incoming tangent',xlabel='rear axle x [m]',ylabel='command steering [rad]');a.legend(fontsize=8)
    fig.savefig(out/'turn-in-comparison.png',dpi=160);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    aa=axes[0]
    for h in sorted(set(v['psi_rad'] for v in r['entry_states'])):
        values=[v for v in r['entry_states'] if v['psi_rad']==h]
        aa.plot([v['e_m'] for v in values],[v['feasible_count'] for v in values],'.-',label=f'heading {h:+.2f} rad')
    aa.set(title='Oracle entry-state library feasibility',xlabel='entry y [m]',ylabel='candidates retaining 6cm');aa.legend(fontsize=8)
    aa=axes[1];values=r['robust_boxes']
    aa.plot([v['dx_limit_m'] for v in values],[v['minimum_gap_m'] for v in values],'.-',label='existing ramp')
    aa.plot([v['dx_limit_m'] for v in values],[v['best_library']['minimum_gap_m'] for v in values],'.-',label='best common library path')
    aa.axhline(.06,color='k',ls='--');aa.set(title='Finite uncertainty boxes (e,heading also vary)',xlabel='longitudinal half-width [m]',ylabel='worst sampled gap [m]');aa.legend(fontsize=8)
    fig.savefig(out/'feasible-regions.png',dpi=160);plt.close(fig)
    fig,a=plt.subplots(figsize=(7,7),layout='constrained');q=curve();a.plot(q[0],q[1],'b',label='rear axle path')
    for j in np.linspace(0,q.shape[1]-1,22).astype(int):
        x,y,h=q[:,j];poly=np.array([[-.04,-.075],[.21,-.075],[.21,.075],[-.04,.075],[-.04,-.075]])
        rot=np.array([[np.cos(h),-np.sin(h)],[np.sin(h),np.cos(h)]]);world=poly@rot.T+[x,y]
        a.plot(world[:,0],world[:,1],color='tab:orange',alpha=.45)
        poly=np.array([[.21,-.025],[.27,-.025],[.27,.025],[.21,.025],[.21,-.025]]);world=poly@rot.T+[x,y];a.plot(world[:,0],world[:,1],color='tab:orange',alpha=.45)
    for rr in (.155,.605):
        a.plot([-.85,0],[.38-rr]*2,'k');a.plot(rr*np.cos(theta),.38+rr*np.sin(theta),'k');a.plot([rr]*2,[.38,1.1],'k')
    a.set(aspect='equal',title='Nominal body swept samples: ramp R=.485, .18m',xlabel='x [m]',ylabel='y [m]');a.legend();fig.savefig(out/'swept-footprint.png',dpi=160);plt.close(fig)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=Path('artifacts/m012'));a=ap.parse_args()
    r=build(a.out);print(json.dumps(dict(feasible_library_count=r['feasible_library_count'],total_pc_seconds=r['total_pc_seconds'],gate=r['gate']),indent=2))
