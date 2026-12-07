"""Offline signed-clearance diagnostics. Never imported by field controllers.
Reuses local wall geometry/path/ultrasound models. Sensor controllers here are
experimental offline comparators, NOT M3 integration or validated estimators.
"""
import argparse,itertools,json,math,time
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
from scipy.spatial import cKDTree
from racing.simulation.local_corner_paths import curve,metrics,common_actions,geometry_set,envelope_gap
from racing.simulation.local_corner_geometry import predict,footprint_clearance,L,LEFT_LIMIT,RIGHT_LIMIT
from racing.simulation.c2_feasibility import center_dist

SPEEDS=(.317,.5,.8,1.1,1.45)
THRESHOLDS=(.06,.05,.04,.03,.02,.01,0.)

def perimeter(step=.003):
    points=[]
    for a,b,w in ((-.04,.21,.075),(.21,.27,.025)):
        xx=np.linspace(a,b,math.ceil((b-a)/step)+1);yy=np.linspace(-w,w,math.ceil(2*w/step)+1)
        points.extend([(x,y) for x in xx for y in (-w,w)])
        points.extend([(x,y) for x in (a,b) for y in yy])
    return np.unique(points,axis=0)
BODY=perimeter()

def signed_gap(states):
    """Sample actual rectangular body/protrusion boundaries, not disk cover.
    ~3mm body sampling; signed distance of closest sample to local walls.
    Negative confirms sampled body intrusion; positive is sampled estimate,
    not continuous certification. Dense 0.5mm validation supplied separately.
    """
    s=np.atleast_2d(states);x,y,h,r,w=s.T;co=np.cos(h)[:,None];si=np.sin(h)[:,None]
    xx=x[:,None]+co*BODY[:,0]-si*BODY[:,1];yy=y[:,None]+si*BODY[:,0]+co*BODY[:,1]
    g=w[:,None]/2-center_dist(xx,yy,r[:,None]);idx=np.argmin(g,axis=1)
    return g[np.arange(len(s)),idx]

def pp(p,q,tree,arc):
    _,idx=tree.query(p[:2]);s=arc[int(idx)]+.30
    dx=np.interp(s,arc,q[0])-p[0];dy=np.interp(s,arc,q[1])-p[1]
    return float(np.clip(math.atan2(2*L*(-dx*math.sin(p[2])+dy*math.cos(p[2])),dx*dx+dy*dy),-RIGHT_LIMIT,LEFT_LIMIT))

def advance(s,v,delta,dt):
    s=s.copy();dh=v*math.tan(delta)/L*dt
    s[...,0]+=v*dt*np.cos(s[...,2]+dh/2);s[...,1]+=v*dt*np.sin(s[...,2]+dh/2);s[...,2]+=dh
    return s

def ensemble():
    return np.array([[x,e,h,.38,.45] for x,e,h in itertools.product((-.70,-.55,-.40),(-.03,0,.03),(-.06,0,.06))])

def simulate(speed,scenario,case,controller,path_spec=None):
    rng=np.random.default_rng(100+case);q=curve(*(path_spec or (0.,.485,.18)));arc=np.r_[0,np.cumsum(np.hypot(np.diff(q[0]),np.diff(q[1])))];tree=cKDTree(q[:2].T)
    geometry=scenario in ('geometry_oracle','all_uncertainty')
    r,w=(geometry_set()[case%9] if scenario=='geometry_oracle' else ((.36,.42),(.38,.45),(.40,.48))[case//9]) if geometry else (.38,.45)
    lag=(.04,.08,.15)[(case//3)%3 if scenario=='all_uncertainty' else case] if scenario in ('steering_delay','sensor_delay_noise','all_uncertainty') else 0.
    noisy=scenario in ('sensor_delay_noise','all_uncertainty');scale=(.85,1.,1.15)[case%3] if scenario=='all_uncertainty' else 1.
    shift=(-.02,0,.02)[case%3] if scenario=='all_uncertainty' else 0.
    yaw=(-.05,0,.05)[case%3] if scenario=='all_uncertainty' else 0.
    true=np.array([-.55,shift,yaw,r,w]);belief=ensemble();delta=0.;dt=.032;v=0.;model_v=0.;status='timeout';samples=[];obs=np.full(3,np.nan);stamps=np.full(3,-1.)
    history=[true.copy()];old_error=derivative=0.;last_error_time=0.;fit_resets=0;support_count=[];peak=variation=0.;previous=0.;stop_reason=''
    sup=None
    if controller=='d1':
        from dataclasses import replace
        from racing.field.angled_race import AngledController,AngledCalibration,AngledSupervisorParams
        from racing.field.angled_pace import SegmentFastPacePlan,PacedSupervisor
        from racing.fusion.params import FusionParams
        p=FusionParams();p.vehicle=replace(p.vehicle,max_steering_rad=LEFT_LIMIT)
        duty=np.interp(speed,[.317,1.10,1.45],[30,80,100]);duty=max(30.,min(100.,duty))
        plan=SegmentFastPacePlan(straight_pct=duty,corner_pct=min(80.,duty),age_prediction=1,early_turn_enabled=1)
        c=AngledCalibration(early_turn_enabled=True,first_left_only=True,segment_fast_approach=True,segment_s_exit=True,straight_right_offset_m=.015)
        sup=PacedSupervisor(AngledController(p,c),AngledSupervisorParams(front_stop_m=.17,v_max_mps=.6,front_reliable_range_m=1.,side_contact_m=.05),plan)
    # Current triplet at the stationary start. Sequential updates afterwards.
    obs=predict(true)[0];stamps[:]=0.
    for i in range(math.ceil(12/speed/dt)):
        t=(i+1)*dt;j=i%3
        capture_index=max(0,len(history)-1-(1 if noisy else 0));capture=history[capture_index]
        beam=rng.uniform(-5,5) if noisy else 0.
        value=predict(capture,beam_deg=beam)[0,j]
        if noisy and (not np.isfinite(value) or rng.random()<.05):value=np.nan
        elif noisy:value+=rng.normal(0,.015)
        obs[j]=value;stamps[j]=t-(.032 if noisy else 0.)
        target_speed=speed;goal=0.
        if controller in ('pose_first','action_first'):
            # Local bounded hypotheses propagate nominal speed, not plant truth.
            belief=advance(belief,model_v,delta,dt)
            pred=predict(belief)[:,j]
            if np.isfinite(value):
                error=abs(pred-value);keep=np.isfinite(error)&(error<(.05 if noisy else .02))
                if keep.any():belief=belief[keep]
                else:fit_resets+=1 # retain uncertain prior; do not invent a new point pose
            support_count.append(len(belief));estimate=np.median(belief,axis=0)
            goal=pp(estimate,q,tree,arc)
            if controller=='action_first':
                # Receding short horizon; 0cm model criterion, independent of 6cm reporting.
                options=np.unique(np.clip([goal-.10,goal,goal+.10,0.],-RIGHT_LIMIT,LEFT_LIMIT));choices=[]
                for target in options:
                    predstate=belief.copy();st=delta;worst=float(footprint_clearance(predstate).min())
                    for _ in range(4):
                        st+=float(np.clip((target-st)*min(1.,.04/max(lag,.001)),-.24,.24));predstate=advance(predstate,max(model_v,.15),st,.04)
                        worst=min(worst,float(footprint_clearance(predstate).min()))
                    choices.append((worst,float(target)))
                valid=[x for x in choices if x[0]>=0.]
                if valid:goal=min(valid,key=lambda x:abs(x[1]-goal))[1]
                else:target_speed=0.;goal=max(choices)[1];stop_reason='no_nonintruding_common_action'
        elif controller=='oracle':goal=pp(true,q,tree,arc)
        elif controller=='pid':
            # Plain sonar PD diagnostic: projected +/-60deg side rays, left opening
            # with right wall -> left turn. No corner map, no oracle pose input.
            l,f,rr=obs
            if np.isfinite(rr) and (not np.isfinite(l) or l>.30):error=.20-.866*rr
            elif np.isfinite(l) and (not np.isfinite(rr) or rr>.30):error=.866*l-.20
            elif np.isfinite(l) and np.isfinite(rr):error=.5*.866*(l-rr)
            else:error=old_error
            if t-last_error_time>=.09:
                derivative=.5*derivative+.5*(error-old_error)/max(.09,t-last_error_time);old_error=error;last_error_time=t
            goal=float(np.clip(3.*error+.15*derivative,-RIGHT_LIMIT,LEFT_LIMIT))
        else:
            from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
            from racing.field.supervisor import SupervisorStop
            z=SensorData(*(RangeSample(10+stamps[k],RangeStatus.OK,float(obs[k])) if np.isfinite(obs[k]) else RangeSample(10+stamps[k],RangeStatus.TIMEOUT) for k in range(3)))
            try:cmd=sup.step(z,TrackState(10+t),10+t)
            except SupervisorStop as exc:status='supervisor_stop';stop_reason=exc.reason;break
            goal=cmd.steering_rad;target_speed=float(np.interp(cmd.motor_pwm*100,[25,30,80,100],[.26,.317,1.1,1.45]));target_speed=min(speed,target_speed)
        old=delta;delta+=float(np.clip((goal-delta)*min(1.,dt/max(lag,.001)),-6*dt,6*dt));peak=max(peak,abs(delta));variation+=abs(delta-old)
        model_v+=float(np.clip(target_speed-model_v,-3*dt,2*dt));v+=float(np.clip(target_speed*scale-v,-3*dt,2*dt));true=advance(true,v,delta,dt);history.append(true.copy())
        clearance=float(signed_gap(true)[0]);samples.append([t,*true,clearance,delta,v])
        if clearance<0:status='model_intrusion';break
        if true[1]>=.95 and abs(true[0]-.38)<.15 and abs(true[2]-math.pi/2)<.30:status='complete';break
        if target_speed==0. and v<.01:status='stopped';break
        if len(samples)>2000:break
    a=np.array(samples);idx=int(np.argmin(a[:,6])) if len(a) else 0
    return dict(path_spec=path_spec or [0.,.485,.18],speed_mps=speed,scenario=scenario,case=case,controller=controller,status=status,reason=stop_reason,
        minimum_cm=float(a[:,6].min()*100) if len(a) else float(signed_gap(true)[0]*100),
        temporal_p5_cm=float(np.percentile(a[:,6],5)*100) if len(a) else None,
        temporal_median_cm=float(np.median(a[:,6])*100) if len(a) else None,
        elapsed_s=float(a[-1,0]) if len(a) else t,min_location=a[idx,1:4].tolist() if len(a) else true[:3].tolist(),
        mean_speed_mps=float(a[:,8].mean()) if len(a) else 0.,peak_speed_mps=float(a[:,8].max()) if len(a) else 0.,peak_steer_rad=peak,steering_total_variation_rad=variation,fit_mismatch_count=fit_resets,
        final_support_count=len(belief),geometry=[r,w],lag_s=lag,scale=scale,physical_test=False)

def summarize(rows):
    out=[]
    for key in sorted(set((r['scenario'],r['controller'],r['speed_mps']) for r in rows)):
        rr=[r for r in rows if (r['scenario'],r['controller'],r['speed_mps'])==key];g=[r['minimum_cm'] for r in rr];worst=min(rr,key=lambda x:x['minimum_cm']);done=[r['elapsed_s'] for r in rr if r['status']=='complete']
        out.append(dict(scenario=key[0],controller=key[1],speed_mps=key[2],cases=len(rr),minimum_cm=min(g),run_minimum_p5_cm=float(np.percentile(g,5)),run_minimum_median_cm=float(np.median(g)),
            temporal_p5_median_cm=float(np.median([r['temporal_p5_cm'] for r in rr if r['temporal_p5_cm'] is not None])),
            temporal_clearance_median_cm=float(np.median([r['temporal_median_cm'] for r in rr if r['temporal_median_cm'] is not None])),
            intrusion_fraction=sum(r['minimum_cm']<0 for r in rr)/len(rr),complete_fraction=len(done)/len(rr),
            complete_time_median_s=float(np.median(done)) if done else None,worst_location=worst['min_location'],max_steer_rad=max(r['peak_steer_rad'] for r in rr)))
    return out

def export_derived(out):
    import csv
    rows=json.loads((out/'runs.json').read_text());summary=summarize(rows)
    with (out/'summary.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(summary[0]));writer.writeheader();writer.writerows(summary)
    static=json.loads((out/'static.json').read_text());runs=json.loads((out/'library-runs.json').read_text());front=[]
    for v in SPEEDS:
        objects=[]
        for a in static['library']:
            rr=[r for r in runs if r['speed_mps']==v and r['path_id']==a['id']]
            if not all(r['status']=='complete' for r in rr):continue
            objects.append(dict(path_id=a['id'],speed_mps=v,worst_clearance_cm=min(r['minimum_cm'] for r in rr),worst_time_s=max(r['elapsed_s'] for r in rr),max_curvature=a['max_curvature'],peak_steer_rad=max(r['peak_steer_rad'] for r in rr),steering_variation_rad=max(r['steering_total_variation_rad'] for r in rr),pose_geometry_disk_lower_bound_cm=a['pose_geometry_disk_lower_bound_cm']))
        def cost(a):return np.array([-a['worst_clearance_cm'],a['worst_time_s'],a['max_curvature'],a['peak_steer_rad'],a['steering_variation_rad'],-a['pose_geometry_disk_lower_bound_cm']])
        front.extend(a for a in objects if not any(np.all(cost(b)<=cost(a)) and np.any(cost(b)<cost(a)) for b in objects))
    (out/'pareto-dynamic.json').write_text(json.dumps(front,indent=2))


def main(out,reuse_library=False):
    out.mkdir(parents=True,exist_ok=True);base=Path('artifacts/m012');r=json.loads((base/'m1-m2.json').read_text())
    library=[]
    for row in r['library']:
        q=curve(row['bias'],row['radius'],row['ramp']);nom=signed_gap(np.c_[q.T,np.full(q.shape[1],.38),np.full(q.shape[1],.45)])
        stress=min(float(signed_gap(np.c_[q.T,np.full(q.shape[1],rad),np.full(q.shape[1],w)]).min()) for rad,w in geometry_set())
                
        ss=np.array([[-.55+dx,e,h,rad,w] for dx,e,h in itertools.product((-.01,.01),(-.01,.01),(-.01,.01)) for rad,w in geometry_set()])
        robustness=envelope_gap(q,ss,stride=10)*100
        ds=np.r_[0,np.cumsum(np.hypot(np.diff(q[0]),np.diff(q[1])))];st=np.arctan(L*np.gradient(q[2],ds))
        library.append(dict(**row,signed_nominal_cm=float(nom.min()*100),signed_geometry_cm=stress*100,
            steering_variation_rad=float(abs(np.diff(st)).sum()),pose_geometry_disk_lower_bound_cm=robustness))
    thresholds=[]
    for threshold in THRESHOLDS:
        thresholds.append(dict(threshold_cm=threshold*100,geometry_path_count=sum(a['steering_feasible'] and a['signed_geometry_cm']>=100*threshold for a in library),
            nominal_path_count=sum(a['steering_feasible'] and a['signed_nominal_cm']>=100*threshold for a in library),
            entry_states_with_path=sum(any(x['steering_feasible'] and metrics(curve(x['bias'],x['radius'],x['ramp'],e,psi))['geometry_gap_m']>=threshold for x in r['library']) for e,psi in itertools.product((-.04,0,.04),(-.06,0,.06)))))
    pareto=[]
    for a in library:
        a['nominal_time_05_s']=a['length_m']/.5
        if not a['steering_feasible']:continue
        def cost(x):return np.array([x['length_m'],x['max_curvature'],x['max_left_rad'],x['steering_variation_rad'],-x['signed_geometry_cm'],-x['pose_geometry_disk_lower_bound_cm']])
        if not any(b['steering_feasible'] and np.all(cost(b)<=cost(a)) and np.any(cost(b)<cost(a)) for b in library):pareto.append(a)
    from racing.simulation.local_corner_geometry import grid,compatible
    support=grid();ob=np.array([np.nan if v is None else v for v in next(a for a in r['approach'] if a['x_m']==-.2)['observation']])
    action_detail=[]
    for target in (-.1,0.,.1,.2,.3,LEFT_LIMIT):
        worst=np.inf
        for direction in (1,-1):
            keep,_=compatible(support,ob,direction=direction);ss=support[keep].copy();steer=0.
            def localgap(q):
                q=q.copy();q[:,1:3]*=direction;return float(signed_gap(q).min())
            worst=min(worst,localgap(ss))
            for _ in range(18):
                dt=.01/.317;steer+=float(np.clip((target-steer)*min(1,dt/.08),-6*dt,6*dt));ss=advance(ss,.317,steer,dt)
                worst=min(worst,localgap(ss))
        action_detail.append(dict(target_rad=target,worst_signed_cm=100*worst))
    (out/'actions-signed.json').write_text(json.dumps(action_detail,indent=2))
    action=next(a for a in r['common_actions'] if a['x_m']==-.2)
    (out/'static.json').write_text(json.dumps(dict(library=library,thresholds=thresholds,pareto=pareto,actions_at_minus20=action,definition='signed body perimeter sample vs local wall; prior disk bounds retained separately'),indent=2))
    scenarios=('nominal_oracle','geometry_oracle','steering_delay','pose_first','action_first','sensor_delay_noise','all_uncertainty')
    rows=[]
    for scenario in scenarios:
        controllers=('oracle','pid','d1') if scenario in scenarios[:3] else ('oracle','pose_first','action_first','pid','d1')
        for speed,case,controller in itertools.product(SPEEDS,range(27 if scenario=='all_uncertainty' else 9 if scenario=='geometry_oracle' else 3),controllers):
            rows.append(simulate(speed,scenario,case,controller))
        (out/'runs.json').write_text(json.dumps(rows,indent=2));print(scenario,flush=True)
    (out/'summary.json').write_text(json.dumps(summarize(rows),indent=2))
    path_runs=[]
    if reuse_library and (out/'library-runs.json').exists():
        prior=json.loads((out/'library-runs.json').read_text())
        if len(prior)==3600:path_runs=prior
    for a in ([] if path_runs else library):
        for speed in SPEEDS:
            for case in range(9):
                run=simulate(speed,'geometry_oracle',case,'oracle',[a['bias'],a['radius'],a['ramp']])
                run['path_id']=a['id'];path_runs.append(run)
    (out/'library-runs.json').write_text(json.dumps(path_runs,indent=2))
    by_threshold=[]
    for speed in SPEEDS:
        group=[a for a in path_runs if a['speed_mps']==speed]
        for threshold in THRESHOLDS:
            passed=[]
            for path_id in {a['path_id'] for a in group}:
                cases=[a for a in group if a['path_id']==path_id]
                if all(a['status']=='complete' and a['minimum_cm']>=100*threshold for a in cases):passed.append(path_id)
            by_threshold.append(dict(speed_mps=speed,threshold_cm=100*threshold,completed_all9_path_count=len(passed),path_ids=passed))
    (out/'dynamic-thresholds.json').write_text(json.dumps(by_threshold,indent=2))
    export_derived(out)
    plots(out,rows,library)

def plots(out,rows,library):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(1,2,figsize=(13,5),layout='constrained')
    for scenario,controller in (('nominal_oracle','oracle'),('steering_delay','oracle'),('all_uncertainty','pose_first'),('all_uncertainty','action_first'),('all_uncertainty','pid'),('all_uncertainty','d1')):
        rr=[x for x in summarize(rows) if x['scenario']==scenario and x['controller']==controller];ax[0].plot([x['speed_mps'] for x in rr],[x['minimum_cm'] for x in rr],'.-',label=f'{scenario}/{controller}')
    ax[0].axhline(0,color='k');ax[0].axhline(6,color='k',ls=':');ax[0].set(xlabel='target speed [m/s]',ylabel='worst signed gap [cm]',title='Closed-loop; negative = sampled body intrusion');ax[0].legend(fontsize=7)
    sc=ax[1].scatter([a['length_m']/.5 for a in library],[a['signed_geometry_cm'] for a in library],c=[a['max_left_rad'] for a in library],cmap='viridis');ax[1].axhline(0,color='k');ax[1].set(xlabel='constant .5m/s path time [s]',ylabel='geometry worst path gap [cm]',title='Static geometry candidates, including <6cm');fig.colorbar(sc,ax=ax[1],label='planned max left steer [rad]')
    fig.savefig(out/'tradeoff.png',dpi=160);plt.close(fig)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=Path('artifacts/clearance'));ap.add_argument('--reuse-library',action='store_true',help='explicit reuse only when plant/path inputs are unchanged');args=ap.parse_args();main(args.out,args.reuse_library)
