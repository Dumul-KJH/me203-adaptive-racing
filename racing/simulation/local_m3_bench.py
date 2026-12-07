"""M3 offline closed loop with capture timestamp and ground-truth diagnostics.
No GPIO, no live imports/changes. Local truth only enters sensor generation,
evaluation and the explicitly labeled oracle comparator.
"""
import argparse,itertools,json,math,time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from racing.simulation.local_m3_estimator import LocalEstimator,association
from racing.simulation.local_m3_planner import ActionPlanner,rollout,gaps
from racing.simulation.local_corner_paths import curve
from racing.simulation.local_corner_geometry import predict,LEFT_LIMIT,RIGHT_LIMIT
from racing.simulation.local_clearance_compare import advance,signed_gap,pp,simulate as legacy


def sample_truth(p,sensor,rng,noisy,with_meta=False):
    angle=rng.uniform(-5,5);drop=rng.random();noise=rng.normal(0,.015)
    d=predict(p,beam_deg=angle if noisy else 0.)[0,sensor]
    value=None if noisy and drop<.08 else float(d+noise) if noisy and np.isfinite(d) else float(d) if np.isfinite(d) else None
    return (value,angle if noisy else 0.) if with_meta else value


def run(speed=.317,case=0,mode='action',window=.5,prior='prior',wrong=False,stress=True,threshold=6.,trace=False):
    q=curve();tree=cKDTree(q[:2].T);arc=np.r_[0,np.cumsum(np.hypot(np.diff(q[0]),np.diff(q[1])))];rng=np.random.default_rng(51+case)
    geometry=((.36,.42),(.38,.45),(.40,.48))[case%3] if stress else (.38,.45)
    scale=(.85,1.,1.15)[case%3] if stress else 1.;lag=(.04,.08,.15)[(case//3)%3] if stress else .08
    p=np.array([-.55,(-.02,0,.02)[case%3] if stress else 0.,(-.05,0,.05)[case%3] if stress else 0.,*geometry])
    est=LocalEstimator(window,prior,-1 if wrong else 1);planner=ActionPlanner(threshold);v=wheel=target=goal=0.;pwm=0.;dt=.032
    history=[p.copy()];pending=[];statuses=[];records=[];coverage=[];errors=[];lat=[];minimum=np.inf;where=None;status='timeout';first_loss=None;first_irrecoverable=None;assoc_wrong=assoc_n=0;detect=turnin=None;direction_events=[];variation=peak=0.;safe_stops=0;stop_evals=0;last_debug={};held_estimate=None
    baseline=None;pd_error=pd_derivative=0.;pd_at=-1.
    obs=np.full(3,np.nan);obs_stamps=np.zeros(3)
    if mode in ('d1','corner_flow'):
        from dataclasses import replace
        from racing.field.angled_race import AngledController,AngledCalibration,AngledSupervisorParams
        from racing.field.angled_pace import PacedSupervisor,SegmentFastPacePlan
        from racing.fusion.params import FusionParams
        fusion=FusionParams();fusion.vehicle=replace(fusion.vehicle,max_steering_rad=LEFT_LIMIT)
        duty=float(np.interp(speed,[.317,1.1,1.45],[30,80,100]));pace=SegmentFastPacePlan(straight_pct=duty,corner_pct=min(80.,duty),age_prediction=1,early_turn_enabled=1,corner_flow=int(mode=='corner_flow'))
        cal=AngledCalibration(early_turn_enabled=True,first_left_only=True,segment_fast_approach=True,segment_s_exit=True,straight_right_offset_m=.015,corner_flow=mode=='corner_flow')
        baseline=PacedSupervisor(AngledController(fusion,cal),AngledSupervisorParams(front_stop_m=.17,v_max_mps=.6,front_reliable_range_m=1.,side_contact_m=.05),pace)
    for i in range(700):
        now=(i+1)*dt
        est.propagate(now,pwm,goal)
        # Sensor acquired at prior physical tick, delivered one tick later under stress.
        sensor=i%3;stamp=i*dt;value,beam_angle=sample_truth(history[-1],sensor,rng,stress,True)
        pending.append((now+(.032 if stress else 0.),sensor,stamp,value,beam_angle))
        delivered=[x for x in pending if x[0]<=now+1e-9];pending=[x for x in pending if x[0]>now+1e-9]
        for _,j,capture,value,beam_angle in delivered:
            obs[j]=np.nan if value is None else value;obs_stamps[j]=capture
            est.update(j,capture,'ok' if value is not None else 'timeout',value)
            if value is not None:
                true_capture=history[min(len(history)-1,max(0,round(capture/dt)))].copy()
                tc=np.r_[true_capture,1.,lag,wheel,v,1.][None,:]
                from racing.simulation.local_corner_geometry import MOUNTS
                mx,my,yaw=MOUNTS[j];hh=true_capture[2]
                ray=predict(true_capture,beam_deg=beam_angle)[0,j]
                hitx=true_capture[0]+mx*np.cos(hh)-my*np.sin(hh)+ray*np.cos(hh+yaw+math.radians(beam_angle))
                hity=true_capture[1]+mx*np.sin(hh)+my*np.cos(hh)+ray*np.sin(hh+yaw+math.radians(beam_angle))
                true_association=0 if not np.isfinite(ray) else 1 if hitx<=0 else 3 if hity>=true_capture[3] else 2
                predlabel=est.association_labels
                if predlabel is not None:
                    votes=np.bincount(predlabel[est.active].astype(int),weights=est.weights[est.active],minlength=4)
                    assoc_wrong+=int(np.argmax(votes)!=true_association);assoc_n+=1
            if detect is None and value is not None and j==1 and value<1.:detect=float(p[0])
        inside=est.contains(p);coverage.append(inside);center=est.representative();error=center[:3]-p[:3];errors.append(error.tolist())
        if not inside and first_loss is None:
            nearest=abs(est.cells[:,:3]-p[:3]);initial_gap=(nearest.min(axis=0)).tolist()
            first_loss=dict(time_s=now,pose=p[:3].tolist(),estimate=center[:3].tolist(),cell_count=int(est.active.sum()),
                            classification=est.loss_reason(p),nearest_axis_gap=initial_gap,
                            sensor_residual_min=float(np.nanmin(est.last_residual)) if np.isfinite(est.last_residual).any() else None)
        direction_vote=float(np.sum(est.cells[:,9]*est.weights))
        direction=1 if direction_vote>=0 else -1
        def local_goal(state):
            state=state.copy();state[1:3]*=direction
            return direction*pp(state,q,tree,arc)
        if i%3==0:
            if mode=='pid':
                l,f,rr=obs
                if np.isfinite(rr) and (not np.isfinite(l) or l>.30):err=.20-.866*rr
                elif np.isfinite(l) and (not np.isfinite(rr) or rr>.30):err=.866*l-.20
                elif np.isfinite(l) and np.isfinite(rr):err=.433*(l-rr)
                else:err=pd_error
                pd_derivative=.5*pd_derivative+.5*(err-pd_error)/max(.096,now-pd_at);pd_error=err;pd_at=now
                goal=float(np.clip(3.*err+.15*pd_derivative,-RIGHT_LIMIT,LEFT_LIMIT));target=speed
            elif baseline is not None:
                from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
                from racing.field.supervisor import SupervisorStop
                z=SensorData(*(RangeSample(10+obs_stamps[k],RangeStatus.OK,float(obs[k])) if np.isfinite(obs[k]) else RangeSample(10+obs_stamps[k],RangeStatus.TIMEOUT) for k in range(3)))
                try:command=baseline.step(z,TrackState(now+10),now+10)
                except SupervisorStop:status='supervisor_stop';break
                goal=command.steering_rad;target=min(speed,float(np.interp(command.motor_pwm*100,[0,25,30,80,100],[0,.26,.317,1.1,1.45])))
            elif mode=='oracle':goal=pp(p,q,tree,arc);target=speed
            elif mode=='pose':goal=local_goal(center);target=speed
            elif mode=='hold':
                # Keep previous path registration unless distinct observations materially change it.
                if held_estimate is None:held_estimate=center.copy()
                else:held_estimate[:3]+=.25*(center[:3]-held_estimate[:3])
                goal=local_goal(held_estimate);target=speed
            else:goal,target,last_debug=planner.choose(est,speed,q,tree,arc)
            if mode in ('pose','hold','action') and abs(direction_vote)<.20:
                target=min(target,.26);goal=0.;last_debug={'reason':'direction_ambiguous'}
            stop_evals+=1
            _,stop_gap,_,_=rollout(est.support(),goal,0.,max(.24,float(est.support()[:,8].max())/2.+.06),True)
            safe_stops+=int(stop_gap>=0.)
            # Evaluation-only recoverability: stopped true plant vs local wall, no truth to chooser.
            tc=np.r_[p,scale,lag,wheel,v,1.][None,:]
            _,true_stop_gap,_,_=rollout(tc,goal,0.,max(.24,v/2.+.06),True)
            if true_stop_gap<0 and first_irrecoverable is None:first_irrecoverable=dict(time_s=now,pose=p[:3].tolist(),brake_gap_cm=true_stop_gap*100,caveat='fixed-current-wheel braking diagnostic, not proof all evasive actions fail')
        if turnin is None and abs(goal)>.04:turnin=float(p[0])
        pwm=float(np.interp(target,[0,.26,.317,1.1,1.45],[0,25,30,80,100]))
        old=wheel;wheel+=float(np.clip((goal-wheel)*min(1.,dt/lag),-6*dt,6*dt));variation+=abs(wheel-old);peak=max(peak,abs(wheel));v+=float(np.clip(target*scale-v,-2*dt,2*dt));evaluation_truth=p.copy();p=advance(p,v,wheel,dt);history.append(p.copy());g=float(signed_gap(p)[0]);minimum=min(minimum,g)
        if minimum==g:where=p[:3].tolist()
        if trace:records.append(dict(time_s=now,truth=p.tolist(),truth_at_estimation=evaluation_truth.tolist(),estimate=center[:5].tolist(),covered=inside,bounds=est.ranges().tolist(),support=int(est.active.sum()),v_mps=v,goal=goal,applied_wheel=wheel,signed_cm=g*100,action=last_debug))
        statuses.append(g)
        if g<0:status='intrusion';break
        if p[1]>=.95 and abs(p[0]-.38)<.15 and abs(p[2]-math.pi/2)<.30:status='complete';break
        if i>20 and target==0 and v<.005:status='stopped';break
    err=np.array(errors)
    return dict(speed=speed,case=case,mode=mode,window=window,prior=prior,wrong_prior=wrong,stress=stress,threshold_cm=threshold,status=status,
        minimum_cm=minimum*100,p5_cm=float(np.percentile(statuses,5)*100),median_cm=float(np.median(statuses)*100),elapsed_s=now,
        coverage=float(np.mean(coverage)),d_error_rmse_m=float(np.sqrt(np.mean(err[:,0]**2))),heading_rmse_rad=float(np.sqrt(np.mean(err[:,2]**2))),
        association_mismatch_fraction=assoc_wrong/max(1,assoc_n),safe_stop_fraction=safe_stops/max(1,stop_evals),support_count=int(est.active.sum()),
        final_bounds=est.ranges().tolist(),detect_x=detect,turnin_x=turnin,minimum_location=where,peak_steer_rad=peak,steering_variation_rad=variation,
        first_truth_loss=first_loss,first_irrecoverable_brake=first_irrecoverable,prior_released=est.direction_released,
        estimator_ms_p95=float(np.percentile(est.latency_ms,95)) if est.latency_ms else None,planner_ms_p95=float(np.percentile(planner.latency,95)) if planner.latency else None,
        safety_interventions=planner.interventions,trace=records,physical_test=False)


def main(out):
    out.mkdir(parents=True,exist_ok=True);rows=[]
    for mode in ('oracle','pose','action','hold','pid','d1','corner_flow'):
        for speed,case in itertools.product((.317,.5,.8),range(9)):
            rows.append(run(speed,case,mode,trace=True))
        (out/'closed-loop.json').write_text(json.dumps(rows,indent=2));print(mode,flush=True)
    ablation=[run(.317,1,'action',window,prior,wrong,trace=False) for window in (0.,.3,.5,.8) for prior in ('none','prior','known') for wrong in (False,True)]
    (out/'ablation.json').write_text(json.dumps(ablation,indent=2))
    old=[legacy(speed,'all_uncertainty',case,mode) for speed,case,mode in itertools.product((.317,.5,.8),range(3),('d1','pid'))]
    (out/'legacy-comparison.json').write_text(json.dumps(old,indent=2))
    (out/'summary.json').write_text(json.dumps([dict(mode=mode,speed=speed,cases=len(rr),completion=sum(x['status']=='complete' for x in rr)/len(rr),intrusion=sum(x['status']=='intrusion' for x in rr)/len(rr),worst_cm=min(x['minimum_cm'] for x in rr),coverage=float(np.mean([x['coverage'] for x in rr]))) for mode,speed in itertools.product(('oracle','pose','action','hold','pid','d1','corner_flow'),(.317,.5,.8)) if (rr:=[x for x in rows if x['mode']==mode and x['speed']==speed])],indent=2))

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=Path('artifacts/m3'));a=ap.parse_args();main(a.out)
