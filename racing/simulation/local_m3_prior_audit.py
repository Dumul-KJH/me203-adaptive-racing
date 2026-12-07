"""Matched recorded synthetic stream for snapshot/history and prior ablation.
All estimators receive identical capture events and applied commands. Truth is
used only to generate records and evaluate; no controller integration.
"""
import argparse,json,math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from racing.simulation.local_m3_estimator import LocalEstimator
from racing.simulation.local_m3_planner import rollout
from racing.simulation.local_corner_paths import curve
from racing.simulation.local_clearance_compare import advance,pp
from racing.simulation.local_corner_geometry import predict,LEFT_LIMIT


def stream(speed,seed=17):
    q=curve();tree=cKDTree(q[:2].T);arc=np.r_[0,np.cumsum(np.hypot(np.diff(q[0]),np.diff(q[1])))];rng=np.random.default_rng(seed)
    p=np.array([-.70,0.,0.,.38,.45]);v=wheel=goal=pwm=0.;history=[p.copy()];events=[];dt=.032
    for i in range(260):
        now=(i+1)*dt;j=i%3;capture=max(0,i-1);old=history[capture];angle=rng.uniform(-5,5);drop=rng.random();noise=rng.normal(0,.015)
        value=predict(old,beam_deg=angle)[0,j];value=float(value+noise) if np.isfinite(value) and drop>=.08 else None
        events.append(dict(now=now,stamp=capture*dt,sensor=j,value=value,pwm=pwm,goal=goal,truth=p.tolist()))
        goal=pp(p,q,tree,arc);pwm=float(np.interp(speed,[0,.26,.317,1.1,1.45],[0,25,30,80,100]))
        wheel+=float(np.clip((goal-wheel)*min(1.,dt/.08),-6*dt,6*dt));v+=float(np.clip(speed-v,-2*dt,2*dt));p=advance(p,v,wheel,dt);history.append(p.copy())
        if p[1]>=.95:break
    return events


def run(out):
    rows=[]
    for speed in (.317,.5,.8):
        records=stream(speed)
        for window in (0.,.3,.5,.8):
            for prior,wrong in ((p,w) for p in ('none','prior','known') for w in (False,True)):
                est=LocalEstimator(window,prior,-1 if wrong else 1);coverage=[];errors=[];samples=[];first_turn=None;seen=[];signaled=False
                for record in records:
                    truth=np.array(record['truth']);est.propagate(record['now'],record['pwm'],record['goal']);value=record['value']
                    est.update(record['sensor'],record['stamp'],'ok' if value is not None else 'timeout',value)
                    rep=est.representative();coverage.append(est.contains(truth));errors.append((rep[:3]-truth[:3]).tolist())
                    for x in (-.6,-.4,-.2,-.1):
                        if x in seen or truth[0]<x:continue
                        seen.append(x);support=est.support();actions=[]
                        for goal in (-.1,0.,.1,.2,.3,LEFT_LIMIT):
                            _,gap,initial,future=rollout(support,goal,speed,.18/speed)
                            actions.append(dict(goal=goal,minimum_cm=gap*100,initial_cm=initial*100,future_cm=future*100))
                        positive=[a for a in actions if a['goal']>0 and a['minimum_cm']>=4]
                        if positive and first_turn is None:first_turn=float(truth[0])
                        samples.append(dict(x=float(truth[0]),count=len(support),bounds=est.ranges().tolist(),actions=actions,truth=truth.tolist()))
                e=np.array(errors);rows.append(dict(speed=speed,window=window,prior=prior,wrong=wrong,coverage=float(np.mean(coverage)),d_rmse_m=float(np.sqrt(np.mean(e[:,0]**2))),heading_rmse_rad=float(np.sqrt(np.mean(e[:,2]**2))),first_4cm_positive_action_x=first_turn,prior_released=est.direction_released,final_support=len(est.support()),sampled_support=samples,estimator_p95_ms=float(np.percentile(est.latency_ms,95))))
    out.write_text(json.dumps(rows,indent=2))

def plot(path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows=json.loads(path.read_text());fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
    for prior in ('none','prior','known'):
        rr=[a for a in rows if a['speed']==.317 and a['prior']==prior and not a['wrong']]
        counts=[next(x['count'] for x in a['sampled_support'] if -.23<x['x']<-.17) for a in rr]
        axes[0].plot([a['window'] for a in rr],counts,'.-',label=prior)
        axes[1].plot([a['window'] for a in rr],[a['d_rmse_m']*100 for a in rr],'.-',label=prior)
    axes[0].set(title='Matched stream at x about -0.20m',xlabel='history seconds',ylabel='support cells');axes[0].legend()
    axes[1].set(title='Same stream: longitudinal RMSE',xlabel='history seconds',ylabel='cm');axes[1].legend()
    fig.suptitle('M3 offline, .317m/s; finite cell boxes, not calibrated confidence')
    fig.savefig(path.with_suffix('.png'),dpi=160);plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=Path('artifacts/m3_review/matched-history-prior.json'));a=p.parse_args();a.out.parent.mkdir(parents=True,exist_ok=True);run(a.out);plot(a.out)
