"""Evaluation-only held-out prior and braking checks for M3. No actuator access."""
import argparse,json,math
from pathlib import Path
import numpy as np
from racing.simulation.local_m3_bench import run
from racing.simulation.local_clearance_compare import advance,signed_gap


def brake_gap(p,v,wheel,goal,lag):
    q=np.asarray(p).copy();minimum=float(signed_gap(q)[0]);dt=.032
    for _ in range(100):
        wheel+=float(np.clip((goal-wheel)*min(1.,dt/lag),-6*dt,6*dt))
        v=max(0.,v-2.*dt);q=advance(q,v,wheel,dt);minimum=min(minimum,float(signed_gap(q)[0]))
        if v==0.:break
    return minimum


def evaluate(out):
    rows=json.loads((out/'closed-loop.json').read_text());checks=[]
    for row in rows:
        if row['mode'] not in ('pose','action','hold'):continue
        lag=(.04,.08,.15)[(row['case']//3)%3];fixed_safe=any_safe=total=0;first_none=None;dominated=action_total=0
        for i,item in enumerate(row['trace']):
            if i%6:continue # evaluation sampling, not a safety guarantee at all ticks
            p=item['truth'];v=item['v_mps'];wheel=item['applied_wheel'];goal=item['goal']
            gaps=[brake_gap(p,v,wheel,g,lag) for g in (goal,-.1,0.,.1,.25,.3844)]
            fixed_safe+=int(gaps[0]>=0);any_safe+=int(max(gaps)>=0);total+=1
            if max(gaps)<0 and first_none is None:first_none=dict(time_s=item['time_s'],truth=p,best_sampled_brake_gap_cm=100*max(gaps),caveat='finite candidate set, not mathematical unavoidability')
            action=item.get('action',{})
            if 'initial' in action:
                action_total+=1;dominated+=int(abs(action['gap']-action['initial'])<1e-8)
        checks.append(dict(mode=row['mode'],speed=row['speed'],case=row['case'],status=row['status'],fixed_goal_brake_safe_fraction=fixed_safe/max(1,total),any_tested_brake_safe_fraction=any_safe/max(1,total),first_no_tested_brake=first_none,action_initial_dominated_fraction=dominated/max(1,action_total),evaluated_samples=total))
    (out/'braking-viability.json').write_text(json.dumps(checks,indent=2))
    heldout=[]
    for speed in (.317,.5,.8):
        for case in (9,10,11):
            for prior,wrong in (('none',False),('prior',False),('prior',True),('known',True)):
                heldout.append(run(speed,case,'pose',.5,prior,wrong,trace=False))
        (out/'heldout-prior.json').write_text(json.dumps(heldout,indent=2))
    # Categories are competing causes; numeric cell loss alone cannot identify noise vs association.
    taxonomy=[dict(category=c,method=method) for c,method in (
        ('initial_grid_coverage','compare truth to initial boxes before sensor pruning'),
        ('geometry_mismatch','compare truth R/W to sampled geometry intervals'),
        ('sensor_noise_model','raw synthetic ray residual and injected noise outside assumed bounds'),
        ('echo_association','actual synthetic beam hit segment vs estimated association vote'),
        ('motion_propagation','truth absent from propagated unpruned cell boxes'),
        ('hypothesis_pruning','truth present before mask, absent after observation/prior mask'),
        ('timestamp_alignment','future/old capture rejected; past-state interpolation regression'))]
    nominal=[run(speed,0,mode,.5,'prior',False,stress=False,trace=False) for speed in (.317,.5,.8) for mode in ('oracle','pose','action','hold','pid','d1','corner_flow')]
    (out/'nominal.json').write_text(json.dumps(nominal,indent=2))
    (out/'attribution-taxonomy.json').write_text(json.dumps(taxonomy,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=Path('artifacts/m3_review'));a=p.parse_args();evaluate(a.out)
