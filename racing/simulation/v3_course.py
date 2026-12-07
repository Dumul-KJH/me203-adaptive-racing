"""V3 course-aware offline planning and causal landmark replay; no actuation.
Progress is a command-integral hypothesis, not measured pose or odometry.
"""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import tarfile
import numpy as np
from racing.simulation.segment_raceline import generate, PhaseTracker, speed
from racing.simulation.oracle_laps import speed_envelope

NAMES=('left','front','right')


def plan(*,vmax=1.45,lateral=2.,accel=2.,brake=3.,margin=.075,reference=None):
    """Periodic squared-speed envelope on sampled model; limits are assumptions."""
    if not all(math.isfinite(x) and x>0 for x in (vmax,lateral,accel,brake)):
        raise ValueError('positive finite dynamic limits required')
    ref=generate(width=.42,margin=margin) if reference is None else reference
    rows=[dict(r) for r in ref['rows']];xy=np.array([[r['x_m'],r['y_m']] for r in rows]);n=len(rows)
    ds=np.linalg.norm(np.roll(xy,-1,axis=0)-xy,axis=1)
    k=np.abs([r['curvature'] for r in rows]);lim=np.minimum(vmax,np.sqrt(lateral/np.maximum(k,1e-9)))
    v=np.asarray(speed_envelope(k.tolist(),ds.tolist(),vmax,lateral,accel,brake))
    lap=float(np.sum(2*ds/(v+np.roll(v,-1))))
    for i,r in enumerate(rows):r.update(speed_mps=float(v[i]),local_speed_limit_mps=float(lim[i]))
    return dict(ref,rows=rows,model_only=True,actuation_enabled=False,dynamics=dict(vmax_mps=vmax,lateral_mps2=lateral,accel_mps2=accel,brake_mps2=brake),lap_s=lap,three_laps_s=3*lap,constant_speed_lower_bound_s=3*ref['length_m']/vmax,required_mean_speed_25s_mps=3*ref['length_m']/25.)


def read_v2(path):
    with tarfile.open(path,'r:gz') as a:
        def read(name):
            hits=[m for m in a.getmembers() if m.isfile() and m.name.rsplit('/',1)[-1]==name]
            if len(hits)!=1 or hits[0].size>64*1024**2:raise ValueError('invalid archive member: '+name)
            return a.extractfile(hits[0]).read()
        meta=json.loads(read('config.json'));summary=json.loads(read('summary.json'))
        if meta.get('tool')!='v2_trial' or meta.get('dry') is not False:raise ValueError('need real V2 log')
        if summary.get('sync_errors') or any(summary.get('rows_dropped',{}).values()):raise ValueError('log integrity')
        raw=read('control.csv');rows=list(csv.DictReader(io.StringIO(raw.decode())))
    if not rows:raise ValueError('empty controls')
    last=-math.inf
    for i,r in enumerate(rows):
        t=float(r['now_s']);d=json.loads(r['detail'])
        if not math.isfinite(t) or t<=last or int(r['step'])!=i:raise ValueError('control chronology')
        speed(float(d['applied_duty']));last=t;r['debug']=d
    return rows,dict(control_sha256=hashlib.sha256(raw).hexdigest(),profile=meta['profile'],rows=len(rows),end=summary.get('end_reason'))


def fresh(row,name):
    t=float(row['now_s']);stamp=float(row[name+'_captured_at_s'])
    if row[name+'_status']!='ok' or not 0<=t-stamp<=.18:return None
    val=float(row[name+'_m']);return val if .02<val<=1. else None


class Landmarks:
    """Debounced nominal sonar turn labels; right anchor needs distinct real echoes.
    Labels and integrated PWM are not physical ground truth.
    """
    def __init__(self):
        self.track=PhaseTracker();self.label=0;self.candidate=0;self.since=None
        self.right_stamps=set();self.stats=Counter()

    def feed(self,row):
        t=float(row['now_s']);d=row['debug'];duty=float(d['applied_duty']);turn=int(d.get('sonar_turn_dir',0))
        if turn not in (-1,0,1):raise ValueError('bad turn label')
        if self.track.now is not None and not 0<t-self.track.now<=.15:
            self.track=PhaseTracker();self.label=0;self.candidate=0;self.since=None;self.right_stamps.clear();self.stats['clock_reset']+=1
        if turn!=self.candidate:
            self.candidate=turn;self.since=t;self.right_stamps.clear()
        if self.since is None:self.since=t
        if turn==-1:
            l,r=fresh(row,'left'),fresh(row,'right')
            if l is not None and .09<=l<=.30 and r is not None and r>.30:self.right_stamps.add(float(row['right_captured_at_s']))
        if turn!=self.label and t-self.since>=.12:
            if turn!=-1 or len(self.right_stamps)>=2:
                self.label=turn;self.stats['transitions']+=1
                if turn==-1:self.stats['right_anchors']+=1
            elif self.label!=0:
                self.track.corner=self.track.phase=None;self.label=0
        return self.track.feed(t,duty,self.label)


def fit(rows):
    groups=defaultdict(list);t=Landmarks()
    for row in rows:
        done=t.feed(row)
        if done and done[1]>.05:groups[done[0]].append(done[1])
    return {k:dict(count=len(v),median_m=statistics.median(v),low_m=max(.05,min(v)*.75),high_m=max(v)*1.25) for k,v in groups.items() if len(v)>=2},dict(t.stats)


def proposal(ref,model,tracker,row):
    if float(row['motor_pwm'])<=0 or row.get('stop_reason'):
        return {'reason':'baseline_stop'}
    key=tracker.track.key;travel=tracker.track.travel
    if key not in model or key not in ref['phase_bounds']:return {'reason':'untrained_or_unsynchronized'}
    m=model[key];a,b=ref['phase_bounds'][key]
    if b-a<.05 or travel>m['high_m']:return {'reason':'phase_inconsistent'}
    lo=a+(b-a)*min(1.,travel/m['high_m']);hi=a+(b-a)*min(1.,travel/m['low_m'])
    if hi-lo>.25:return {'reason':'progress_ambiguous','interval_m':hi-lo}
    n=len(ref['rows']);total=ref['center_length_m'];s=(lo+hi)/2
    r=ref['rows'][round(s/total*n)%n];l,f,rr=(fresh(row,k) for k in NAMES)
    if any(v is None for v in (l,f,rr,r['left_m'],r['right_m'])):return {'reason':'echo_unavailable'}
    if not all(.09<=v<=.30 for v in (l,rr,r['left_m'],r['right_m'])) or f<=.55:return {'reason':'raw_geometry_gate'}
    if max(abs(l-r['left_m']),abs(rr-r['right_m']))>.035:return {'reason':'reference_mismatch'}
    correction=np.clip(1.6*((l-rr)-(r['left_m']-r['right_m'])),-.06,.06)
    ids=range(math.floor(lo/total*n),math.ceil((hi+.18)/total*n)+1)
    target=min(ref['rows'][i%n]['speed_mps'] for i in ids)
    return dict(reason='shadow_candidate',phase=key,progress_s_m=s%total,interval_m=hi-lo,steering_rad=float(np.clip(r['steering_rad']+correction,-.3844,.3844)),speed_mps=target)


def replay(ref,model,rows):
    t=Landmarks();counts=Counter();err=[];misses=[];per=defaultdict(list)
    for row in rows:
        done=t.feed(row)
        if done and done[0] in model:
            m=model[done[0]];err.append(abs(done[1]-m['median_m']));misses.append(not m['low_m']<=done[1]<=m['high_m']);per[done[0]].append(done[1])
        p=proposal(ref,model,t,row);counts[p['reason']]+=1
    return dict(rows=len(rows),counts=dict(counts),landmarks=dict(t.stats),heldout_phases=len(err),command_distance_mae_m=statistics.mean(err) if err else None,interval_misses=sum(misses),phase_travel_m=dict(per),physical_pose_verified=False,actuation_enabled=False)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--train',type=Path,required=True);p.add_argument('--validate',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args(argv);train,tm=read_v2(a.train);val,vm=read_v2(a.validate)
    if tm['control_sha256']==vm['control_sha256']:p.error('training and validation must be distinct runs')
    ref=plan();model,anchors=fit(train);report=dict(training=tm,validation=vm,training_landmarks=anchors,phase_model=model,heldout=replay(ref,model,val),reference={k:v for k,v in ref.items() if k!='rows'})
    report['model_sweep']=[{k:r[k] for k in ('dynamics','three_laps_s','constant_speed_lower_bound_s')} for r in (plan(lateral=x,reference=ref) for x in (1.,2.,3.,4.,6.))]
    a.output.mkdir(parents=True,exist_ok=True)
    (a.output/'reference.json').write_text(json.dumps(ref,indent=2,allow_nan=False)+'\n');(a.output/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report,indent=2,allow_nan=False))
    return 0

if __name__=='__main__':raise SystemExit(main())
