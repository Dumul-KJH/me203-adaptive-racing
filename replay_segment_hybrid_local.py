"""Open-loop replay using recorded actual applied motion, never new commands.
This is NOT a closed-loop or physical completion test. No hardware open.
"""
import argparse,csv,json,math,time
from pathlib import Path
from collections import Counter
from dataclasses import replace
from racing.interfaces import RangeSample,RangeStatus,SensorData
from racing.field.segment_hybrid_trial import FieldController
from racing.field.segment_hybrid import HybridControl
from racing.field.angled_race import AngledTuning,resolve_m1
from racing.field.angled_pace import FastPacePlan,SegmentFastPacePlan,corrected_copy
from racing.field.segment_runtime import EntryRacelineShadow
from racing.field.supervisor import SupervisorStop
from racing.simulation.segment_closed_loop import LocalMap,Reference
from racing.simulation.measured_track import Dimensions
from racing.simulation.segment_raceline import generate
from racing.simulation.segment_timeout_guard import MapTimeoutGuard

ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('control',type=Path);ap.add_argument('--measurements',type=Path,default=Path('config/field_measurements.json'));ap.add_argument('--segment-only',action='store_true');ap.add_argument('--straight',type=int,default=80);ap.add_argument('--corner',type=int,default=50);ap.add_argument("--d1",action="store_true");args=ap.parse_args()
if not args.segment_only and (args.straight>80 or args.corner>50):ap.error('high caps require --segment-only')
data=corrected_copy(json.loads(args.measurements.read_text()));p,hw,sp,smap=resolve_m1(data,AngledTuning())
row=next(r for r in data['motor']['speed_table'] if r['duty_pct']==30)
plan_type=SegmentFastPacePlan if args.segment_only and (args.straight>80 or args.corner>50) else FastPacePlan
pace=plan_type(straight_pct=args.straight,corner_pct=args.corner,speed30_mps=float(row['speed_mps']),cycle_s=float(data['ultrasonic']['cycle_period_s']),read_p95_s=float(data['ultrasonic']['read_ms_p95'])/1000.,early_turn_enabled=1,early_turn_v2_enabled=0,
    exit_flow_enabled=0,adaptive_exit_enabled=0)
if args.d1:
    if not isinstance(pace,SegmentFastPacePlan):ap.error("D1 requires high-cap segment replay")
    pace=replace(pace,age_prediction=1)
if args.segment_only:
    shadow=EntryRacelineShadow(None,None,p,replace(sp),entry_cap=50,straight_cap=args.straight,corner_cap=args.corner,field_pace=pace)
else:
    dim=Dimensions(width=.42);model=LocalMap(dim);ref=Reference(generate(margin=.075))
    shadow=EntryRacelineShadow(model,ref,p,replace(sp),entry_cap=50,straight_cap=args.straight,corner_cap=args.corner,field_pace=pace,field_map_guard=MapTimeoutGuard(model,dim))
hybrid=HybridControl(FieldController(p,sp,pace),shadow,pace,p.vehicle.max_steering_rad,segment_only=args.segment_only)
counts=Counter();prev_duty=prev_wheel=0.;max_ms=0.;stop=None;last=None;overruns=0;states=[];last_cmd=None;last_step=None;c6_relaxed_rows=0
def recorded_rows():
    with args.control.open() as f:
        yield from csv.DictReader(f)
    events=args.control.with_name('events.csv')
    if events.exists():
        with events.open() as f:
            for e in csv.DictReader(f):
                if e['event'] not in ('raceline_terminal','hybrid_terminal'): continue
                d=json.loads(e['detail']);r={k:d[k] for k in d if k.startswith(('left_','front_','right_'))}
                if all(n+'_status' in r for n in ('left','front','right')):
                    r.update(now_s=e['t'],step='terminal',detail=json.dumps({'applied_duty':0.,'mapped_wheel_rad':d.get('previous_wheel',0.)}),motor_pwm='0.',steering_rad=str(d.get('previous_wheel',0.)))
                    yield r
for r in recorded_rows():
    now=float(r['now_s']);detail=json.loads(r['detail'])
    def sample(n):
        status=RangeStatus(r[n+'_status']);v=r[n+'_m']
        return RangeSample(float(r[n+'_captured_at_s']),status,float(v) if v else None)
    z=SensorData(*(sample(n) for n in ('left','front','right')))
    begin=time.perf_counter()
    try:cmd,state,reason,prop=hybrid.step(z,now,prev_duty,prev_wheel)
    except SupervisorStop as exc:stop=exc.reason;break
    elapsed=(time.perf_counter()-begin)*1000;max_ms=max(max_ms,elapsed);overruns+=elapsed>50
    counts[reason]+=1
    c6_relaxed_rows+=bool(getattr(hybrid.normal.inner,'_segment_c6_relaxed',False))
    last_cmd=cmd;last_step=r['step']
    if state!=last:
        print('STATE',state,reason,'step',r['step']);states.append(state);last=state
    # Important: replay original commands only, not counterfactual motion.
    prev_duty=float(detail.get('applied_duty',float(r['motor_pwm'])*100))
    prev_wheel=float(detail.get('mapped_wheel_rad',r['steering_rad']))
print(json.dumps(dict(rows=sum(counts.values()),states=states,reason_counts=counts,stop=stop,map_reason=hybrid.last_map_reason,normal_started=hybrid.normal_started,compute_ms_max=max_ms,over_50ms=overruns,c6_relaxed_rows=c6_relaxed_rows,last_step=last_step,last_command=None if last_cmd is None else {'pwm':last_cmd.motor_pwm,'steering':last_cmd.steering_rad},front_wait=hybrid.front_wait is not None,entry_recheck=shadow.entry_recheck_since is not None,closed_loop=False,physical_test=False),indent=2))
raise SystemExit(2 if stop or not hybrid.normal_started or overruns else 0)
