"""Read-only two-pass field review; never changes controller or tuning.

Run durations are command-log intervals, not official finish-line times.
An operator must confirm laps, contacts, layout and independent speed/coast
measurements. No recommendation authorizes faster hardware operation.
"""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path

from racing.field.test_run_audit import audit, rows, spread


def paired_intervals(control, command):
    if len(control)!=len(command) or len(command)<2:
        raise ValueError('control/command count mismatch or too short')
    times=[float(r['t']) for r in command]
    controls=[float(r['now_s']) for r in control]
    if not all(math.isfinite(t) for t in times+controls):
        raise ValueError('nonfinite time')
    if not all(0<=a-b<=.08 for a,b in zip(times,controls)):
        raise ValueError('control/command timestamp mismatch')
    if any(b<=a for a,b in zip(controls,controls[1:])):
        raise ValueError('nonmonotonic control time')
    for c,m,a,b in zip(control,command,times,times[1:]):
        dt=b-a
        if not 0<dt<=.15:
            raise ValueError('command timing gap or nonmonotonic time')
        duty=float(m['duty_applied'])
        if not math.isfinite(duty) or not 0<=duty<=100:
            raise ValueError('invalid applied duty')
        yield c,m,a-times[0],dt,duty


def fresh_range(row,name):
    if row[name+'_status']!='ok' or not row[name+'_m']:
        return None
    age=float(row['now_s'])-float(row[name+'_captured_at_s'])
    d=float(row[name+'_m'])
    return d if 0<=age<=.15 and 0<d<=1. else None


def state(row,motor,duty,width_min,width_max,offset):
    mode=row['mode']; detail=json.loads(row['detail'] or '{}')
    l,r=(fresh_range(row,n) for n in ('left','right'))
    if duty<=0:return 'stopped'
    if ('NEAR' in mode or detail.get('near_wall') or
            any(d is not None and d<.08 for d in (l,r))):return 'wall_approach'
    if ('TURN' in mode or 'RECOVER' in mode or 'CORNER' in mode or detail.get('turn_dir')):
        return 'corner_like'
    if (mode in ('PRIORITY_STRAIGHT','US_ONLY','FUSION') and l is not None and r is not None
            and width_min<=l+r+2*offset<=width_max and abs(l-r)<=.12
            and abs(float(motor['steering_rad']))<=.10):return 'straight_like'
    return 'other_moving'


def review(run):
    base=audit(run)
    meta=json.loads((run/'config.json').read_text())
    profile=meta['profile']; p=meta['fusion_params']; measurements=meta['measurements']
    offset=p['ultrasonic']['side_sensor_offset_m']; cap=profile['duty_cap_pct']
    c=rows(run/'control.csv'); m=rows(run/'command.csv')
    totals=defaultdict(float); duties=defaultdict(list); episodes=[]
    last_key=None; previous=None; floor_s=0.; cap_s=0.; straight_at_cap_s=0.
    for row,motor,t,dt,duty in paired_intervals(c,m):
        kind=state(row,motor,duty,p['track']['width_min_m'],p['track']['width_max_m'],offset)
        totals[kind]+=dt
        if duty>0:
            duties[kind].append(duty)
            floor_s+=dt*(motor['duty_floor_raised']=='1')
            cap_s+=dt*(abs(duty-cap)<=.05)
            straight_at_cap_s+=dt*(kind=='straight_like' and abs(duty-cap)<=.05)
        key=(kind,row['mode'],row['stop_reason'])
        if key!=last_key:
            previous=dict(kind=kind,mode=row['mode'],stop_reason=row['stop_reason'],start_s=t,duration_s=0.,minimum_side_m=None)
            episodes.append(previous);last_key=key
        previous['duration_s']+=dt
        for n in ('left','right'):
            d=fresh_range(row,n)
            if d is not None:
                old=previous['minimum_side_m'];previous['minimum_side_m']=d if old is None else min(old,d)
    obs=base['observations'] or {}; checks=measurements.get('checks',{})
    complete=(type(obs.get('laps')) is int and obs['laps']>=3 and type(obs.get('collisions')) is int and obs['collisions']==0)
    valid=base['log_integrity_ok'] and meta.get('dry') is False and meta.get('pc_fake') is False
    motion_measurements=checks.get('stop_distance_measured') is True and not measurements.get('target_pilot')
    if not valid: decision='INVALID_LOG_OR_NOT_REAL_RUN'
    elif not complete: decision='HOLD_SPEED_REVIEW_FAILURE'
    elif not motion_measurements: decision='HOLD_SPEED_MEASUREMENTS_REQUIRED'
    elif totals['wall_approach']>.10: decision='HOLD_SPEED_REVIEW_WALL_APPROACH'
    else: decision='REVIEW_NEXT_CANDIDATE_NOT_AUTHORIZED'
    blocking=sorted((e for e in episodes if e['kind'] in ('stopped','wall_approach') and e['mode']!='START_WAIT'),key=lambda e:e['duration_s'],reverse=True)[:8]
    return dict(run=run.name,profile=profile['profile']['name'],cap_pct=cap,
                log_integrity_ok=base['log_integrity_ok'],operator_observations=obs,
                command_span_s=base['command_span_s'],phase_seconds=dict(totals),
                moving_duty_by_phase={k:spread(v) for k,v in duties.items()},
                moving_at_floor_s=floor_s,moving_at_cap_s=cap_s,straight_like_at_cap_s=straight_at_cap_s,
                dominant_stop_or_wall_episodes=blocking,all_episodes=len(episodes),
                straight_width_candidate_m=base['straight_width_candidate_m'],
                straight_width_reviewable=base['width_candidate_reviewable'],
                sensors=base['sensors'],end=base['end'],operator_three_laps_no_contact=complete,
                stored_stop_measurement_flag=motion_measurements,
                actual_current_speed_verified=False,official_time_verified=False,
                decision=decision,automatic_tuning=False,usable_for_control=False)


def compare(a,b,*,same_layout=False,official_a=None,official_b=None):
    # Never turn a shorter failed run into a claimed performance improvement.
    valid=(same_layout and all(r['operator_three_laps_no_contact'] and r['log_integrity_ok']
                              and r['decision'] not in ('INVALID_LOG_OR_NOT_REAL_RUN',) for r in (a,b))
           and all(v is not None and math.isfinite(v) and v>0 for v in (official_a,official_b)))
    return dict(comparable_official_times=valid,official_seconds_saved=official_a-official_b if valid else None,
                phase_seconds_delta={k:b['phase_seconds'].get(k,0.)-a['phase_seconds'].get(k,0.)
                    for k in sorted(a['phase_seconds'].keys()|b['phase_seconds'].keys())},
                phase_delta_is_diagnostic_only=True,automatic_tuning=False,usable_for_control=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('first',type=Path)
    p.add_argument('second',type=Path,nargs='?')
    p.add_argument('--same-layout',action='store_true',help='operator confirms comparable full course')
    p.add_argument('--official-seconds',type=float,nargs=2,metavar=('FIRST','SECOND'))
    a=p.parse_args(); first=review(a.first); out=dict(first=first)
    if a.second:
        second=review(a.second); t=a.official_seconds or (None,None)
        out.update(second=second,comparison=compare(first,second,same_layout=a.same_layout,official_a=t[0],official_b=t[1]))
    print(json.dumps(out,indent=2,allow_nan=False))


if __name__=='__main__':main()
