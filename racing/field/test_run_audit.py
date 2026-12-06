"""Read-only test-day log review. Never modifies tuning or measurements."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from statistics import median


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def spread(values):
    a=sorted(values)
    if not a:return None
    def q(p):
        i=p*(len(a)-1); j=int(i)
        return a[j]+(a[min(j+1,len(a)-1)]-a[j])*(i-j)
    return dict(n=len(a),median=median(a),p10=q(.1),p90=q(.9),minimum=a[0],maximum=a[-1])


def audit(run):
    meta=json.loads((run/'config.json').read_text())
    summary=json.loads((run/'summary.json').read_text())
    c=rows(run/'control.csv'); u=rows(run/'ultrasonic.csv'); cmd=rows(run/'command.csv')
    if not c or not u or not cmd:raise ValueError('empty required stream')
    offset=float(meta['fusion_params']['ultrasonic']['side_sensor_offset_m'])
    width=float(meta['fusion_params']['track']['width_m'])
    names=('left','front','right')
    widths=[]; last=(-math.inf,-math.inf)
    for row in c:
        # Restrict to camera-observed parallel straight geometry. A mode
        # label alone is not enough; widths outside the map are retained.
        if (row['mode']!='PRIORITY_STRAIGHT' or row['track_valid']!='1'
                or not row['track_heading_error_rad'] or float(row['track_confidence'])<.6
                or abs(float(row['track_heading_error_rad']))>.10
                or not row['track_curvature_inv_m'] or abs(float(row['track_curvature_inv_m']))>.10
                or row['track_corner_distance_m'] or len(json.loads(row['track_left_boundary']))<2
                or len(json.loads(row['track_right_boundary']))<2):continue
        t=float(row['now_s']); stamps=tuple(float(row[n+'_captured_at_s']) for n in ('left','right'))
        if (not all(row[n+'_status']=='ok' and row[n+'_m'] for n in ('left','right'))
                or not all(0<=t-s<=.15 for s in stamps) or abs(stamps[0]-stamps[1])>.075
                or not all(a>b for a,b in zip(stamps,last))):continue
        last=stamps
        widths.append(float(row['left_m'])+float(row['right_m'])+2*offset)
    stats={}
    for n in names:
        rr=[r for r in u if r['sensor']==n]
        ok=[float(r['distance_m']) for r in rr if r['status']=='ok' and r['distance_m']]
        times=[float(r['captured_at_s']) for r in rr]
        stats[n]=dict(status=dict(Counter(r['status'] for r in rr)),distance_m=spread(ok),
                      period_s=spread([b-a for a,b in zip(times,times[1:])]))
    t=[float(r['t']) for r in cmd]
    duty=[float(r['duty_applied']) for r in cmd]
    moving=[a for a in duty if a>0]
    obs=run/'observations.json'
    counts=summary.get('rows_written',{})
    integrity=all(counts.get(k)==len(v) for k,v in [('control',c),('command',cmd),('ultrasonic',u)])
    integrity=integrity and not any(summary.get('rows_dropped',{}).values()) and summary.get('sync_errors')==0
    return dict(run=run.name,git=meta.get('git'),measurements_sha256=meta.get('measurements_sha256'),
                dry=meta.get('dry'),log_integrity_ok=integrity,observations=json.loads(obs.read_text()) if obs.exists() else None,
                end=summary.get('end'),command_span_s=t[-1]-t[0],moving_duty_pct=spread(moving),
                moving_command_s=sum(b-a for a,b,d in zip(t,t[1:],duty) if d>0),
                control_period_s=spread([float(b['now_s'])-float(a['now_s']) for a,b in zip(c,c[1:])]),
                modes=dict(Counter(r['mode'] for r in c)),stop_steps=dict(Counter(r['stop_reason'] for r in c if r['stop_reason'])),
                sensors=stats,nominal_width_m=width,straight_width_candidate_m=spread(widths),
                width_candidate_reviewable=integrity and len(widths)>=10 and not meta.get('dry'),
                speed_measured=False,stop_distance_measured=False,automatic_tuning=False,usable_for_control=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs',type=Path,nargs='+')
    a=p.parse_args()
    for run in a.runs:print(json.dumps(audit(run),indent=2,allow_nan=False))


if __name__=='__main__':main()
