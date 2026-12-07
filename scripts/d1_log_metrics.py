"""Read raw tar archives without extracting; time-weighted recorded metrics."""
import argparse,collections,csv,io,json,tarfile

def analyze(path):
    out=[]
    with tarfile.open(path) as archive:
        for member in archive.getmembers():
            if not member.name.endswith('/control.csv'):continue
            rows=list(csv.DictReader(io.TextIOWrapper(archive.extractfile(member))))
            total=pwm=low=0.;reasons=collections.Counter();modes=collections.defaultdict(lambda:[0.,0.])
            timeouts=collections.Counter();seen={};reversals=0;previous=0.
            for a,b in zip(rows,rows[1:]):
                dt=max(0.,float(b['now_s'])-float(a['now_s']));d=json.loads(a.get('detail') or '{}')
                v=float(d.get('applied_duty',float(a['motor_pwm'])*100))
                total+=dt;pwm+=v*dt;low+=dt*(v<50-1e-8)
                reasons[str(d.get('hybrid_sonar_pace_reason',d.get('pace_reason','unknown')))]+=dt
                mode=d.get('hybrid_sonar_mode',d.get('b_mode','entry'));modes[mode][0]+=dt;modes[mode][1]+=v*dt
                angle=float(a['steering_rad']);reversals+=int(previous*angle<0 and min(abs(previous),abs(angle))>.08);previous=angle
                for n in ('left','front','right'):
                    stamp=a[n+'_captured_at_s']
                    if seen.get(n)!=stamp:
                        timeouts[n]+=int(a[n+'_status']=='timeout');seen[n]=stamp
            summary_path=member.name.rsplit('/',1)[0]+'/summary.json'
            try:summary=json.load(archive.extractfile(summary_path))
            except KeyError:summary={}
            out.append(dict(archive=str(path),member=member.name,rows=len(rows),seconds=total,
                mean_pwm=pwm/max(total,1e-9),below50_fraction=low/max(total,1e-9),reason_seconds=dict(reasons),
                mode_metrics={k:dict(seconds=v[0],mean_pwm=v[1]/max(v[0],1e-9)) for k,v in modes.items()},
                distinct_timeouts=dict(timeouts),abrupt_sign_reversals=reversals,end_reason=summary.get('end_reason'),
                lap_count=None,collision_count=None,corner_identity=None,
                caveat='No lap/collision ground truth; steering sign changes do not establish unnecessary avoidance.'))
    return out
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('archives',nargs='+');a=p.parse_args()
    print(json.dumps([r for path in a.archives for r in analyze(path)],indent=2))
