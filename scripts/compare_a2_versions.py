"""Compare immutable simulator outputs; does not edit either result directory."""
import argparse
import csv
import json
from pathlib import Path

METRICS=('completed','collision_count','elapsed_s','completion_time_s','min_wall_clearance_m',
         'stop_count','restart_count','physical_stop_count','stop_reason_ticks')


def compare(baseline, candidate, output):
    a=json.loads((baseline/'summary.json').read_text())
    b=json.loads((candidate/'summary.json').read_text())
    for key in ('suite_sha256','controller_config_sha256','seeds'):
        if a['metadata'][key] != b['metadata'][key]:
            raise ValueError('experiment input changed: '+key)
    def keyed(data):
        return {(r['scenario'],r['mode'],r['seed']):r for r in data['runs']}
    aa,bb=keyed(a),keyed(b)
    if aa.keys()!=bb.keys(): raise ValueError('run set changed')
    output.mkdir(parents=True,exist_ok=False)
    rows=[]; regressions=[]
    for key,x in aa.items():
        y=bb[key]
        env_a=json.loads((baseline/x['evidence']/'config.json').read_text())
        env_b=json.loads((candidate/y['evidence']/'config.json').read_text())
        for field in ('environment','track_points','track_width_m','track_closed','initial_pose'):
            if env_a.get(field)!=env_b.get(field): raise ValueError('environment changed: '+str(key))
        row=dict(zip(('scenario','mode','seed'),key))
        for metric in METRICS:
            row['v1_'+metric]=x[metric];row['v2_'+metric]=y[metric]
        row['completion_regression']=x['completed'] and not y['completed']
        row['new_collision']=y['collision_count']>x['collision_count']
        if row['completion_regression'] or row['new_collision']: regressions.append(key)
        rows.append(row)
    with (output/'comparison.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    result={'baseline_metadata':a['metadata'],'candidate_metadata':b['metadata'],
            'completion_or_collision_regressions':regressions,'paired_runs':rows}
    (output/'comparison.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    lines=['# A2-V1 / V2 동일 조건 비교','',
           '| 방식 | 완주 V1→V2 | 충돌 V1→V2 | 정지 V1→V2 | 재출발 V1→V2 |',
           '|---|---:|---:|---:|---:|']
    for mode in ('wall','pure_pursuit','pure_pursuit_fallback'):
        pairs=[(aa[k],bb[k]) for k in aa if k[1]==mode]
        values=[]
        for metric in ('completed','collision_count','stop_count','restart_count'):
            values.append(f'{sum(x[metric] for x,y in pairs)} → {sum(y[metric] for x,y in pairs)}')
        lines.append('| '+mode+' | '+' | '.join(values)+' |')
    lines+=['',f'완주 상실/충돌 증가 run: {len(regressions)}. 시간·최소 벽거리·사유별 모든 쌍은 comparison.csv/json에 기록한다.',
            '완주 유지가 주행시간 또는 여유거리의 무악화를 뜻하지 않는다. 모든 값은 가상 모델 결과다.']
    (output/'REPORT.md').write_text('\n'.join(lines)+'\n')
    print('\n'.join(lines))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('baseline',type=Path);p.add_argument('candidate',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();compare(args.baseline,args.candidate,args.output)
