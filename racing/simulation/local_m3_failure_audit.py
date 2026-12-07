"""Instrument PREVIOUS comparator in memory; original module stays untouched.
Truth is used only in diagnostics, never in control selections.
"""
import inspect,json
from pathlib import Path
import numpy as np
import racing.simulation.local_clearance_compare as previous


def reproduce():
    source=inspect.getsource(previous.simulate).replace('def simulate(','def traced(')
    source=source.replace("    history=[true.copy()];", "    diagnostic=[];first_loss=None;first_bad_brake=None\n    history=[true.copy()];")
    marker='        old=delta;delta+='
    inject='''        if controller in ('pose_first','action_first'):
            error=np.abs(belief[:,:3]-true[:3]);covered=bool(np.any((error<=[.04,.025,.04]).all(axis=1)))
            if not covered and first_loss is None:
                first_loss=dict(time_s=t,truth=true.tolist(),belief=belief.tolist(),min_ray_residual=np.nan_to_num(abs(predict(belief)[:,j]-obs[j]),nan=999.).min().item(),classification='motion_or_timing_or_pruning; nominal geometry also excludes stress truth')
            k=math.tan(delta)/L;stop_distance=v*v/4.+v*.032
            brake=advance(true,v,delta,v/4.+.032)
            brake_gap=float(signed_gap(brake)[0])
            if brake_gap<0 and first_bad_brake is None:first_bad_brake=dict(time_s=t,truth=true.tolist(),gap_cm=brake_gap*100,caveat='fixed-wheel endpoint stopping diagnostic, not full reachable-set unavoidability')
            diagnostic.append(dict(time_s=t,truth=true.tolist(),belief=belief.tolist(),covered=covered,goal=goal,range_observation=[None if not np.isfinite(o) else float(o) for o in obs]))
'''
    source=source.replace(marker,inject+marker)
    source=source.replace('return dict(path_spec=', 'return dict(diagnostic=diagnostic,first_truth_loss=first_loss,first_bad_brake=first_bad_brake,path_spec=')
    ns=vars(previous).copy();exec(compile(source,'previous_comparator_diagnostic','exec'),ns)
    results=[]
    records=json.loads(Path('artifacts/clearance/runs.json').read_text())
    for speed,mode in ((.317,'pose_first'),(.5,'action_first'),(.8,'pose_first')):
        candidates=[r for r in records if r['scenario']=='all_uncertainty' and r['speed_mps']==speed and r['controller']==mode and r['minimum_cm']<0]
        original=min(candidates,key=lambda x:x['minimum_cm'])
        replay=ns['traced'](speed,'all_uncertainty',original['case'],mode)
        replay['original_minimum_cm']=original['minimum_cm']
        replay['reproduced_same_outcome']=abs(replay['minimum_cm']-original['minimum_cm'])<1e-8
        results.append(replay)
    return results

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=Path('artifacts/m3_review/previous-negative-reproduction.json'));a=p.parse_args();a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(reproduce(),indent=2))
