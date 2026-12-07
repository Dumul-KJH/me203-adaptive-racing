"""M3 diagnostic summaries, threshold preferences, and failure attribution."""
import argparse,csv,json
from collections import Counter
from pathlib import Path
import numpy as np
from racing.simulation.local_m3_bench import run
from racing.simulation.local_m3_estimator import LocalEstimator


def main(out):
    rows=json.loads((out/'closed-loop.json').read_text());summary=[]
    for mode in sorted({x['mode'] for x in rows}):
        for speed in (.317,.5,.8):
            rr=[x for x in rows if x['mode']==mode and x['speed']==speed];done=[x for x in rr if x['status']=='complete']
            summary.append(dict(mode=mode,speed=speed,cases=len(rr),complete=len(done),intrusion=sum(x['status']=='intrusion' for x in rr),
                worst_cm=min(x['minimum_cm'] for x in rr),p5_min_cm=float(np.percentile([x['minimum_cm'] for x in rr],5)),median_min_cm=float(np.median([x['minimum_cm'] for x in rr])),
                coverage=float(np.mean([x['coverage'] for x in rr])),safe_stop_fraction=float(np.mean([x['safe_stop_fraction'] for x in rr])),
                elapsed_complete_median=float(np.median([x['elapsed_s'] for x in done])) if done else None,
                complete_ge6=sum(x['minimum_cm']>=6 for x in done),complete_ge5=sum(x['minimum_cm']>=5 for x in done),complete_ge4=sum(x['minimum_cm']>=4 for x in done),
                max_estimator_p95_ms=max(x['estimator_ms_p95'] or 0 for x in rr),max_planner_p95_ms=max(x['planner_ms_p95'] or 0 for x in rr),
                peak_steer_rad=max(x['peak_steer_rad'] for x in rr),mean_steering_variation_rad=float(np.mean([x['steering_variation_rad'] for x in rr])),
                association_mismatch=float(np.mean([x['association_mismatch_fraction'] for x in rr]))))
    (out/'metrics.json').write_text(json.dumps(summary,indent=2))
    with (out/'metrics.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(summary[0]));writer.writeheader();writer.writerows(summary)
    classified=[]
    for x in rows:
        if x['first_truth_loss'] or x['status']!='complete':
            classified.append({k:x[k] for k in ('mode','speed','case','status','coverage','minimum_cm','minimum_location','first_truth_loss','first_irrecoverable_brake')})
    (out/'failure-classification.json').write_text(json.dumps(classified,indent=2))
    profiles=[run(speed,1,'action',.5,'prior',False,threshold=threshold) for speed in (.317,.5,.8) for threshold in (6.,5.,4.)]
    (out/'threshold-profiles.json').write_text(json.dumps(profiles,indent=2))
    # Fault injections for attribution, separated from empirical closed-loop failure counts.
    e=LocalEstimator();injections=[]
    for label,truth in [('initial_grid_coverage',[-1.,0,0,.38,.45]),('geometry_mismatch',[-.55,0,0,.5,.60]),('nominal',[-.55,0,0,.38,.45])]:
        injections.append(dict(injected=label,reported=e.loss_reason(np.array(truth))))
    (out/'attribution-injections.json').write_text(json.dumps(injections,indent=2))
    plots(out,summary)


def plots(out,summary):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(15,4.5),layout='constrained')
    for mode in ('oracle','pose','action','hold','pid','d1','corner_flow'):
        r=[x for x in summary if x['mode']==mode];v=[x['speed'] for x in r]
        axes[0].plot(v,[x['complete']/x['cases'] for x in r],'.-',label=mode)
        axes[1].plot(v,[x['worst_cm'] for x in r],'.-',label=mode)
        axes[2].plot(v,[x['coverage'] for x in r],'.-',label=mode)
    axes[0].set(title='Corner completion (finite cases)',xlabel='target speed m/s',ylabel='fraction');axes[0].legend(fontsize=7)
    axes[1].axhline(0,color='k');axes[1].axhline(6,color='k',ls=':');axes[1].set(title='Worst signed body clearance',xlabel='target speed m/s',ylabel='cm')
    axes[2].set(title='Evaluation: truth in sampled cell box',xlabel='target speed m/s',ylabel='fraction')
    fig.suptitle('M3 OFFLINE — no physical performance or continuous set guarantee');fig.savefig(out/'comparison.png',dpi=160);plt.close(fig)
    ab=json.loads((out/'ablation.json').read_text());fig,axes=plt.subplots(1,2,figsize=(11,4),layout='constrained')
    for prior in ('none','prior','known'):
        r=[x for x in ab if x['prior']==prior and not x['wrong_prior']];axes[0].plot([x['window'] for x in r],[x['support_count'] for x in r],'.-',label=prior)
        r=[x for x in ab if x['prior']==prior and x['wrong_prior']];axes[1].plot([x['window'] for x in r],[x['coverage'] for x in r],'.-',label=prior)
    axes[0].set(title='Final support (closed-loop endpoints differ)',xlabel='history s',ylabel='cells');axes[0].legend()
    axes[1].set(title='Incorrect prior: truth cell-box coverage',xlabel='history s',ylabel='fraction');axes[1].legend()
    fig.savefig(out/'history-prior.png',dpi=160);plt.close(fig)

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,default=Path('artifacts/m3'));a=ap.parse_args();main(a.out)
