"""Held-out, stationary, operator-labelled C2 landmark retrieval. Offline only.

Reuse reference_match's camera descriptor and time-aligned sonar. One prototype
per stationary station. No interpolation, pose filter update, or live authority.
"""
import argparse
import csv
import json
import math
from pathlib import Path

from racing.simulation.reference_match import read_run


def load_stations(run):
    import numpy as np
    meta=json.loads((run/"config.json").read_text())
    if (meta.get("corner")!=2 or meta.get("known_poses") is not True
            or meta.get("actuator_opened") is not False):
        raise ValueError("requires motor-off C2 known-pose capture")
    stations=json.loads((run/"stations.json").read_text())
    with (run/"frames.csv").open(newline="") as f:
        frames=sorted((r for r in csv.DictReader(f)
                       if r["video_index"] and r["dropped"]=="0"),
                      key=lambda r:int(r["video_index"]))
    if not frames:
        raise ValueError("no indexed video")
    base=float(frames[0]["captured_at_s"])
    times,features,ranges=read_run(run)
    times=times+base
    result=[]
    for station in stations:
        mask=(times>=station["sample_start_s"])&(times<=station["sample_end_s"])
        if not station.get("sample_quality") or int(mask.sum())<5:
            continue
        values=ranges[mask]
        # No imputation of missing echo; require three finite frames per channel.
        sonar=np.array([np.median(col[np.isfinite(col)]) if np.isfinite(col).sum()>=3
                        else np.nan for col in values.T])
        if not np.isfinite(sonar[[0,2]]).all():
            continue
        p=station["pose"]
        result.append(dict(index=station["index"],
                           pose=np.array([p["x_m"],p["y_m"],p["yaw_rad"]]),
                           visual=np.median(features[mask],axis=0),sonar=sonar,
                           frames=int(mask.sum())))
    if len(result)<3:
        raise ValueError("need >=3 usable stationary poses")
    return meta,result


def retrieve(reference,query,max_visual=.60,min_gap=.04,max_sonar=.10):
    import numpy as np
    scores=[]
    for ref in reference:
        visual=float(np.linalg.norm(ref["visual"]-query["visual"]))
        common=np.isfinite(ref["sonar"])&np.isfinite(query["sonar"])
        sonar=float(np.mean(abs(ref["sonar"][common]-query["sonar"][common]))) if common.any() else None
        # Never use truth pose of the query for retrieval.
        score=visual+.35*(min(sonar,.5) if int(common.sum())>=2 else .5)
        scores.append((score,visual,sonar,int(common.sum()),ref))
    scores.sort(key=lambda x:x[0])
    score,visual,sonar,count,best=scores[0]
    alternatives=[a for a in scores[1:] if (
        np.linalg.norm(a[4]["pose"][:2]-best["pose"][:2])>.08
        or abs(a[4]["pose"][2]-best["pose"][2])>.15)]
    gap=alternatives[0][0]-score if alternatives else None
    reason=("visual_mismatch" if visual>max_visual else
            "sonar_insufficient" if count<2 else
            "sonar_mismatch" if sonar>max_sonar else
            "ambiguous" if gap is None or gap<min_gap else "candidate")
    return best,dict(reason=reason,visual_distance=visual,sonar_error_m=sonar,
                     common_channels=count,distinct_pose_gap=gap)


def evaluate(reference,query):
    import numpy as np
    rows=[]
    for q in query:
        best,diag=retrieve(reference,q)
        error=best["pose"]-q["pose"]
        rows.append(dict(query_index=q["index"],reference_index=best["index"],
                         truth_pose=q["pose"].tolist(),estimated_pose=best["pose"].tolist(),
                         x_error_m=float(error[0]),y_error_m=float(error[1]),
                         position_error_m=float(np.linalg.norm(error[:2])),
                         yaw_error_rad=float(error[2]),**diag))
    accepted=[r for r in rows if r["reason"]=="candidate"]
    return dict(total=len(rows),accepted=len(accepted),
                coverage=len(accepted)/len(rows) if rows else 0.,
                accepted_rmse_m=math.sqrt(sum(r["position_error_m"]**2 for r in accepted)/len(accepted)) if accepted else None,
                accepted_max_error_m=max((r["position_error_m"] for r in accepted),default=None),
                accepted_over_5cm=sum(r["position_error_m"]>.05 for r in accepted),
                metric_position_verified=False,usable_for_control=False,stations=rows)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reference",type=Path)
    ap.add_argument("query",type=Path)
    args=ap.parse_args()
    if args.reference.resolve()==args.query.resolve():
        ap.error("reference and independently repositioned query must be different captures")
    m,ref=load_stations(args.reference)
    n,q=load_stations(args.query)
    if not m.get("measurements_sha256") or m.get("measurements_sha256")!=n.get("measurements_sha256"):
        ap.error("measurement configuration differs")
    print(json.dumps(evaluate(ref,q),indent=2,allow_nan=False))


if __name__=="__main__":
    main()
