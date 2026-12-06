"""Offline approach prediction using independent empirical phase distances.

No GPIO, no command changes. The estimated remaining distance is relative to
the baseline controller's detected turn, not the physical tangent or a
guaranteed braking distance. The fixed padding is an engineering hypothesis.
"""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import statistics

from racing.simulation.segment_raceline import PhaseTracker, read_archive, speed


def fit_envelopes(rows):
    groups=defaultdict(list)
    tracker=PhaseTracker()
    for row in rows:
        done=tracker.feed(float(row["now_s"]),row["duty_applied"],row["debug"]["turn_dir"])
        if done and done[0].endswith(":after") and done[1]>.05:
            groups[done[0]].append(done[1])
    return {key:dict(low=min(v),high=max(v),median=statistics.median(v),n=len(v))
            for key,v in groups.items() if len(v)>=2}


def approach(reference,envelopes,key,travel,duty):
    """Return a bounded, non-actuating cue, or a diagnostic rejection."""
    if not math.isfinite(travel) or travel<0:
        raise ValueError("invalid estimated travel")
    velocity=speed(duty)
    if key not in envelopes or key not in reference["phase_bounds"]:
        return dict(reason="untrained_or_unsynchronized")
    if not key.endswith(":after"):
        return dict(reason="not_after_phase")
    a,b=reference["phase_bounds"][key]
    if b-a<.15:
        return dict(reason="short_connector")
    env=envelopes[key]
    lo,hi=env["low"],env["high"]
    if not (math.isfinite(lo) and math.isfinite(hi) and .05<lo<=hi and env["n"]>=2):
        raise ValueError("invalid training envelope")
    if travel>hi+.10:
        return dict(reason="phase_overrun")
    earliest=max(0.,lo-.08-travel)
    latest=max(0.,hi+.10-travel)
    threshold=min(.45,max(.18,.30*velocity+.12))
    corner=int(key.split(":")[0])%6+1
    return dict(reason="approach" if earliest<=threshold else "cruise",
                next_corner=corner,next_direction=-1 if corner==5 else 1,
                remaining_low_m=earliest,remaining_high_m=latest,
                preview_threshold_m=threshold)


def replay_preview(reference,envelopes,rows,trace=None):
    tracker=PhaseTracker()
    lastkey=None
    first=None
    events=[]
    counts=Counter()
    for row in rows:
        now=float(row["now_s"])
        tracker.feed(now,row["duty_applied"],row["debug"]["turn_dir"])
        key=tracker.key
        if key!=lastkey:
            if lastkey in envelopes and lastkey.endswith(":after"):
                corner=int(lastkey.split(":")[0])%6+1
                expected=f"{corner}:turn"
                if key==expected:
                    events.append(dict(phase=lastkey,next_corner=corner,
                                       result="predicted" if first is not None else "missed",
                                       lead_s=now-first if first is not None else None))
                elif first is not None:
                    events.append(dict(phase=lastkey,next_corner=corner,
                                       result="contradictory_transition",lead_s=None))
            first=None
            lastkey=key
        out=approach(reference,envelopes,key,tracker.travel,row["duty_applied"])
        counts[out["reason"]]+=1
        if out["reason"]=="approach" and first is None:
            first=now
        if trace is not None:
            trace.write(json.dumps(dict(now_s=now,phase=key,travel_m=tracker.travel,**out),
                                   allow_nan=False)+"\n")
    if first is not None:
        events.append(dict(phase=lastkey,result="censored_at_record_end",lead_s=None))
    results=Counter(e["result"] for e in events)
    leads=[e["lead_s"] for e in events if e["result"]=="predicted"]
    return dict(advisory_only=True,actuation_enabled=False,physical_pose_verified=False,
                target="baseline_turn_transition",rows=len(rows),counts=dict(counts),
                results=dict(results),median_lead_s=statistics.median(leads) if leads else None,
                min_lead_s=min(leads) if leads else None,max_lead_s=max(leads) if leads else None,
                events=events)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--reference",type=Path,required=True)
    ap.add_argument("--train",type=Path,required=True)
    ap.add_argument("--validate",type=Path,required=True)
    ap.add_argument("--trace",type=Path)
    args=ap.parse_args(argv)
    if args.train.resolve()==args.validate.resolve():
        ap.error("train and validation must differ")
    reference=json.loads(args.reference.read_text())
    envelopes=fit_envelopes(read_archive(args.train))
    rows=read_archive(args.validate)
    if args.trace:
        with args.trace.open("x") as out:
            result=replay_preview(reference,envelopes,rows,out)
    else:
        result=replay_preview(reference,envelopes,rows)
    print(json.dumps(dict(training_envelopes=envelopes,**result),allow_nan=False))


if __name__=="__main__":
    main()
