"""Reproducible offline speed experiments; all high-speed parameters hypothetical."""
import json
from dataclasses import replace
from racing.simulation.measured_track import Dimensions
from racing.simulation.min_curvature import optimize
from racing.simulation.oracle_laps import simulate


def checked_offsets(d):
    r=optimize(d,margin=.04)
    if not r["solver_success"] or not r["candidate"]["sampled_conditions_met"]:
        raise ValueError("reference optimization failed")
    return r["knot_offsets_m"]


def run():
    d=Dimensions()
    offsets=checked_offsets(d)
    standard=dict(vmax=1.6,lateral_accel=1.2,accel=1.2,decel=1.5)
    fast=dict(vmax=2.,lateral_accel=2.,accel=1.8,decel=2.,guarded=True)
    tuned=dict(fast,steer_rate=2.5,reserve=.7)
    changed=replace(d,radius=.4,width=.42)
    scenarios=[
        ("previous_fast",d,offsets,standard),
        ("guarded_fast",d,offsets,dict(standard,guarded=True)),
        ("hypothetical_fast_A",d,offsets,fast),
        ("hypothetical_fast_B",d,offsets,tuned),
        ("transfer_slow",d,offsets,dict(guarded=True,truth=changed)),
        ("transfer_fast",d,offsets,dict(tuned,truth=changed)),
    ]
    for name,model,o,kwargs in scenarios:
        r=simulate(model,o,**kwargs)
        yield dict(case=name,model_gate=r["laps_completed"]==3 and r["lateral_limit_met"]
                   and r["min_tube_clearance_bound_m"]>=.02,**r)
    # Upper bound assuming the altered geometry is already known; not an
    # online map identification or adaptation experiment.
    adapted=checked_offsets(changed)
    for name,kwargs in [("known_map_slow",dict(guarded=True)),
                        ("known_map_fast",tuned)]:
        r=simulate(changed,adapted,**kwargs)
        yield dict(case=name,model_gate=r["laps_completed"]==3 and r["lateral_limit_met"]
                   and r["min_tube_clearance_bound_m"]>=.02,**r)


if __name__=="__main__":
    for result in run():
        print(json.dumps(result,allow_nan=False),flush=True)
