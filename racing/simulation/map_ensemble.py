"""Offline map-ensemble pose diagnostics, not a controller.

Keep alternative track geometries alive rather than collapsing to a single
map on noisy echoes. Consensus is a heuristic, not a calibrated credible
interval; shared biases and geometry outside the bank can fool it.
All models share an assumed registered origin. Actual registration is absent.
"""
from dataclasses import replace
import math

from racing.simulation.measured_track import Dimensions, simulator_track
from racing.simulation.pose_filter import PoseFilter, wrap


def map_bank(d=Dimensions()):
    """Small illustrative bank, not measured bounds on track assembly."""
    cases=[d]
    for radius_scale in (.93,1.07):
        for width_delta in (-.03,.03):
            cases.append(replace(d,radius=d.radius*radius_scale,
                                 width=d.width+width_delta))
    return tuple(cases)


def consensus(reports, front_fresh, position_limit=.08, yaw_limit=.18):
    if not reports:
        raise ValueError("empty map ensemble")
    n=len(reports)
    x=sum(r["x_m"] for r in reports)/n
    y=sum(r["y_m"] for r in reports)/n
    h=math.atan2(sum(math.sin(r["yaw_rad"]) for r in reports),
                 sum(math.cos(r["yaw_rad"]) for r in reports))
    # Include both cross-map disagreement and within-map particle dispersion.
    # Twice RMS spread is only a diagnostic envelope, NOT a confidence bound.
    xy=max(math.hypot(r["x_m"]-x,r["y_m"]-y)+2*r["position_spread_m"]
           for r in reports)
    yaw=max(abs(wrap(r["yaw_rad"]-h))+2*r["yaw_spread_rad"] for r in reports)
    reason=("map_or_sensor_disagreement" if not all(r["nominal_hypothesis"] for r in reports)
            else "front_evidence_missing" if not front_fresh
            else "pose_spread" if xy>position_limit or yaw>yaw_limit
            else "nominal_consensus_only")
    return dict(x_m=x,y_m=y,yaw_rad=h,position_envelope_m=xy,
                yaw_envelope_rad=yaw,reason=reason,
                nominal_hypothesis=reason=="nominal_consensus_only",
                map_count=n,metric_position_verified=False,usable_for_control=False)


class MapEnsemble:
    def __init__(self,mounts,start_pose,count=40,seed=42,dimensions=Dimensions()):
        self.filters=[PoseFilter(simulator_track(d),mounts,start_pose,count=count,seed=seed)
                      for d in map_bank(dimensions)]

    def predict(self,now,speed_mps,steering_rad):
        for f in self.filters:
            f.predict(now,speed_mps,steering_rad)

    def observe(self,sensor,sample):
        results=[f.observe(sensor,sample) for f in self.filters]
        if all(r=="accepted" for r in results):
            return "accepted"
        if all(r=="unavailable" for r in results):
            return "unavailable"
        if all(r=="timing_rejected" for r in results):
            return "timing_rejected"
        return "map_disagreement"

    def report(self):
        reports=[f.report() for f in self.filters]
        front_fresh=all(0<=f.now-f.evidence.get("front",-math.inf)<=.20 for f in self.filters)
        r=consensus(reports,front_fresh)
        r["per_map"]=reports
        return r
