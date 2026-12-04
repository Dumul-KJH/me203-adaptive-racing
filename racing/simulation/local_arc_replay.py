"""Replay recorded local perception and range rows; never predicts a new trajectory."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState
from racing.control.pure_pursuit import lookahead_point
from racing.simulation.local_arc_control import LocalArcController


def replay(run,mode):
    controller=LocalArcController(mode)
    reasons=Counter()
    short=Counter()
    moves=0
    opposite=0
    ticks=0
    with (run/"control.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            ticks+=1
            now=float(row["now_s"])
            sonar=SensorData(*(RangeSample(float(row[n+"_captured_at_s"]),
                        RangeStatus(row[n+"_status"]),float(row[n+"_m"]) if row[n+"_m"] else None)
                        for n in ("left","front","right")))
            captured=float(row["track_captured_at_s"] or now)
            if row["track_valid"]=="1":
                def points(name):
                    return tuple(map(tuple,json.loads(row["track_"+name] or "[]")))
                track=TrackState(captured,True,centerline=points("centerline"),
                      left_boundary=points("left_boundary"),right_boundary=points("right_boundary"),
                      confidence=float(row["track_confidence"]))
            else:
                track=TrackState(captured)
            cmd=controller.step(sonar,track,now)
            reasons[controller.last_reason]+=1
            if controller.last_reason=="short_path":
                p=track.centerline
                if len(p)<3:
                    short["fewer_than_three_points"]+=1
                elif any(x<=0 for x,y in p):
                    short["behind_axle"]+=1
                else:
                    try:
                        lookahead_point(p,.35)
                    except ValueError:
                        short["no_35cm_target"]+=1
                    else:
                        short["no_16cm_target"]+=1
            if cmd.motor_pwm>0:
                moves+=1
                old=float(row["steering_rad"])
                opposite+=int(abs(old)>.05 and abs(cmd.steering_rad)>.05 and old*cmd.steering_rad<0)
    return dict(run=run.name,mode=mode,ticks=ticks,moving_proposals=moves,
                reasons=dict(reasons),short_path_reasons=dict(short),
                opposite_to_recorded=opposite,closed_loop_verified=False,usable_for_control=False)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs",type=Path,nargs="+")
    for run in ap.parse_args().runs:
        for mode in ("pursuit","arc"):
            print(json.dumps(replay(run,mode),allow_nan=False))
