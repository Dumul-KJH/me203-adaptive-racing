"""Replay completed sonar reads and applied commands in causal order, offline."""
import argparse
import csv
import json
from pathlib import Path

from racing.simulation.s_landmark import SLandmark
from racing.simulation.track_topology import ApproachCue


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def replay(run):
    commands=rows(run/'command.csv')
    sonar=rows(run/'ultrasonic.csv')
    frames=rows(run/'frames.csv')
    if not commands or not sonar or not frames:
        raise ValueError('applied command, sonar and frame logs required')
    t0=float(frames[0]['captured_at_s'])
    events=sorted([(float(r['t']),0,r) for r in commands]+[(float(r['read_end_s']),1,r) for r in sonar],key=lambda x:x[:2])
    landmark=SLandmark();cue=ApproachCue();previous=None;first={};transitions=[]
    for t,kind,r in events:
        if kind==0:
            landmark.command(t,float(r['duty_applied']),float(r['wheel_expected_rad']))
        else:
            value=float(r['distance_m']) if r['distance_m'] else None
            captured=float(r['captured_at_s'])
            landmark.observe(t,r['sensor'],captured,r['status'],value)
            if landmark.state=='post_s_candidate' and previous!='post_s_candidate':
                cue=ApproachCue()
            h=cue.feed(t,r['sensor'],captured,r['status'],value,landmark.state=='post_s_candidate')
            for name in ('prepare','corroborated'):
                if h[name] and name not in first:first[name]=t-t0
            if r['sensor']=='front' and r['status']=='ok' and value is not None and value<=.20:
                first.setdefault('first_front20cm',t-t0)
                if landmark.state=='post_s_candidate':first.setdefault('post_s_front20cm',t-t0)
        if landmark.state!=previous:
            transitions.append(dict(at_s=t-t0,**landmark.report()))
            if landmark.state=='post_s_candidate':first.setdefault('post_s_candidate',t-t0)
            previous=landmark.state
    return dict(run=run.name,command_rows=len(commands),sonar_rows=len(sonar),
                transitions=transitions,first_cues_s=first,assumed_post_s=False,
                physical_position_verified=False,usable_for_control=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('runs',type=Path,nargs='+')
    for run in p.parse_args().runs:
        print(json.dumps(replay(run),allow_nan=False))
