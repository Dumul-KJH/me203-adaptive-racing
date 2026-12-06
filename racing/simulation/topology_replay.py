"""Replay optical-flow turn hypotheses and sonar approach cues, offline.

Requires OpenCV and NumPy for video. Thresholds fitted on one hand-pushed lap.
Partial-run registration is explicitly an externally supplied hypothesis.
Never writes raw video or logs to the repository; never drives the car.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from dataclasses import asdict

from racing.simulation.track_topology import TurnDetector,Topology,ApproachCue


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def turn_events(run,frames):
    import cv2
    import numpy as np
    detector=TurnDetector()
    cap=cv2.VideoCapture(str(run/'video.mp4'))
    prev=None
    prev_t=None
    events=[]
    focal=120/math.tan(math.radians(41.4/2))
    t0=float(frames[0]['captured_at_s'])
    try:
        for i,row in enumerate(frames):
            ok,raw=cap.read()
            if not ok or int(row['video_index'])!=i:
                raise ValueError('video/frame index mismatch')
            if i%3:
                continue
            now=float(row['captured_at_s'])-t0
            gray=cv2.cvtColor(cv2.rotate(cv2.resize(raw,(320,240)),cv2.ROTATE_180),cv2.COLOR_BGR2GRAY)
            if prev is not None:
                mask=np.zeros_like(prev);mask[:85]=255
                pts=cv2.goodFeaturesToTrack(prev,100,.01,5,mask=mask)
                if pts is not None:
                    nxt,st,err=cv2.calcOpticalFlowPyrLK(prev,gray,pts,None)
                    if nxt is not None:
                        keep=(st.ravel()==1)&(err.ravel()<25)
                        a,b=pts.reshape(-1,2)[keep],nxt.reshape(-1,2)[keep]
                        if len(a)>5:
                            delta=b-a
                            dx=float(np.median(delta[:,0]))
                            dy=float(np.median(delta[:,1]))
                            mad=float(np.median(abs(delta[:,0]-dx)))
                            shift=float(np.median(np.arctan((b[:,0]-160)/focal)-np.arctan((a[:,0]-160)/focal)))
                            event=detector.feed(now,now-prev_t,shift,len(a)>=12 and mad<12 and abs(dy)<15)
                            if event is not None:
                                events.append((now+t0,event))
            prev,prev_t=gray,now
        if cap.read()[0]:
            raise ValueError('extra video frames')
    finally:
        cap.release()
    return events,detector.bad


def replay(run,known_start=False,assume_post_s_after=None):
    frames_all=rows(run/'frames.csv')
    frames=sorted((r for r in frames_all if r['video_index'] and r['dropped']=='0'),
                  key=lambda r:int(r['video_index']))
    if not frames:
        raise ValueError('no saved frames')
    t0=float(frames_all[0]['captured_at_s'])
    events,bad=turn_events(run,frames)
    topo=Topology(known_start=known_start)
    cue=ApproachCue()
    hypotheses=[]
    for at,event in events:
        topo.accept(event)
        hypotheses.append(dict(detected_s=at-t0,**asdict(event),**topo.report()))
    j=0
    post=False
    first={}
    for r in rows(run/'ultrasonic.csv'):
        now=float(r['read_end_s'])
        while j<len(hypotheses) and hypotheses[j]['detected_s']<=now-t0:
            updated=hypotheses[j]['post_s_candidate']
            if updated and not post:
                cue=ApproachCue()
            post=updated
            j+=1
        if assume_post_s_after is not None:
            post=now-t0>=assume_post_s_after
        if not post:
            continue
        d=float(r['distance_m']) if r['distance_m'] else None
        h=cue.feed(now,r['sensor'],float(r['captured_at_s']),r['status'],d,post)
        for name in ('prepare','corroborated'):
            if h[name] and name not in first:
                first[name]=now-t0
        if r['sensor']=='front' and r['status']=='ok' and d is not None and d<=.20 and 'front20cm' not in first:
            first['front20cm']=now-t0
    return dict(run=run.name,frames=len(frames),rejected_flow_pairs=bad,
                known_start_hypothesis=known_start,assumed_post_s_after_s=assume_post_s_after,
                events=hypotheses,first_cues_s=first,final_topology=topo.report(),usable_for_control=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    p.add_argument('--known-start',action='store_true')
    p.add_argument('--assume-post-s-after',type=float)
    args=p.parse_args()
    if args.assume_post_s_after is not None and (not math.isfinite(args.assume_post_s_after) or args.assume_post_s_after<0):
        p.error('invalid post-S time')
    print(json.dumps(replay(args.run,args.known_start,args.assume_post_s_after),allow_nan=False))
