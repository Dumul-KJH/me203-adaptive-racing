"""Offline reference-frame retrieval, not metric localization or live control.

Reference time identifies a frame in a hand-pushed lap, never distance or a
steering command. Fresh in-range sonar is corroboration, not free-space proof.
"""
import argparse
import csv
import json
from pathlib import Path

import math


def descriptor(raw):
    import cv2
    import numpy as np
    image = cv2.resize(cv2.rotate(raw, cv2.ROTATE_180), (160, 120),
                       interpolation=cv2.INTER_AREA)
    gray = cv2.createCLAHE(2, (5, 4)).apply(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))[:90]
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1)
    mag, angle = cv2.cartToPolar(gx, gy, angleInDegrees=True)
    hist = []
    for y in range(0, 90, 15):
        for x in range(0, 160, 20):
            a = (angle[y:y+15, x:x+20].ravel()/45).astype(int) % 8
            h = np.bincount(a, weights=mag[y:y+15, x:x+20].ravel(), minlength=8)
            hist.extend(h/(np.linalg.norm(h)+200))
    def unit(v):
        return v/max(np.linalg.norm(v), 1e-6)
    g = cv2.resize(gray, (20, 12)).astype(float).ravel()
    b, green, r = cv2.split(image[:75].astype(float))
    red = cv2.resize(np.maximum(0, r-np.maximum(b, green)-15), (20, 10)).ravel()
    return np.r_[.75*unit(np.array(hist)), .55*unit(g-g.mean()), .35*unit(red)].astype(np.float32)


def sonar_at(rows, captured, max_age=.15, max_range=1.):
    """Latest completed read per sensor; a newer invalid read masks an older OK."""
    result = []
    for sensor in ('left', 'front', 'right'):
        row = next((r for r in reversed(rows) if r['sensor']==sensor
                    and float(r['read_end_s'])<=captured), None)
        if row is None or row['status']!='ok':
            result.append(None)
            continue
        value, age = float(row['distance_m']), captured-float(row['captured_at_s'])
        result.append(value if 0<=age<=max_age and 0<value<=max_range else None)
    return result


def read_run(run):
    import cv2
    import numpy as np
    with (run/'frames.csv').open(newline='') as f:
        frames = sorted((r for r in csv.DictReader(f) if r['video_index'] and r['dropped']=='0'),
                        key=lambda r:int(r['video_index']))
    with (run/'ultrasonic.csv').open(newline='') as f:
        sonar = sorted(csv.DictReader(f), key=lambda r:float(r['read_end_s']))
    if not frames:
        raise ValueError('no saved video frames')
    cap = cv2.VideoCapture(str(run/'video.mp4'))
    features, times, ranges = [], [], []
    t0 = float(frames[0]['captured_at_s'])
    j = 0
    try:
        for i,row in enumerate(frames):
            ok,raw = cap.read()
            if not ok or int(row['video_index'])!=i:
                raise ValueError('video/frame index mismatch')
            t = float(row['captured_at_s'])
            if times and t-t0<=times[-1]:
                raise ValueError('non-monotone frame times')
            while j<len(sonar) and float(sonar[j]['read_end_s'])<=t:
                j+=1
            features.append(descriptor(raw))
            times.append(t-t0)
            ranges.append(sonar_at(sonar[max(0,j-24):j],t))
        if cap.read()[0]:
            raise ValueError('video has unindexed extra frames')
    finally:
        cap.release()
    return np.array(times),np.array(features),np.array(ranges,dtype=float)


def match(times, features, ranges, query, query_ranges, max_visual=.60, gap=.04):
    import numpy as np
    distance = np.linalg.norm(features-query,axis=1)
    common = np.isfinite(ranges)&np.isfinite(query_ranges)
    count = common.sum(axis=1)
    error = np.where(common,np.abs(ranges-query_ranges),0).sum(axis=1)/np.maximum(count,1)
    # Sonar cannot rescue a visually incompatible match. Unknown evidence receives no bonus.
    score = distance + .35*np.where(count>=2,np.minimum(error,.5),.5)
    best = int(np.argmin(score))
    far = np.abs(times-times[best])>4.
    separation = float(np.min(score[far])-score[best]) if far.any() else 0.
    reason = ('visual_mismatch' if distance[best]>max_visual else
              'sonar_insufficient' if count[best]<2 else
              'sonar_mismatch' if error[best]>.20 else
              'ambiguous' if separation<gap else 'nominal_match')
    return dict(reference_s=float(times[best]),visual_distance=float(distance[best]),
                score_gap=separation,sonar_pairs=int(count[best]),
                sonar_error_m=float(error[best]) if count[best] else None,reason=reason)


class Agreement:
    """Three adjacent distinct frames must agree; this is not a position filter."""
    def __init__(self):
        self.history=[]

    def update(self,t,result):
        if not math.isfinite(t) or result['reason']!='nominal_match':
            self.history=[]
            return None
        ref=result['reference_s']
        if self.history and (t<=self.history[-1][0] or t-self.history[-1][0]>.25):
            self.history=[]
        self.history=(self.history+[(t,ref)])[-3:]
        if len(self.history)==3 and max(r for _,r in self.history)-min(r for _,r in self.history)<=4.:
            return ref
        return None


def replay(reference,queries):
    import numpy as np
    t,f,s=read_run(reference)
    indices=np.arange(0,len(t),5)
    for run in queries:
        qt,qf,qs=read_run(run)
        agree=Agreement()
        for now,feature,sonar in zip(qt,qf,qs):
            r=match(t[indices],f[indices],s[indices],feature,sonar)
            yield dict(run=run.name,query_s=float(now),**r,
                       agreed_reference_s=agree.update(now,r),metric_position_verified=False)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('reference',type=Path)
    ap.add_argument('queries',type=Path,nargs='+')
    args=ap.parse_args()
    for r in replay(args.reference,args.queries):
        print(json.dumps(r,allow_nan=False))


if __name__=='__main__':main()
