"""Offline finite racing-line search on the measured-track hypothesis.

Rear axle path, signed curvature, sampled footprint clearance. No GPIO,
controller integration or claim of continuous collision-free feasibility.
"""
import argparse
from dataclasses import asdict
import json
import math

from racing.simulation.measured_track import Dimensions, samples, variants


def smooth(values, radius):
    n = len(values)
    weights = [radius+1-abs(j) for j in range(-radius,radius+1)]
    denom = sum(weights)
    return [sum(w*values[(i+j-radius)%n] for j,w in enumerate(weights))/denom
            for i in range(n)]


def candidate(centre, bias, bend, window, ds):
    """Smooth offset in metres; negative offset is right of travel."""
    raw = [bias - bend * (1 if p[3]>0 else -1 if p[3]<0 else 0) for p in centre]
    offsets = smooth(raw, max(1, round(window/ds)))
    return [(p[0]-o*math.sin(p[2]), p[1]+o*math.cos(p[2]))
            for p,o in zip(centre, offsets)]


def path_geometry(path):
    out = []
    for i,b in enumerate(path):
        a,c = path[i-1], path[(i+1)%len(path)]
        u=(b[0]-a[0],b[1]-a[1]); v=(c[0]-b[0],c[1]-b[1])
        chord=(c[0]-a[0],c[1]-a[1])
        denom=math.hypot(*u)*math.hypot(*v)*math.hypot(*chord)
        if denom < 1e-12:
            raise ValueError("degenerate candidate")
        k=2*(u[0]*v[1]-u[1]*v[0])/denom
        out.append((math.atan2(chord[1],chord[0]), k, math.hypot(*v)))
    return out


class CentreIndex:
    """Nearest sampled centre point upper-bounds distance to continuous curve."""
    def __init__(self, centre, cell=.25):
        self.cell=cell
        self.grid={}
        for x,y,*_ in centre:
            self.grid.setdefault(self.key(x,y), []).append((x,y))

    def key(self,x,y):
        return math.floor(x/self.cell),math.floor(y/self.cell)

    def near(self,x,y):
        a,b=self.key(x,y)
        return math.sqrt(min(((x-u)**2+(y-v)**2
                    for i in range(a-2,a+3) for j in range(b-2,b+3)
                    for u,v in self.grid.get((i,j),())), default=math.inf))


def assess(path, index, width, left_radius=.5475, right_radius=.465,
           front=.27, rear=.04, half_width=.075, margin=.02):
    """Five overlapping disks cover rectangle at each sampled path pose.

    In the ideal constant-width tube, half-width minus nearest sampled
    centre distance minus disk radius is a conservative per-pose bound.
    No inter-sample, tracking-error, dynamic or real-wall guarantee.
    """
    geometry=path_geometry(path)
    disk_count=5
    slab=(front+rear)/disk_count
    disk_radius=math.hypot(slab/2,half_width)
    offsets=[-rear+(i+.5)*slab for i in range(disk_count)]
    clearance=math.inf
    left=max(0.,max(k for _,k,_ in geometry))
    right=max(0.,max(-k for _,k,_ in geometry))
    for (x,y),(yaw,_,_) in zip(path,geometry):
        c,s=math.cos(yaw),math.sin(yaw)
        for o in offsets:
            clearance=min(clearance,width/2-disk_radius-index.near(x+o*c,y+o*s))
    ratio=max(left*left_radius,right*right_radius)
    return dict(length_m=sum(ds for _,_,ds in geometry),
                max_left_curvature=left,max_right_curvature=right,
                steering_limit_ratio=ratio, sampled_clearance_m=clearance if math.isfinite(clearance) else None,
                sampled_conditions_met=ratio<=1 and clearance>=margin)


def search(d, step=.025, left_radius=.5475, right_radius=.465):
    centre=samples(d,step)
    ds=sum(math.dist(a[:2],b[:2]) for a,b in zip(centre,centre[1:]+centre[:1]))/len(centre)
    index=CentreIndex(centre)
    results=[]
    for bias in (0.,-.04,-.08,-.12,.04):
        for bend in (0.,.04,.08,.12):
            for window in (.15,.30,.50):
                if abs(bias)+bend > .16:
                    continue
                path=candidate(centre,bias,bend,window,ds)
                metrics=assess(path,index,d.width,left_radius,right_radius)
                results.append(dict(bias_m=bias,bend_m=bend,window_m=window,**metrics))
    # Rank infeasible candidates for diagnosis only, never export them as commands.
    def score(r):
        clearance=r["sampled_clearance_m"]
        if clearance is None:
            return (2,math.inf)
        violation=max(0.,r["steering_limit_ratio"]-1)+max(0.,.02-clearance)/.10
        return (0 if r["sampled_conditions_met"] else 1,violation if violation else r["length_m"])
    results.sort(key=score)
    return {"dimensions":asdict(d),"candidate_count":len(results),
            "sampled_pass_count":sum(r["sampled_conditions_met"] for r in results),
            "best_diagnostic":results[0],"candidates":results,
            "continuous_feasibility_verified":False}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--variants",type=int,default=0,help="illustrative stress cases")
    args=ap.parse_args()
    if not 0<=args.variants<=30:
        ap.error("variants in [0,30]")
    d=Dimensions()
    for i,trial in enumerate((d,)+variants(d,args.variants)):
        result=search(trial)
        result["case"]=i
        print(json.dumps(result,allow_nan=False))


if __name__=="__main__":
    main()
