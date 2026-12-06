"""Offline segment-anchored raceline reference and shadow replay.

No actuator imports, no drive mode. Model coordinates and PWM travel are
hypotheses; baseline turn states are proxy landmarks, not measured poses.
Fit only on a separate training archive; never fit on the validation run.
"""
import argparse
import csv
import io
import json
import math
import statistics
import tarfile
from collections import Counter, defaultdict
from pathlib import Path

from racing.simulation.measured_track import Dimensions, length, samples, segments, simulator_track
from racing.simulation.geometry import ray_hit, world

# 48-knot solution from the offline 0.42 m effective-width scenario,
# 0.05 m requested footprint margin. Reconstructed and checked at generation.
SEED42 = (.00570526,-.04339764,-.05792497,-.01808209,.06310298,.06866862,
          .00135934,-.03672370,-.03261287,.00712176,-.00120467,.00033426,
          -.00009675,.00005274,-.00011421,.00040410,-.00150218,-.02997097,
          -.05048334,.00780429,.06336421,.05047251,-.02101824,-.02707052,
          .00583529,.00039574,-.02986591,-.05125002,.00642456,.06931112,
          .06070877,-.01366483,-.04800791,-.05394399,.01883894,.07035079,
          .05294027,-.04891792,-.07388463,-.04170050,-.02339662,-.04756098,
          -.06393822,-.06895798,-.07171338,-.05019119,.03347451,.05254330)
# Independently optimized 0.075 m footprint margin; same 42 cm width and
# 48-knot periodic spline. Generation still verifies dense geometry.
SEED42_ROBUST = (0.0183403557,-0.0242480436,-0.0385379625,-0.0279566526,
    0.0360825301,0.0473044546,0.0080465148,-0.0007628997,-0.0200770336,
    0.0022363260,0.0000861223,-0.0000048082,-0.0000321058,0.0001332316,
    -0.0005008207,0.0018700510,-0.0069793834,-0.0256885330,-0.0371325914,
    -0.0000768209,0.0455025043,0.0394638706,-0.0105789670,-0.0188772611,
    0.0067556818,-0.0114015039,-0.0274106583,-0.0389078886,-0.0062501446,
    0.0443905214,0.0413619128,-0.0072330205,-0.0206465710,-0.0347903655,
    0.0064048051,0.0453194698,0.0354478137,-0.0339524135,-0.0487427981,
    -0.0260698737,-0.0294289148,-0.0409354453,-0.0418305996,-0.0447633766,
    -0.0379065798,-0.0365949818,0.0260767458,0.0482085720)
NAMES = ("left", "front", "right")
MOUNTS = ((.240,.065,math.pi/3),(.261,0.,0.),(.240,-.065,-math.pi/3))
LIMIT = .3844
RIGHT_LIMIT = .4049
WHEELBASE = .18


def speed(duty):
    # Provisional motion estimates, not wheel odometry or speed bounds.
    points=((0.,0.),(25.,.2387),(30.,.317),(80.,1.10),(100.,1.45))
    if not math.isfinite(duty) or not 0<=duty<=100:
        raise ValueError("invalid applied duty")
    for (a,x),(b,y) in zip(points,points[1:]):
        if duty<=b:
            return x+(y-x)*(duty-a)/(b-a)
    return points[-1][1]


def phase_bounds(d):
    starts={}
    pos=0.
    for seg in segments(d):
        if seg.label.startswith("C"):
            starts[int(seg.label[1:])]=(pos,pos+seg.length)
        pos+=seg.length
    bounds={}
    for corner,(a,b) in starts.items():
        nxt=starts[corner%6+1][0]
        if nxt<b-1e-8:
            nxt+=pos
        bounds[(corner,"turn")]=(a,b)
        bounds[(corner,"after")]=(b,max(b,nxt))
    return bounds


def generate(width=.42, margin=.05, optimize=False):
    # SciPy is needed only for offline generation, not shadow replay.
    import numpy as np
    from scipy.interpolate import CubicSpline
    from scipy.spatial import cKDTree
    d=Dimensions(width=width)
    total=length(d)
    left_radius=WHEELBASE/math.tan(LIMIT)
    right_radius=WHEELBASE/math.tan(RIGHT_LIMIT)
    if optimize:
        from racing.simulation.min_curvature import optimize as solve
        result=solve(d,left_radius,right_radius,knots=48,margin=margin,maxiter=150)
        if not result["solver_success"] or not result["candidate"]["sampled_conditions_met"]:
            raise ValueError("optimizer did not produce a verified sampled candidate")
        offsets=np.asarray(result["knot_offsets_m"])
    else:
        if abs(width-.42)>1e-9:
            raise ValueError("cached seeds require width .42; use --optimize")
        if abs(margin-.05)<=1e-9:
            offsets=np.asarray(SEED42)
        elif abs(margin-.075)<=1e-9:
            offsets=np.asarray(SEED42_ROBUST)
        else:
            raise ValueError("cached margins .05 or .075; use --optimize")
    # Match the existing optimizer's node sampling exactly.
    stride=max(1,math.ceil(total/(48*.08)))
    nodes=np.asarray([p[:3] for p in samples(d,total/(48*stride-.01))[::stride]])
    if len(nodes)!=len(offsets):
        raise ValueError("unexpected spline nodes")
    points=nodes[:,:2]+offsets[:,None]*np.c_[-np.sin(nodes[:,2]),np.cos(nodes[:,2])]
    spline=CubicSpline(np.linspace(0,total,49),np.vstack((points,points[0])),bc_type="periodic")
    n=math.ceil(total/.01)
    s=np.linspace(0,total,n,endpoint=False)
    xy,v,a=spline(s),spline(s,1),spline(s,2)
    norm=np.linalg.norm(v,axis=1)
    k=(v[:,0]*a[:,1]-v[:,1]*a[:,0])/norm**3
    tangent=v/norm[:,None]
    yaw=np.arctan2(v[:,1],v[:,0])
    disks=xy[:,None,:]+(-.04+(np.arange(5)+.5)*.31/5)[None,:,None]*tangent[:,None,:]
    cloud=np.asarray([p[:2] for p in samples(d,.005)])
    gaps=width/2-math.hypot(.31/10,.075)-cKDTree(cloud).query(disks)[0]
    ratio=max(float(k.max())*left_radius,float(-k.min())*right_radius)
    if not (np.isfinite(k).all() and gaps.min()>=margin and ratio<=1):
        raise ValueError("reference violates sampled footprint or steering constraint")
    track=simulator_track(d)
    rows=[]
    for i in range(n):
        pose=(*xy[i],yaw[i])
        rays=[]
        for x,y,angle in MOUNTS:
            hit=ray_hit(world((x,y),pose),(math.cos(yaw[i]+angle),math.sin(yaw[i]+angle)),track.walls,1.)
            rays.append(hit[0] if hit and hit[0]>0 and hit[1]>=.35 else None)
        rows.append(dict(s_m=float(s[i]),x_m=float(xy[i,0]),y_m=float(xy[i,1]),
                         yaw_rad=float(yaw[i]),curvature=float(k[i]),
                         steering_rad=math.atan(WHEELBASE*float(k[i])),
                         left_m=rays[0],front_m=rays[1],right_m=rays[2]))
    return dict(schema=1,advisory_only=True,width_m=width,center_length_m=total,
                length_m=float(np.linalg.norm(np.roll(xy,-1,axis=0)-xy,axis=1).sum()),
                sampled_clearance_m=float(gaps.min()),steering_ratio=ratio,
                phase_bounds={f"{c}:{p}":list(ab) for (c,p),ab in phase_bounds(d).items()},
                rows=rows)


class PhaseTracker:
    """Synchronize on a unique observed right turn; reanchor each transition.

    Lost or contradictory sequence invalidates the estimate. A later right
    landmark may reacquire. No unobserved transition is invented by distance.
    """
    def __init__(self):
        self.corner=None
        self.phase=None
        self.turn=0
        self.now=None
        self.duty=0.
        self.travel=0.

    def feed(self,now,duty,turn):
        if turn not in (-1,0,1) or not math.isfinite(now):
            raise ValueError("invalid landmark or time")
        speed(duty)
        previous=self.key
        completed=None
        if self.now is not None:
            dt=now-self.now
            if not 0<dt<=.15:
                self.corner=self.phase=None
                self.travel=0.
                previous=None
            else:
                self.travel+=speed(self.duty)*dt
        if turn!=self.turn:
            if previous is not None:
                completed=(previous,self.travel)
            if turn==-1:
                if self.corner not in (None,4):
                    completed=None
                self.corner,self.phase=5,"turn"
            elif turn==1:
                if self.corner in (1,2,3,5,6):
                    self.corner=self.corner%6+1
                    self.phase="turn"
                else:
                    self.corner=self.phase=None
                    completed=None
            elif self.corner is not None:
                self.phase="after"
            self.travel=0.
        self.now,self.duty,self.turn=now,duty,turn
        return completed

    @property
    def key(self):
        return f"{self.corner}:{self.phase}" if self.corner is not None else None


def read_archive(path):
    with tarfile.open(path,"r:gz") as archive:
        def member(name):
            matches=[m for m in archive.getmembers() if m.isfile() and m.name.split("/")[-1]==name]
            if len(matches)!=1 or matches[0].size>64*1024*1024:
                raise ValueError("missing, ambiguous or oversized "+name)
            return archive.extractfile(matches[0]).read().decode()
        meta=json.loads(member("config.json"))
        summary=json.loads(member("summary.json"))
        if meta.get("dry") is not False or meta.get("tool")!="angled_race":
            raise ValueError("need actual angled drive")
        if summary.get("sync_errors") or any(summary.get("rows_dropped",{}).values()):
            raise ValueError("recording integrity error")
        controls=list(csv.DictReader(io.StringIO(member("control.csv"))))
        commands=list(csv.DictReader(io.StringIO(member("command.csv"))))
    if len(controls)!=len(commands) or not controls:
        raise ValueError("unaligned control/command streams")
    for c,a in zip(controls,commands):
        if c["phase"]!=a["phase"] or abs(float(c["t"])-float(a["t"]))>.05:
            raise ValueError("control/command timestamp mismatch")
        c["duty_applied"]=float(a["duty_applied"])
        c["wheel_expected_rad"]=float(a["wheel_expected_rad"])
        c["debug"]=json.loads(c["detail"])
    return controls


def fit(rows):
    tracker=PhaseTracker()
    groups=defaultdict(list)
    for row in rows:
        done=tracker.feed(float(row["now_s"]),row["duty_applied"],row["debug"]["turn_dir"])
        if done and done[1]>.05:
            groups[done[0]].append(done[1])
    return {key:statistics.median(values) for key,values in groups.items() if len(values)>=2}


def fresh(row,name,now):
    if row[name+"_status"]!="ok":
        return None
    value=float(row[name+"_m"])
    age=now-float(row[name+"_captured_at_s"])
    return value if 0<=age<=.18 and .04<=value<=1 else None


def advisory(reference,key,travel,model,row):
    if not key or key not in model or key not in reference["phase_bounds"]:
        return {"reason":"unsynchronized_or_untrained"}
    a,b=reference["phase_bounds"][key]
    expected=model[key]
    if b-a<.01 or expected<=.05 or travel>expected+.10:
        return {"reason":"ambiguous_phase"}
    progress=min(1.,max(0.,travel/expected))
    s=(a+(b-a)*progress)%reference["center_length_m"]
    ref=reference["rows"][round(s/reference["center_length_m"]*len(reference["rows"]))%len(reference["rows"])]
    now=float(row["now_s"])
    l,f,r=(fresh(row,name,now) for name in NAMES)
    rl,rr=ref["left_m"],ref["right_m"]
    result=dict(reason="range_unavailable",s_m=s,progress=progress,
                ref_steering_rad=ref["steering_rad"],ref_left_m=rl,ref_right_m=rr,
                advisory_steering_rad=None)
    # Compare two reliable side rays only; never invent a range for timeout.
    if any(v is None or not .09<v<=.30 for v in (l,r,rl,rr)):
        return result
    error=.539*((l-r)-(rl-rr))
    result["residual_m"]=error
    if abs(error)>.03:
        result["reason"]="large_residual"
        return result
    if f is None or f<=.55 or row["debug"].get("near_wall") or float(row["motor_pwm"])<=0:
        result["reason"]="front_or_stop_gate"
        return result
    correction=max(-.08,min(.08,3*error))
    result.update(reason="advisory_only",
                  advisory_steering_rad=max(-RIGHT_LIMIT,min(LIMIT,ref["steering_rad"]+correction)))
    return result


def replay(reference,model,rows,trace=None):
    tracker=PhaseTracker()
    counts=Counter()
    errors=[]
    residuals=[]
    for row in rows:
        done=tracker.feed(float(row["now_s"]),row["duty_applied"],row["debug"]["turn_dir"])
        if done and done[0] in model:
            errors.append(abs(done[1]-model[done[0]]))
        out=advisory(reference,tracker.key,tracker.travel,model,row)
        counts[out["reason"]]+=1
        if "residual_m" in out:
            residuals.append(abs(out["residual_m"]))
        if trace is not None:
            trace.write(json.dumps(dict(now_s=float(row["now_s"]),phase=tracker.key,
                                        travel_m=tracker.travel,**out),allow_nan=False)+"\n")
    return dict(advisory_only=True,rows=len(rows),counts=dict(counts),
                completed_phases=len(errors),phase_distance_mae_m=statistics.mean(errors) if errors else None,
                residual_median_m=statistics.median(residuals) if residuals else None,
                physical_pose_verified=False,actuation_enabled=False)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    sub=ap.add_subparsers(dest="action",required=True)
    g=sub.add_parser("generate")
    g.add_argument("--output",type=Path,required=True)
    g.add_argument("--width",type=float,default=.42)
    g.add_argument("--margin",type=float,default=.05)
    g.add_argument("--optimize",action="store_true")
    r=sub.add_parser("replay")
    r.add_argument("--reference",type=Path,required=True)
    r.add_argument("--train",type=Path,required=True)
    r.add_argument("--validate",type=Path,required=True)
    r.add_argument("--trace",type=Path)
    args=ap.parse_args(argv)
    if args.action=="generate":
        ref=generate(args.width,args.margin,args.optimize)
        with args.output.open("x") as out:
            json.dump(ref,out,allow_nan=False)
        print(json.dumps({k:v for k,v in ref.items() if k!="rows"},allow_nan=False))
    else:
        if args.train.resolve()==args.validate.resolve():
            ap.error("train and validation must differ")
        ref=json.loads(args.reference.read_text())
        model=fit(read_archive(args.train))
        if args.trace:
            with args.trace.open("x") as out:
                result=replay(ref,model,read_archive(args.validate),out)
        else:
            result=replay(ref,model,read_archive(args.validate))
        print(json.dumps(dict(training_phase_m=model,**result),allow_nan=False))


if __name__=="__main__":
    main()
