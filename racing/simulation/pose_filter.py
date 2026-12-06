"""Offline pose hypotheses from nominal travel and timestamped sonar.
No hardware, map registration, camera input or live-control integration.
Distances are estimates, not odometry. Ray returns approximate echo geometry.
"""
from dataclasses import dataclass
import math
import random

from racing.interfaces import RangeStatus
from racing.simulation.geometry import ray_hit, world
from racing.simulation.measured_track import advance


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class Mount:
    x_m: float
    y_m: float
    yaw_rad: float


class PoseFilter:
    def __init__(self, track, mounts, start_pose, count=160, seed=42,
                 initial_xy=.04, initial_yaw=.10):
        if count < 20 or set(mounts) != {"left", "front", "right"}:
            raise ValueError("need >=20 particles and three mounts")
        self.track, self.mounts = track, dict(mounts)
        self.rng = random.Random(seed)
        self.count = count
        self.particles = [(start_pose[0]+self.rng.gauss(0,initial_xy),
                           start_pose[1]+self.rng.gauss(0,initial_xy),
                           wrap(start_pose[2]+self.rng.gauss(0,initial_yaw)),
                           self.rng.uniform(.65,1.35)) for _ in range(count)]
        self.weights = [1/count]*count
        self.now = None
        self.last_capture = {}
        self.evidence = {}
        self.rejected = 0
        self.accepted = 0

    def predict(self, now, speed_mps, steering_rad):
        """Previous applied command's nominal speed estimate, NOT actual speed."""
        if not all(math.isfinite(v) for v in (now,speed_mps,steering_rad)):
            raise ValueError("nonfinite motion input")
        if not 0<=speed_mps<=.4 or abs(steering_rad)>.38:
            raise ValueError("outside low-speed offline envelope")
        if self.now is None:
            self.now=now
            return
        dt=now-self.now
        if not 0<dt<=.25:
            raise ValueError("nonmonotonic time or excessive command gap")
        self.now=now
        updated=[]
        for x,y,h,scale in self.particles:
            if speed_mps>0:
                travel=max(0,speed_mps*scale*dt+self.rng.gauss(0,.02*math.sqrt(dt)))
                k=math.tan(steering_rad+self.rng.gauss(0,.025))/.18
                x,y,h=advance((x,y,h),travel,k)
                h+=self.rng.gauss(0,.04*math.sqrt(dt))
                scale=max(.4,min(1.6,scale+self.rng.gauss(0,.04*math.sqrt(dt))))
            updated.append((x,y,wrap(h),scale))
        self.particles=updated

    def expected(self, pose, sensor):
        m=self.mounts[sensor]
        origin=world((m.x_m,m.y_m),pose[:3])
        yaw=pose[2]+m.yaw_rad
        hit=ray_hit(origin,(math.cos(yaw),math.sin(yaw)),self.track.walls,1.)
        return None if hit is None or hit[1]<.25 else hit[0]

    def observe(self,sensor,sample):
        """Accept only once, at capture time (no delayed-pose approximation)."""
        if sensor not in self.mounts or self.now is None:
            raise ValueError("unknown sensor or no filter clock")
        t=sample.captured_at_s
        if abs(t-self.now)>1e-8 or t<=self.last_capture.get(sensor,-math.inf):
            return "timing_rejected"
        self.last_capture[sensor]=t
        self.evidence.pop(sensor,None)
        if sample.status!=RangeStatus.OK or not .02<=sample.distance_m<=1.:
            return "unavailable"
        value=sample.distance_m
        predictions=[self.expected(p,sensor) for p in self.particles]
        compatible=sum(w for w,d in zip(self.weights,predictions)
                       if d is not None and abs(d-value)<=.12)
        # Outlier mixture prevents one echo from annihilating every hypothesis.
        # If almost all hypotheses disagree, do not pretend resampling solves it.
        if compatible<.10:
            self.rejected+=1
            return "map_mismatch"
        likelihood=[.12+.88*math.exp(-.5*((d-value)/.05)**2)
                    if d is not None else .12 for d in predictions]
        weights=[w*l for w,l in zip(self.weights,likelihood)]
        total=sum(weights)
        self.weights=[w/total for w in weights]
        self.evidence[sensor]=t
        self.accepted+=1
        if 1/sum(w*w for w in self.weights)<self.count*.55:
            self.resample()
        return "accepted"

    def resample(self):
        # Systematic resampling, with small roughening only while moving via predict.
        start=self.rng.random()/self.count
        j=0
        acc=self.weights[0]
        selected=[]
        for i in range(self.count):
            u=start+i/self.count
            while u>acc and j<self.count-1:
                j+=1
                acc+=self.weights[j]
            selected.append(self.particles[j])
        self.particles=selected
        self.weights=[1/self.count]*self.count

    def report(self):
        if self.now is None:
            raise ValueError("no filter clock")
        w=self.weights
        x=sum(a*p[0] for a,p in zip(w,self.particles))
        y=sum(a*p[1] for a,p in zip(w,self.particles))
        h=math.atan2(sum(a*math.sin(p[2]) for a,p in zip(w,self.particles)),
                     sum(a*math.cos(p[2]) for a,p in zip(w,self.particles)))
        spread=math.sqrt(sum(a*((p[0]-x)**2+(p[1]-y)**2)
                             for a,p in zip(w,self.particles)))
        yaw_spread=math.sqrt(sum(a*wrap(p[2]-h)**2 for a,p in zip(w,self.particles)))
        recent=sum(0<=self.now-t<=.20 for t in self.evidence.values())
        s,d=self.track.project((x,y))
        nominal=recent>=2 and spread<=.12 and yaw_spread<=.20 and d<self.track.width/2
        return dict(x_m=x,y_m=y,yaw_rad=h,progress_m=s,position_spread_m=spread,
                    yaw_spread_rad=yaw_spread,recent_channels=recent,
                    accepted=self.accepted,rejected=self.rejected,
                    nominal_hypothesis=nominal,metric_position_verified=False,
                    usable_for_control=False)
