"""Offline-only short-memory local path selection.

Motion is command-derived nominal travel, not measured odometry. Older
frames retain their capture times. Never concatenate paths or extrapolate
unseen segments. No stale-camera or front-range fallback.
"""
from collections import deque
import math

from racing.control.pure_pursuit import lookahead_point
from racing.field.arc_candidates import pose_on_arc
from racing.simulation.geometry import point_segment
from racing.simulation.local_arc_control import LocalArcController


def transform(points, old, new):
    """Re-express a previously observed point in the current rear-axle frame."""
    co,so=math.cos(old[2]),math.sin(old[2])
    cn,sn=math.cos(new[2]),math.sin(new[2])
    out=[]
    for x,y in points:
        dx=old[0]+co*x-so*y-new[0]
        dy=old[1]+so*x+co*y-new[1]
        out.append((cn*dx+sn*dy,-sn*dx+cn*dy))
    return tuple(out)


def targets(path):
    if len(path)<3 or any(x<=0 for x,y in path):
        raise ValueError("short_path")
    if any(not .001<=math.dist(a,b)<=.16 for a,b in zip(path,path[1:])):
        raise ValueError("discontinuous_path")
    first=math.hypot(*path[0])
    if first>.22:
        raise ValueError("unobserved_near_path")
    near_r=max(.16,first)
    near=lookahead_point(path,near_r)
    for r in (.35,.30,.25,.40,.45,.50,.55):
        if r<near_r+.04:
            continue
        try:
            return near,lookahead_point(path,r),near_r,r
        except ValueError:
            continue
    raise ValueError("short_path")


def agrees(old,current):
    """Require overlap of at least two new points, without inventing a join."""
    if len(current)<2 or len(old)<3:
        return False
    edges=list(zip(old,old[1:]))
    a=min(math.hypot(*p) for p in old)
    b=max(math.hypot(*p) for p in old)
    overlap=[p for p in current if a+.01<=math.hypot(*p)<=b-.01]
    return len(overlap)>=2 and all(min(point_segment(p,u,v)[0] for u,v in edges)<=.04 for p in overlap)


class TemporalArcController(LocalArcController):
    def __init__(self, memory=True):
        super().__init__("arc")
        self.memory=memory
        self.poses=deque()
        self.frames=deque()
        self.motion_time=None
        self.pose=(0.,0.,0.)
        self.path_source=None
        self.source_counts={"current":0,"memory":0}

    def pose_at(self,t):
        for (a,p),(b,q) in zip(self.poses,list(self.poses)[1:]):
            if a<=t<=b:
                u=(t-a)/(b-a)
                return tuple(x+u*(y-x) for x,y in zip(p,q))
        if self.poses and abs(t-self.poses[-1][0])<=1e-8:
            return self.poses[-1][1]
        return None

    def step(self,sensors,track,now,*,nominal_speed=0.,applied_steer=0.):
        self.path_source=None
        if not all(math.isfinite(v) for v in (now,nominal_speed,applied_steer)) or not 0<=nominal_speed<=.4 or abs(applied_steer)>.38:
            self.frames.clear()
            self.poses.clear()
            self.motion_time=None
            return self.stop("motion_invalid")
        if self.motion_time is not None:
            dt=now-self.motion_time
            if not 0<dt<=.25:
                self.frames.clear()
                self.poses.clear()
                self.motion_time=None
                return self.stop("motion_gap")
            x,y,h=pose_on_arc(nominal_speed*dt,math.tan(applied_steer)/.18)
            a,b,c=self.pose
            self.pose=(a+math.cos(c)*x-math.sin(c)*y,
                       b+math.sin(c)*x+math.cos(c)*y,c+h)
        self.motion_time=now
        self.poses.append((now,self.pose))
        while self.poses and now-self.poses[0][0]>.5:
            self.poses.popleft()
        while self.frames and now-self.frames[0].captured_at_s>.25:
            self.frames.popleft()
        # Only distinct, fresh and valid raw frames enter memory.
        if track.fresh(now,.15) and track.confidence>=.3:
            if not self.frames or track.captured_at_s>self.frames[-1].captured_at_s:
                self.frames.append(track)
            elif track.captured_at_s<self.frames[-1].captured_at_s:
                self.frames.clear()
                return self.stop("camera_time_regression")
        result=super().step(sensors,track,now)
        if result.motor_pwm>0 and self.path_source:
            self.source_counts[self.path_source]+=1
        return result

    def path_options(self,track,now):
        current=track.centerline
        try:
            near,target,nr,tr=targets(current)
        except ValueError:
            pass
        else:
            self.path_source="current"
            return current,near,target,nr,tr,now-track.captured_at_s,(),0.
        if not self.memory:
            raise ValueError("short_path")
        # Transform BOTH paths into the current nominal motion frame before
        # comparing. A capture before the known motion history is unusable.
        cp=self.pose_at(track.captured_at_s)
        if cp is None:
            raise ValueError("no_current_pose")
        current=transform(current,cp,self.pose)
        for frame in reversed(self.frames):
            age=now-frame.captured_at_s
            if frame.captured_at_s>=track.captured_at_s or not 0<=age<=.25:
                continue
            old=self.pose_at(frame.captured_at_s)
            if old is None:
                continue
            path=tuple(p for p in transform(frame.centerline,old,self.pose) if p[0]>0)
            if not agrees(path,current):
                continue
            try:
                near,target,nr,tr=targets(path)
            except ValueError:
                continue
            self.path_source="memory"
            walls=transform(frame.left_boundary+frame.right_boundary,old,self.pose)
            return path,near,target,nr,tr,age,walls,.02
        raise ValueError("short_path")
