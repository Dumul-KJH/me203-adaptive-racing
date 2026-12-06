"""Experimental local arc selection, offline only.

Uses only timestamped local camera geometry and sonar. No map, position oracle,
GPIO, or actuator. A clear candidate means clearance to nominal observed points
only; unknown space, echo errors and camera projection errors are not certified.
The strict front-echo policy intentionally differs from the field supervisor.
"""
import math
from racing.interfaces import ControlCommand, STOP_REQUEST
from racing.control.pure_pursuit import lookahead_point
from racing.field.arc_candidates import Geometry, evaluate, pose_on_arc
from racing.simulation.geometry import point_segment

BODY=Geometry(.18,.27,.04,.075)
MOUNTS={"left":(.18,.075,math.pi/2),"front":(.261,0.,0.),"right":(.18,-.075,-math.pi/2)}
LEFT_K=1/.5475
RIGHT_K=1/.465


class LocalArcController:
    def __init__(self, mode="arc", *, execution="offline"):
        if mode not in ("arc","pursuit") or execution!="offline":
            raise ValueError("offline local comparison only")
        self.mode=mode
        self.last_time=None
        self.last_steer=0.
        self.last_reason="reset"
        self.last_candidate=None

    def stop(self,reason):
        self.last_reason=reason
        self.last_steer=0.
        self.last_candidate=None
        return STOP_REQUEST

    def path_options(self,track,now):
        path=track.centerline
        if len(path)<3 or any(x<=0 for x,y in path):
            raise ValueError("short_path")
        return path,lookahead_point(path,.16),lookahead_point(path,.35),.16,.35,now-track.captured_at_s,(),0.

    def step(self,sensors,track,now):
        if not math.isfinite(now) or (self.last_time is not None and
                not 0<now-self.last_time<=.25):
            return self.stop("clock")
        self.last_time=now
        if not track.fresh(now,.15) or track.confidence<.3:
            return self.stop("camera_unavailable")
        good={}
        for name in MOUNTS:
            s=getattr(sensors,name)
            if s.fresh(now,.15) and .02<=s.distance_m<=1.:
                good[name]=s
        if "front" not in good:
            return self.stop("front_unknown")
        if good["front"].distance_m-.4*(now-good["front"].captured_at_s)<=.20:
            return self.stop("front_stop")
        if any(good[n].distance_m<.03 for n in ("left","right") if n in good):
            return self.stop("side_stop")
        if not any(n in good for n in ("left","right")):
            return self.stop("side_unknown")

        try:
            path,near,target,near_r,target_r,source_age,extra_hits,extra_margin=self.path_options(track,now)
        except ValueError:
            return self.stop("short_path")
        hits=[]
        for n,s in good.items():
            x,y,yaw=MOUNTS[n]
            hits.append((x+s.distance_m*math.cos(yaw),y+s.distance_m*math.sin(yaw)))
        hits.extend(track.left_boundary)
        hits.extend(track.right_boundary)
        hits.extend(extra_hits)
        # Keep original capture age. Extra allowance is a heuristic, not an
        # echo/pose uncertainty bound. No TIMEOUT is interpreted as free space.
        margin=.015+extra_margin+.4*max([source_age,now-track.captured_at_s]+[now-s.captured_at_s for s in good.values()])
        pp=max(-RIGHT_K,min(LEFT_K,2*target[1]/(target_r**2)))
        if self.mode=="pursuit":
            candidates=[pp]
        else:
            candidates=sorted(set([pp,0.,math.tan(self.last_steer)/.18]+
                [LEFT_K*i/8 for i in range(1,9)]+[-RIGHT_K*i/8 for i in range(1,9)]))
        best=None
        edges=tuple(zip(path,path[1:]))
        for k in candidates:
            r=evaluate(BODY,k,hits,path,horizon=.25,step=.025)
            if r["observed_clearance_m"]<margin:
                continue
            a=pose_on_arc(near_r,k)
            b=pose_on_arc(target_r,k)
            # Compare to actual observed segments; never extend them.
            cross_error=min(point_segment(b[:2],u,v)[0] for u,v in edges)
            score=math.dist(a[:2],near)+math.dist(b[:2],target)+cross_error
            score+=.035*abs(r["steering_rad"]-self.last_steer)
            choice=(score,abs(k),k,r)
            if best is None or choice[:3]<best[:3]:
                best=choice
        if best is None:
            return self.stop("observed_arc_blocked")
        self.last_candidate=best[3]
        self.last_steer=best[3]["steering_rad"]
        self.last_reason="local_"+self.mode
        # PWM here is synthetic normalized command; not a Pi calibration.
        return ControlCommand(.30,self.last_steer)
