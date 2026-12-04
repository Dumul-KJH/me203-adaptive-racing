"""Offline integration of the existing field fusion controller and topology hint.

No actuator, no true pose, no permission to drive. The independent existing
supervisor remains outside this wrapper. Applied commands must be reported by
the caller AFTER supervision and duty mapping; proposals are not odometry.
"""
from dataclasses import dataclass, asdict
import math

from racing.interfaces import ControlCommand
from racing.fusion.controller import FusionController
from racing.simulation.s_landmark import SLandmark
from racing.simulation.track_topology import ApproachCue


@dataclass(frozen=True)
class StrategyConfig:
    # Initial engineering hypotheses, to fit on real runs, not simulator optimum.
    scope: str = "post_s"
    right_bias_m: float = .03
    approach_m: float = .65
    turn_angle_rad: float = .16
    turn_hold_s: float = 4.
    confirm_frames: int = 2
    exit_front_m: float = .65

    def __post_init__(self):
        if not (self.scope in ("post_s", "all_corners") and 0 <= self.right_bias_m <= .05 and .45 <= self.approach_m <= .85
                and .08 <= self.turn_angle_rad <= .25 and 2 <= self.turn_hold_s <= 6
                and type(self.confirm_frames) is int and 2 <= self.confirm_frames <= 4
                and .6 <= self.exit_front_m <= .95):
            raise ValueError("invalid experimental strategy configuration")


class IntegratedFusion:
    def __init__(self, params, config=StrategyConfig(), *, execution="offline"):
        if execution != "offline":
            raise ValueError("offline experiment only")
        self.p=params
        self.cfg=config
        self.base=FusionController(params)
        self.reset()

    def reset(self):
        self.base.reset()
        self.debug=self.base.debug
        self.landmark=SLandmark()
        self.cue=ApproachCue()
        self.state="straight"
        self.direction=0
        self.started=None
        self.turn_yaw=0.
        self.applied=None
        self.applied_observation=None
        self.last_raw=None
        self.last_frame=None
        self.confirm=0
        self.pending_dir=0
        self.conflicts=0
        self.exit_frames=0
        self.exit_range_times=None
        self.post=False
        self.used_landmark=None
        self.hint={}
        self.reason="reset"

    def observe_raw(self, sensors, now):
        """Feed unfiltered timestamps; never manufacture fresh side evidence."""
        if not math.isfinite(now) or (self.last_raw is not None and now<=self.last_raw):
            raise ValueError("invalid integration clock")
        if self.applied is not None and self.direction:
            t,duty,steer=self.applied
            if 0<=now-t<=.25:
                elapsed=now-max(t,self.last_raw)
                self.turn_yaw=max(0.,self.turn_yaw+self.direction*.317*duty/30*
                                  elapsed*math.tan(steer)/.18)
        self.last_raw=now
        self.landmark.advance(now)
        for name in ("left","front","right"):
            s=getattr(sensors,name)
            self.landmark.observe(now,name,s.captured_at_s,s.status.value,s.distance_m)
        candidate=self.landmark.candidate_at
        post=self.landmark.state=="post_s_candidate" and candidate!=self.used_landmark
        if post!=self.post:
            self.cue=ApproachCue()
        self.post=post
        for name in ("left","front","right"):
            s=getattr(sensors,name)
            self.hint=self.cue.feed(now,name,s.captured_at_s,s.status.value,s.distance_m,post)

    def record_applied(self, now, duty_pct, wheel_rad):
        if (self.last_raw is None or now<self.last_raw or now-self.last_raw>.25
                or self.applied_observation==self.last_raw):
            raise ValueError("one applied command must follow each observation")
        if not all(math.isfinite(v) for v in (duty_pct,wheel_rad)) or not 0<=duty_pct<=30 or abs(wheel_rad)>.38:
            raise ValueError("outside offline low-speed applied command range")
        self.landmark.command(now,duty_pct,wheel_rad)
        self.applied=(now,duty_pct,wheel_rad)
        self.applied_observation=self.last_raw

    def report(self):
        return dict(state=self.state,direction=self.direction,reason=self.reason,
                    post_s_candidate=self.post,approach_hint=dict(self.hint),
                    command_yaw_rad=self.turn_yaw,configuration=asdict(self.cfg),
                    usable_for_control=False)

    def step(self,sensors,track,now):
        if self.last_raw!=now:
            raise ValueError("raw observations required before supervised step")
        cmd=self.base.step(sensors,track,now)
        self.debug=self.base.debug
        b=self.debug
        self.reason="baseline"
        def dist(n):
            s=getattr(sensors,n)
            return s.distance_m if s.fresh(now,.15) and .02<=s.distance_m<=1. else None
        l,f,r=(dist(n) for n in ("left","front","right"))
        # Preserve all baseline stops, near-wall correction and camera requirement.
        # No topology hint can create a moving command from a stop.
        def stop(reason):
            self.reason=reason
            b.mode="STRATEGY_"+reason.upper()
            return ControlCommand(0.,cmd.steering_rad)
        if not b.camera_ok:
            self.confirm=self.pending_dir=0
            return stop("camera_unavailable")
        if cmd.motor_pwm<=0:
            self.confirm=self.pending_dir=0
            self.reason="baseline_stop"
            return cmd
        if self.direction and now-self.started>self.cfg.turn_hold_s:
            self.state="hold_expired"
            return stop("hold_expired")
        if self.state=="hold_expired":
            return stop("hold_expired")

        fresh_frame=self.last_frame is None or track.captured_at_s>self.last_frame
        if fresh_frame:self.last_frame=track.captured_at_s
        angle=b.camera_steer or 0.
        cam_dir=1 if angle>.10 else -1 if angle<-.10 else 0
        side_dir=0 if l is None or r is None else (1 if l-r>.10 else -1 if r-l>.10 else 0)
        if self.direction:
            d=self.direction
            # A close inside wall or repeated contradictory camera evidence
            # cannot be overruled by a remembered turn.
            if b.near_wall==d:
                return stop("inside_wall")
            if fresh_frame:
                self.conflicts=self.conflicts+1 if cam_dir==-d else 0
                exit_ok=(self.turn_yaw>=.50 and f is not None and f>=self.cfg.exit_front_m
                         and l is not None and r is not None and abs(l-r)<.12
                         and abs(angle)<.08 and not b.camera_corner)
                stamps=tuple(getattr(sensors,n).captured_at_s for n in ("left","front","right"))
                if not exit_ok:
                    self.exit_frames=0
                    self.exit_range_times=None
                elif self.exit_range_times is None or all(a>b for a,b in zip(stamps,self.exit_range_times)):
                    self.exit_frames+=1
                    self.exit_range_times=stamps
            if self.conflicts>=self.cfg.confirm_frames+1:
                return stop("direction_conflict")
            if self.exit_frames>=self.cfg.confirm_frames:
                self.direction=0
                self.state="straight"
                self.confirm=self.pending_dir=self.conflicts=self.exit_frames=0
                self.reason="turn_exit"
                return cmd
            self.reason="turn_hold"
            return ControlCommand(min(cmd.motor_pwm,.30),d*min(self.p.vehicle.max_steering_rad,
                        max(self.cfg.turn_angle_rad,d*cmd.steering_rad)))

        if self.cfg.scope=="post_s" and not self.post:
            self.state="straight"
            self.confirm=self.pending_dir=0
            return cmd

        # A known next direction is a prior, not evidence of open space.
        close=f is not None and self.p.speed.front_stop_m < f <= self.cfg.approach_m
        proposed=cam_dir if close and cam_dir and side_dir in (0,cam_dir) else 0
        if self.post and close:
            proposed=1 if self.hint.get("prepare") and (cam_dir==1 or side_dir==1) and cam_dir!=-1 and side_dir!=-1 else 0
        if fresh_frame:
            self.confirm=self.confirm+1 if proposed and proposed==self.pending_dir else int(bool(proposed))
            self.pending_dir=proposed
        if fresh_frame and proposed and self.confirm>=self.cfg.confirm_frames and b.near_wall!=proposed:
            self.direction=proposed
            self.state="turn"
            self.started=now
            self.turn_yaw=0.
            self.conflicts=self.exit_frames=0
            self.exit_range_times=None
            if self.post:self.used_landmark=self.landmark.candidate_at
            self.reason="turn_commit"
            return ControlCommand(min(cmd.motor_pwm,.30),proposed*min(self.p.vehicle.max_steering_rad,
                        max(self.cfg.turn_angle_rad,proposed*cmd.steering_rad)))

        # Bias only on an observed parallel corridor with ample right gap.
        if (self.post and l is not None and r is not None and f is not None
                and f>self.cfg.approach_m and not b.camera_corner and abs(angle)<.08
                and abs(l+r-(self.p.track.width_m-2*self.p.ultrasonic.side_sensor_offset_m))<.07
                and r>self.p.corner.side_near_m+.03 and not b.near_wall):
            self.state="prepare_left"
            self.reason="right_bias"
            offset=(l-r)/2
            correction=min(.08,max(0.,self.p.steering.k_center*(self.cfg.right_bias_m-offset)))
            steer=max(-self.p.vehicle.max_steering_rad,cmd.steering_rad-correction)
            return ControlCommand(min(cmd.motor_pwm,.30),steer)
        self.state="prepare_left" if self.post else "straight"
        return cmd
