"""Explicit, bounded first-corner practice experiment, not a race policy.

The independent supervisor and existing CommandAdapter still own the final
limits. No hardware access here. Prior mapped commands are motion estimates,
not actual yaw. Stop rather than silently fall back once intervention starts.
"""
import math
from racing.interfaces import ControlCommand
from racing.fusion.controller import FusionController
from racing.field.supervisor import SupervisorStop
from racing.simulation.course_path_guard import CoursePathGuard


class FirstCornerTrial(FusionController):
    def __init__(self,params,rec):
        self.rec=rec
        super().__init__(params)

    def reset(self):
        super().reset()
        p=self.p
        self.guard=CoursePathGuard(p.vehicle.wheelbase_m,p.steering.lookahead_m,
                                   p.vehicle.max_steering_rad,p.speed.front_stop_m,
                                   p.corner.side_near_m,known_start=True)
        self.raw=None
        self.raw_at=None
        self.pending=None
        self.last_steer=None
        self.last_output_at=None
        self.intervened=False
        self.terminal=None
        self.ticks=0

    def stop(self,reason):
        self.terminal=reason
        self.rec.event("first_corner_terminal",{"reason":reason,"ticks":self.ticks,
                                                  "intervened":self.intervened})
        raise SupervisorStop("C1_"+reason.upper())

    def observe_raw(self,sensors,now):
        if self.terminal is not None:self.stop(self.terminal)
        if self.raw_at is not None:
            if self.pending is None:self.stop("missing_mapping")
            at,duty,wheel=self.pending
            if not self.raw_at<=at<now:self.stop("mapping_time_order")
            try:self.guard.record_applied(at,duty,wheel)
            except ValueError:self.stop("invalid_mapping_history")
            self.pending=None
        self.raw=sensors
        self.raw_at=now

    def mapped(self,at,duty,wheel):
        # Called before hardware writes; the next reached loop is the only
        # evidence that those calls completed. No mapping -> no further motion.
        if (self.pending is not None or self.raw_at is None or wheel is None
                or not all(math.isfinite(v) for v in (at,duty,wheel))
                or not self.raw_at<=at<=self.raw_at+.25
                or not 0<=duty<=30 or abs(wheel)>.38):
            self.stop("invalid_mapping")
        self.pending=(at,duty,wheel)

    def step(self,sensors,track,now):
        if self.raw_at!=now:self.stop("missing_raw_observation")
        baseline=super().step(sensors,track,now)
        if not self.debug.camera_ok:self.stop("camera_unavailable")
        ranges={n:(getattr(self.raw,n).captured_at_s,getattr(self.raw,n).status.value,
                   getattr(self.raw,n).distance_m) for n in ("left","front","right")}
        r=self.guard.step(now,track.captured_at_s,track.centerline,track.corner_distance_m,
                          track.curvature_inv_m,ranges,baseline.motor_pwm,
                          baseline.steering_rad,self.debug.near_wall)
        self.ticks+=1
        self.intervened=self.intervened or r["active"]
        if r["reason"]=="exit_candidate":self.stop("exit_candidate")
        if r["expected_corner"]!=1:self.stop("course_uncertain")
        # No automatic continuation after a failed experimental turn.
        # The independent supervisor also sees every nonterminal proposal.
        if self.intervened and (r["motor_pwm"]<=0 or r["reason"] in
                ("near_wall_priority","side_priority")):
            self.stop(r["reason"])
        steer=max(-self.p.vehicle.max_steering_rad,min(self.p.vehicle.max_steering_rad,r["steering_rad"]))
        if self.last_steer is not None:
            limit=self.p.steering.max_rate_rad_s*(now-self.last_output_at)
            steer=max(self.last_steer-limit,min(self.last_steer+limit,steer))
        pwm=min(max(0.,baseline.motor_pwm),max(0.,r["motor_pwm"]),.30)
        out=ControlCommand(pwm,steer)
        self.last_steer=steer;self.last_output_at=now
        self.rec.event("first_corner_tick",dict(now_s=now,baseline_pwm=baseline.motor_pwm,
                       baseline_steer_rad=baseline.steering_rad,proposal_pwm=pwm,
                       proposal_steer_rad=steer,advisor=r,known_start_operator_assumed=True))
        if r["active"]:self.debug.mode="C1_"+r["reason"].upper()
        return out

    def summary(self):
        return dict(ticks=self.ticks,intervened=self.intervened,terminal=self.terminal,
                    expected_corner=1,physical_position_verified=False,
                    full_lap_verified=False,actual_motion_is_mapped_estimate=True)
