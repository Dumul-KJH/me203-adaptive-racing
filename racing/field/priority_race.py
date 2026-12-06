"""Explicit priority experiment: raw safety > straight line > camera/front turn.

No map geometry, IPM steering, V2/V4 centering or competing pace modes.
All output still passes through the existing independent supervisor.
"""
from collections import deque
from statistics import median
import math
from racing.fusion.controller import FusionController, StepDebug, _clamp
from racing.interfaces import ControlCommand, RangeStatus
from racing.field.course_prior import DIRECTIONS
from racing.field.target_tune import SideEchoCheck
from racing.field.s_curve import SPlanner


class EchoMedian:
    def __init__(self):
        self.history=deque(maxlen=3)

    def update(self,sample,now,valid):
        if not valid:
            self.history.clear()
            return None
        if not self.history or sample.captured_at_s>self.history[-1][0]:
            self.history.append((sample.captured_at_s,sample.distance_m))
        while self.history and now-self.history[0][0]>.25:
            self.history.popleft()
        return median(v for _,v in self.history) if self.history else sample.distance_m


class WallGuard:
    """A close reading is not cleared by missing/invalid echoes."""
    def __init__(self):
        self.active=False
        self.contact=False
        self.stamp=-math.inf
        self.clear_count=0
        self.distance=None
        self.closing_mps=0.

    def observe(self,sample,now,near):
        if not sample.fresh(now,.15):
            self.clear_count=0
            return
        if sample.captured_at_s<=self.stamp:
            return
        dt=sample.captured_at_s-self.stamp
        distance=sample.distance_m
        self.closing_mps=(max(0.,(self.distance-distance)/dt)
                          if self.distance is not None and 0<dt<=.20 else 0.)
        self.distance=distance
        self.stamp=sample.captured_at_s
        if distance<=near:
            self.active=True
            self.contact=self.contact or sample.distance_m<.03
            self.clear_count=0
        elif self.active:
            self.clear_count=self.clear_count+1 if sample.distance_m>=near+.02 else 0
            if self.clear_count>=2:
                self.active=self.contact=False
                self.clear_count=0


def progressive_fraction(yaw_rad, initial, peak, rise_deg, release_deg, target_deg):
    """Smooth profile in estimated BODY heading change, not wheel angle."""
    deg=max(0.,math.degrees(yaw_rad))
    def smooth(x):
        x=_clamp(x,0.,1.)
        return x*x*(3.-2.*x)
    if deg<rise_deg:
        return initial+(peak-initial)*smooth(deg/rise_deg)
    if deg<=release_deg:
        return peak
    return peak*(1.-smooth((deg-release_deg)/(target_deg-release_deg)))


class PriorityRace(FusionController):
    def __init__(self,params,cap_pct,tuning,rows=None):
        from racing.field.target_race import DutyCurve
        self.curve=DutyCurve(rows,cap_pct) if rows is not None else None
        self.tune=tuning.validate()
        if self.tune.progressive_turn and self.curve is None:
            raise ValueError("progressive turn requires the duty/speed estimate table")
        self.cap_pct=cap_pct
        if self.tune.priority_side_near_m and cap_pct>30:
            raise ValueError("uniform side clearance is restricted to the measured 30% profile")
        if not self.tune.camera_immediate_turn and self.tune.turn_start_m<=params.speed.front_stop_m+.05:
            raise ValueError("turn_start_m must exceed hard front stop by >5 cm")
        super().__init__(params)

    def reset(self):
        super().reset()
        self.corner=self.tune.course_prior_start
        self.phase="START_WAIT"
        self.source=""
        self.armed=False
        self.armed_direction=0
        self.cue_at=-math.inf
        self.cue_stamp=-math.inf
        self.cue_direction=0
        self.front_stamp=-math.inf
        self.front_count=0
        self.open_dir=0
        self.open_stamp=-math.inf
        self.open_count=0
        self.turn_at=None
        self.opening_seen=False
        self.turn_yaw=0.
        self.turn_progress_peak=0.
        self.turn_row_peak=0.
        self.ridge_exit_frames=0
        self.ridge_exit_stamp=-math.inf
        self.turn_feedforward=0.
        self.turn_feedback=0.
        self.turn_pair=None
        self.turn_error=None
        self.turn_error_rate=0.
        self._mapped_previous=None
        self._mapped_turn_active=False
        self.turn_drive_s=0.
        self.straight_frames=0
        self.straight_frame=None
        self.exit_evidence=""
        self.exit_count=0
        self.exit_pair=None
        self.start_count=0
        self.start_pair=None
        self.last_pair=None
        self.last_error=None
        self.last_rate=0.
        self.last_moving=False
        self.failed=False
        self.echo_left=SideEchoCheck()
        self.echo_right=SideEchoCheck()
        self.guard_left=WallGuard()
        self.guard_right=WallGuard()
        self.camera_row=0.
        self.row_count=0
        self.row_stamp=-math.inf
        self.gate_failure=""
        self.path_entry_count=0
        self.path_entry_stamp=-math.inf
        self.far_entry_frames=deque(maxlen=5)
        self.far_entry_stamp=-math.inf
        self.path_steer_rad=None
        self.path_strong_bend=False
        self.handover_pair=None
        self.handover_at=-math.inf
        self.handover_kind=""
        self.exit_flow_at=None
        self.scene_wall_seen=False
        self.scene_peak_row=0.
        self.scene_frame=-math.inf
        self.scene_count=0
        # Alignment is an overlay on STRAIGHT, never a separate course
        # state or a deadline. The prior corner is already counted.
        self.post_turn_dir=0
        self.post_turn_pair=None
        self.post_turn_count=0
        self.s_reverse_frames=0
        self.s_reverse_stamp=-math.inf
        self._s_planner=None
        self._reset_s_path()
        self.med_left=EchoMedian()
        self.med_right=EchoMedian()
        self.left_m=self.right_m=self.front_m=None
        self.target_offset=0.
        self.requested=0.
        self.approach_weight=0.
        self.approach_target=None
        self.unified_plan=None
        self.unified_source=""
        self.s_continuity_rejected=False
        self.early_bend_stamp=-math.inf
        self.early_bend_count=0
        self.early_bend_target=None

    @property
    def expected(self):
        return DIRECTIONS[self.corner-1] if self.corner else 0

    def mapped(self,now,duty,wheel):
        # Command-derived turn amount only, NOT measured yaw or localization.
        # Integrate the PREVIOUS mapped command, including zero duty and
        # signed recovery steering. Dry runs have no mapped observer.
        previous=self._mapped_previous
        if self.curve is not None and self.turn_at is not None and previous is not None:
            at,pwm,angle=previous
            dt=now-max(at,self.turn_at)
            if 0<dt<=.15 and pwm>0:
                if self._mapped_turn_active:
                    self.turn_drive_s+=dt
                if angle is not None:
                    self.turn_yaw+=self._turn_dir*self.curve.speed(pwm)*math.tan(angle)*dt/self.p.vehicle.wheelbase_m
        self._mapped_previous=(now,duty,wheel)
        self._mapped_turn_active=(self.phase=="TURN" and
            self.debug.mode in ("PRIORITY_CAMERA_TURN","PRIORITY_US_TURN","PRIORITY_TIMED_ALIGN"))

    def observe_supervised(self,command,dbg,now,dry):
        self.last_moving=not dry and command.motor_pwm>0
        if not self.last_moving:
            self.exit_count=0
            self.exit_pair=None
            self.straight_frames=0
            self.straight_frame=None
            self.ridge_exit_frames=0
            self.s_left_frames=self.s_right_frames=0
            if self.post_turn_dir:
                self.post_turn_pair=None
                self.post_turn_count=0
            if not dry:
                self._pwm=0.

    def _normal(self,l,r):
        if l is None or r is None:
            return False
        width=l+r+2*self.p.ultrasonic.side_sensor_offset_m
        return self.p.track.width_min_m<=width<=self.p.track.width_max_m

    def _opening(self,l,r):
        # Distinct echoes confirming a widened corridor; not mere offset.
        widest=self.p.track.width_max_m-2*self.p.ultrasonic.side_sensor_offset_m
        if l is None or r is None:
            return 0
        for d,inner,outer in ((1,l,r),(-1,r,l)):
            if inner>=.24 and inner-outer>=.13 and inner+outer>=widest+.02 and outer<=.30:
                return d
        return 0

    def _observe_opening(self,d,left,right):
        if d:
            stamp=left.captured_at_s if d>0 else right.captured_at_s
            if d!=self.open_dir:
                self.open_dir,self.open_count,self.open_stamp=d,0,-math.inf
            if stamp>self.open_stamp:
                self.open_count+=1
                self.open_stamp=stamp
        else:
            self.open_dir=self.open_count=0
            self.open_stamp=-math.inf
        return self.open_dir if self.open_count>=2 else 0

    def _pair_new(self,pair,previous):
        return previous is None or all(a>b for a,b in zip(pair,previous))

    def _clear_approach(self):
        self.row_count=0
        self.row_stamp=-math.inf
        self.armed_direction=0
        self.cue_at=-math.inf
        self.front_count=0
        self.front_stamp=-math.inf
        self.open_dir=self.open_count=0
        self.open_stamp=-math.inf
        self.path_entry_count=0
        self.far_entry_frames.clear()
        self.far_entry_stamp=-math.inf
        self.early_bend_stamp=-math.inf
        self.early_bend_count=0
        self.early_bend_target=None

    def _reset_s_path(self):
        self.s_plan=None
        self.s_plan_stamp=-math.inf
        self.s_observed_stamp=-math.inf
        self.s_left_frames=self.s_right_frames=0
        self.s_left_seen=self.s_right_seen=False
        self.s_probe_at=None
        self.s_probe_frames=self.s_probe_pairs=0
        self.s_probe_stamp=-math.inf
        self.s_probe_pair=None
        # No missing echo is treated as an infinite or fresh range.
        self.s_clear_stamp=[-math.inf,-math.inf]
        self.s_travel=[math.inf,math.inf]
        self.s_wide_stamp=[-math.inf,-math.inf]
        self.s_loss_stamp=-math.inf
        self.s_loss_frames=0
        self.s_loss_direction=0
        self.s_loss_bound=None
        self.s_path_direction=1
        self.s_path_reverse_frames=0

    def _begin(self,d,source,now):
        self._reset_s_path()
        self.s_left_seen=self.corner==5 and d==-1
        self.s_path_direction=-1 if self.s_left_seen else 1
        self.s_reverse_frames=0
        self.s_reverse_stamp=-math.inf
        self.post_turn_dir=0
        self.post_turn_pair=None
        self.post_turn_count=0
        self.phase="TURN"
        self.source=source
        if self.expected and d!=self.expected:
            self.corner=0
        self._turn_dir=d
        self.turn_at=now
        self.turn_drive_s=0.
        self._mapped_turn_active=False
        self.path_strong_bend=False
        self.far_entry_frames.clear()
        self.far_entry_stamp=-math.inf
        self.handover_pair=None
        self.handover_at=-math.inf
        self.handover_kind=""
        self.exit_flow_at=None
        self.scene_wall_seen=False
        self.scene_peak_row=0.
        self.scene_frame=-math.inf
        self.scene_count=0
        self.opening_seen=source=="ultrasonic"
        self.turn_yaw=0.
        self.turn_progress_peak=0.
        self.turn_row_peak=0.
        self.ridge_exit_frames=0
        self.ridge_exit_stamp=-math.inf
        self.turn_feedforward=self.turn_feedback=0.
        self.turn_pair=self.turn_error=None
        self.turn_error_rate=0.
        self.straight_frames=0
        self.straight_frame=None
        self.exit_evidence=""
        self.exit_count=0
        self.exit_pair=None
        self.last_pair=self.last_error=None
        self.last_rate=0.

    def _finish(self):
        d=self._turn_dir
        if d==-1:
            self.corner=6
        elif self.expected==d:
            self.corner=self.corner%6+1
        else:
            self.corner=0
        self._turn_dir=0
        self.phase="STRAIGHT"
        self.source=""
        self.turn_at=None
        self.opening_seen=False
        self.turn_yaw=0.
        self.straight_frames=0
        self.straight_frame=None
        self.exit_count=0
        self.exit_pair=None
        self.last_pair=self.last_error=None
        self.last_rate=0.
        self._clear_approach()

    def step(self,sensors,track,now_s):
        now=now_s
        t,p=self.tune,self.p
        maximum=p.vehicle.max_steering_rad
        # Measured low-speed exam: relax only the active ordinary
        # camera-path bend clearance. Entry, timeout recovery, and
        # straight travel retain the configured normal clearance.
        uniform_near=t.priority_side_near_m
        straight_near=uniform_near or p.corner.side_near_m
        relaxed_bend=(t.path_turn and self.cap_pct<=30
                      and self.corner in (1,2,3,6)
                      and self.phase in ("TURN","RECOVER")
                      and self.turn_at is not None
                      and now-self.turn_at<=t.turn_max_s)
        near=(min(straight_near,.04) if relaxed_bend and not uniform_near
              else straight_near)
        stop=p.speed.front_stop_m
        elapsed_step=0. if self._prev_now is None else now-self._prev_now
        dt=max(0.,min(.15,elapsed_step))
        self._prev_now=now
        dbg=StepDebug()
        self.debug=dbg
        self.target_offset=0.
        self.requested=0.
        self.turn_feedforward=self.turn_feedback=0.
        self.approach_weight=0.
        self.approach_target=None
        self.unified_plan=None
        self.unified_source="fallback" if t.unified_path else ""
        self.s_continuity_rejected=False
        raw_l,raw_r=sensors.left,sensors.right
        self.guard_left.observe(raw_l,now,near)
        self.guard_right.observe(raw_r,now,near)
        # Only the measured low-speed S profile can use degraded sensing.
        # Integrate a pessimistic body-point travel allowance since the
        # last real side echo (not odometry). 0.60 m/s covers measured
        # 0.317 m/s plus estimated front-overhang yaw motion and margin.
        if t.s_curve_path and self.corner in (4,5) and self.turn_at is not None:
            self._s_update_clearance(raw_l,raw_r,now,elapsed_step)
        f=sensors.front
        l_sample,lp=self.echo_left.update(raw_l,now)
        r_sample,rp=self.echo_right.update(raw_r,now)
        dbg.left_ok=self._range_ok(l_sample,now)
        dbg.right_ok=self._range_ok(r_sample,now)
        dbg.front_ok=self._range_ok(f,now)
        l=self.med_left.update(l_sample,now,dbg.left_ok)
        r=self.med_right.update(r_sample,now,dbg.right_ok)
        front=f.distance_m if dbg.front_ok else None
        self.left_m,self.right_m,self.front_m=l,r,front
        cue=getattr(track,"image_cue",None)
        dbg.camera_ok=self._camera_ok(track,now) and cue is not None
        self.cue_direction=cue.direction if dbg.camera_ok else 0
        self.camera_row=cue.center_row if dbg.camera_ok else 0.
        # First rollout: ordinary corners only; preserve S-connector policy.
        path_mode=t.path_turn and self.corner in (1,2,3,6)
        row_gate=t.camera_turn_row_px>0 and not path_mode
        # C4 is a known left turn into the S connector. A matching
        # confirmed sonar opening may replace the missed visual entry.
        s_entry_fallback=(row_gate and t.path_turn and self.cap_pct<=30
                          and self.corner==4 and self.expected==1)
        path_kind=getattr(track,"perception_mode","")
        # A known ordinary corner constrains camera bend candidates.
        # Keep straight observations, S connector and high-cap trials unchanged.
        # Reuse ordinary bend recognition for C4 entry only. The committed
        # S connector still uses its own turn and reversal/exit policy.
        s_path_entry=(s_entry_fallback and uniform_near and t.progressive_turn
                      and self.turn_at is None)
        path_direction=(self._turn_dir or self.expected) if (path_mode or s_path_entry) and self.cap_pct<=30 else 0
        raw_path_steer=(self._observed_path_steer(track) if (path_mode or s_path_entry) and dbg.camera_ok else None)
        self.path_steer_rad=raw_path_steer
        path_direction_rejected=(path_kind=="BEND" and path_direction
                                 and raw_path_steer is not None
                                 and path_direction*raw_path_steer<0.)
        if path_direction_rejected:
            self.path_steer_rad=self._observed_path_steer(track,path_direction)
        # Separate recognition of a forthcoming bend from its immediate
        # steering angle. Only real BEND points, distinct recent frames,
        # and the known ordinary-corner direction can authorize entry.
        entry_geometry=(not uniform_near or (dbg.camera_ok and self._entry_bend_geometry(track,self.expected)))
        # The same near-bend evidence used by ordinary corners also
        # applies to integrated C4 entry. Keep its own distinct-frame
        # count; the existing far/row/sonar alternatives remain intact.
        near_candidate=(entry_geometry and self.path_steer_rad is not None
                        and path_kind=="BEND"
                        and self.expected*self.path_steer_rad>=t.path_entry_rad
                        and track.curvature_inv_m is not None
                        and self.expected*track.curvature_inv_m>=.6
                        and self.cue_direction in (0,self.expected)
                        and track.captured_at_s>self.cue_stamp)
        s_near_ready=False
        if s_path_entry and t.s_curve_path and self.armed:
            if not (near_candidate and dbg.camera_ok
                    and 0<=now-track.captured_at_s<=.15):
                self.path_entry_count=0
            elif track.captured_at_s>self.path_entry_stamp:
                if track.captured_at_s-self.path_entry_stamp>.15:
                    self.path_entry_count=0
                self.path_entry_stamp=track.captured_at_s
                self.path_entry_count=min(2,self.path_entry_count+1)
            s_near_ready=(near_candidate and self.path_entry_count>=2
                          and track.captured_at_s==self.path_entry_stamp
                          and 0<=now-track.captured_at_s<=.15)
        far_ready=False
        if ((path_mode or s_path_entry) and self.cap_pct<=30 and self.armed and self.turn_at is None
                and dbg.camera_ok and 0<=now-track.captured_at_s<=.15
                and track.captured_at_s>self.cue_stamp):
            stamp=track.captured_at_s
            if stamp>self.far_entry_stamp:
                if stamp-self.far_entry_stamp>.18:
                    self.far_entry_frames.clear()
                self.far_entry_stamp=stamp
                evidence=(self.cue_direction in (0,self.expected)
                          and self._far_bend(track,self.expected))
                self.far_entry_frames.append((stamp,evidence))
            while self.far_entry_frames and now-self.far_entry_frames[0][0]>.18:
                self.far_entry_frames.popleft()
            far_ready=(entry_geometry and path_kind=="BEND" and track.confidence>=.6
                       and self.cue_direction in (0,self.expected)
                       and self.path_steer_rad is not None
                       and self.expected*self.path_steer_rad>=0.
                       and sum(ok for _,ok in self.far_entry_frames)>=3)
        elif self.turn_at is None:
            self.far_entry_frames.clear()
        # Additional conservative branch evidence for the non-unified
        # measured profile. It is not a fixed map or a sonar-only turn.
        early_target=None
        early_enabled=(t.bend_continuity and not t.unified_path
                       and self.cap_pct<=30 and self.armed
                       and (path_mode or s_path_entry) and self.turn_at is None
                       and not self.post_turn_dir)
        if early_enabled and dbg.camera_ok and 0<=now-track.captured_at_s<=.15:
            stamp=track.captured_at_s
            candidate=self._early_branch_steer(track,self.expected)
            if (stamp<=self.cue_stamp or self.cue_direction not in (0,self.expected)
                    or candidate is None):
                self.early_bend_count=0
                self.early_bend_target=None
            elif stamp>self.early_bend_stamp:
                if stamp-self.early_bend_stamp>.12:
                    self.early_bend_count=0
                self.early_bend_stamp=stamp
                self.early_bend_count=min(2,self.early_bend_count+1)
                self.early_bend_target=candidate
            if self.early_bend_count>=2 and stamp==self.early_bend_stamp:
                early_target=self.early_bend_target
        else:
            self.early_bend_count=0
            self.early_bend_target=None
        dbg.camera_corner=bool(self.cue_direction)
        pair=(l_sample.captured_at_s,r_sample.captured_at_s)
        normal=self._normal(l,r)
        if l is not None and r is not None:
            dbg.offset_m=(l-r)/2
        opening=self._opening(l,r)
        dbg.opening_side=opening

        # Track a missed visual gate from distinct fresh raw opening
        # echoes even while SideEchoCheck is withholding a sudden close
        # side reading. The first echo alone can never authorize motion.
        if self.armed and (row_gate or path_mode) and self.turn_at is None:
            raw_opening=self._opening(
                raw_l.distance_m if raw_l.fresh(now,.15) else None,
                raw_r.distance_m if raw_r.fresh(now,.15) else None)
            raw_confirmed=self._observe_opening(raw_opening,raw_l,raw_r)
            if raw_confirmed and not (raw_confirmed==self.expected
                                      and (s_entry_fallback or far_ready)):
                self.gate_failure=self.gate_failure or "PRIORITY_CAMERA_GATE_MISSED"

        # P1: hard stops are never changed by camera/line configuration.
        if self.gate_failure:
            if self.guard_left.active != self.guard_right.active:
                d=-1 if self.guard_left.active else 1
                self.requested=self._steer=d*maximum*p.corner.side_near_steer_frac
            else:
                self.requested=self._steer=0.
            return self._stop(dbg,self.gate_failure)
        if self.failed:
            return self._stop(dbg,"PRIORITY_TURN_TIMEOUT")
        # A raw close echo can be pending confirmation, but must not
        # leave a toward-wall steering command in place while stopped.
        if lp or rp or (front is not None and front<=stop):
            self.handover_pair=None
            self.scene_count=0
            if self.guard_left.active != self.guard_right.active:
                d=-1 if self.guard_left.active else 1
                self.requested=self._steer=d*maximum*p.corner.side_near_steer_frac
            elif self.guard_left.active and self.guard_right.active:
                self.requested=self._steer=0.
            return self._stop(dbg,"SIDE_ECHO_CHECK" if lp or rp else "FRONT_STOP")
        if not self.armed:
            ready=(normal and min(l,r)>=.10 and abs(l-r)<=.10
                   and front is not None and front>stop)
            if not ready:
                self.start_count=0
                self.start_pair=None
            elif self._pair_new(pair,self.start_pair):
                self.start_count+=1
                self.start_pair=pair
            if self.start_count<3:
                self._steer=0.
                return self._stop(dbg,"START_WAIT")
            self.armed=True
            self.phase="STRAIGHT"
        # A confirmed close echo outranks every steering source. The raw
        # supervisor additionally checks actual contact and front bounds.
        left_now=l_sample.distance_m if dbg.left_ok else None
        right_now=r_sample.distance_m if dbg.right_ok else None
        left_near=self.guard_left.active
        right_near=self.guard_right.active
        # Observe distinct real opening echoes even while the near-wall
        # guard owns steering. Median filtering can hide a short opening.
        # The raw independent supervisor remains unchanged.
        observed_opening=self._opening(left_now,right_now)
        # Pre-entry row-gate evidence was already updated from fresh
        # raw samples above. Do not overwrite it with a held sample.
        if (row_gate or path_mode) and self.turn_at is None:
            confirmed=self.open_dir if self.open_count>=2 else 0
        else:
            confirmed=self._observe_opening(observed_opening,l_sample,r_sample)
        if (row_gate or path_mode) and self.turn_at is None and confirmed:
            # Never continue straight after a verified opening if the
            # visual entry gate was missed, even when a near guard owns
            # this tick. This is a failed trial, not a late turn.
            if far_ready and confirmed==self.expected:
                # A confirmed opening must not veto already corroborated
                # visual evidence. Still require the ordinary entry safety
                # checks before committing; no sonar-only path entry.
                safe_entry=(raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                            and f.fresh(now,.15) and front is not None
                            and front>stop+.05 and l is not None and r is not None
                            and min(l,r,raw_l.distance_m,raw_r.distance_m)>near
                            and not left_near and not right_near
                            and not self.guard_left.contact and not self.guard_right.contact)
                if not safe_entry:
                    return self._stop(dbg,"PRIORITY_CAMERA_ENTRY_WAIT")
                self._begin(confirmed,"camera" if s_path_entry else "camera_path",now)
                self.opening_seen=True
                self._pwm=min(self._pwm,t.approach_pct/100.)
            elif s_entry_fallback and confirmed==self.expected:
                fresh_entry=(raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                             and f.fresh(now,.15) and front is not None
                             and front>stop+.10
                             and self._opening(raw_l.distance_m,raw_r.distance_m)==confirmed
                             and not self.guard_left.contact and not self.guard_right.contact)
                if (fresh_entry and min(raw_l.distance_m,raw_r.distance_m)>near
                        and not left_near and not right_near):
                    self._begin(confirmed,"ultrasonic",now)
                    self._pwm=min(self._pwm,t.approach_pct/100.)
                elif not (fresh_entry and (left_near != right_near)
                          and min(raw_l.distance_m,raw_r.distance_m)>.05):
                    return self._stop(dbg,"PRIORITY_S_ENTRY_WAIT")
                # If a single near guard owns steering, leave entry pending
                # and let that existing guard act below.
            else:
                self.gate_failure="PRIORITY_CAMERA_GATE_MISSED"
                if left_near != right_near:
                    self.requested=self._steer=(-1 if left_near else 1)*maximum*p.corner.side_near_steer_frac
                else:
                    self.requested=self._steer=0.
                return self._stop(dbg,self.gate_failure)
        exit_flow=False
        handover_now=False
        if self.turn_at is not None:
            if confirmed==self._turn_dir:
                self.opening_seen=True
            # Before the deadline, hand off a witnessed bend to the
            # existing straight controller when the camera path is lost
            # and two independently refreshed sonar pairs show a corridor.
            # Do not treat a rejected opposite bend as exit evidence.
            raw_pair=(raw_l.captured_at_s,raw_r.captured_at_s)
            # Image-space transition: first see a one-sided bend,
            # then the missing inner boundary returns and the ridge
            # retreats or the existing bilateral-wall cue appears.
            # This is scene evidence, not a fitted straight centerline.
            scene_ok=False
            if (relaxed_bend and dbg.camera_ok and 0<=now-track.captured_at_s<=.15
                    and track.captured_at_s>=self.turn_at and cue.center_row>0):
                if track.captured_at_s>self.scene_frame:
                    if track.captured_at_s-self.scene_frame>.18:
                        self.scene_count=0
                    self.scene_frame=track.captured_at_s
                    inner,outer=((cue.left_span,cue.right_span) if self._turn_dir>0
                                 else (cue.right_span,cue.left_span))
                    if inner<=3 and outer>=7:
                        self.scene_wall_seen=True
                        self.scene_peak_row=max(self.scene_peak_row,cue.center_row)
                    changed=(self.scene_wall_seen and not cue.direction
                             and min(inner,outer)>=7
                             and (cue.bilateral or self.scene_peak_row-cue.center_row>=6.))
                    self.scene_count=min(2,self.scene_count+1) if changed else 0
                scene_ok=self.scene_count>=2 and track.captured_at_s==self.scene_frame
            else:
                self.scene_count=0
            common=(relaxed_bend and self.opening_seen and self.path_strong_bend
                    and not self.cue_direction
                    and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                    and f.fresh(now,.15) and front is not None
                    and front>stop+.10 and normal and not opening and not observed_opening
                    and self._normal(raw_l.distance_m,raw_r.distance_m)
                    and not self._opening(raw_l.distance_m,raw_r.distance_m)
                    and not left_near and not right_near
                    and not self.guard_left.contact and not self.guard_right.contact
                    and all(g.closing_mps<.10 or raw.distance_m-.15*g.closing_mps>near
                            for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right))))
            # With a witnessed scene change, centering is the next
            # controller's job. Keep the existing 5 cm powered escape
            # floor; the straight 8 cm guard is restored before motion.
            kind=""
            if common:
                clearance=min(l,r,raw_l.distance_m,raw_r.distance_m)
                if scene_ok and clearance>max(near,.05):
                    kind="assumed_corridor_scene_change"
                elif (self.path_steer_rad is None and not path_direction_rejected
                      and clearance>straight_near):
                    kind="assumed_corridor_path_loss"
            # During confirmation, permit a single short straight
            # correction only with witnessed exit evidence and fresh
            # corridor/clearance. It does not advance the corner count.
            # Preserve normal camera steering when a path is usable.
            if (common and self.path_steer_rad is None and not path_direction_rejected
                    and (kind or self.scene_count>=1)
                    and min(l,r,raw_l.distance_m,raw_r.distance_m)>.05
                    and all(raw.distance_m-.15*g.closing_mps>.05
                            for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right)))):
                if self.exit_flow_at is None:
                    self.exit_flow_at=now
                exit_flow=now-self.exit_flow_at<=.30
            if uniform_near:
                # Qualified scene/corridor handover advances the course.
                # The stronger centering controller continues in STRAIGHT.
                # Never reuse this camera frame for the following corner.
                self.handover_pair=None
                if (kind and min(l,r,raw_l.distance_m,raw_r.distance_m)>.05
                        and all(raw.distance_m-.15*g.closing_mps>.05
                                for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right)))):
                    previous_dir=self._turn_dir
                    self._finish()
                    self.exit_evidence=kind
                    self.post_turn_dir=previous_dir
                    self.post_turn_pair=None
                    self.post_turn_count=0
                    self.cue_stamp=max(self.cue_stamp,track.captured_at_s)
                    self.path_entry_stamp=max(self.path_entry_stamp,track.captured_at_s)
                    handover_now=True
                exit_flow=False
            elif not kind:
                self.handover_pair=None
            elif (self.handover_pair is None or now-self.handover_at>.20
                  or kind!=self.handover_kind):
                self.handover_pair=raw_pair
                self.handover_at=now
                self.handover_kind=kind
            elif all(a>b for a,b in zip(raw_pair,self.handover_pair)):
                self._finish()
                self.exit_evidence=kind
                self.cue_stamp=max(self.cue_stamp,track.captured_at_s)
                self.path_entry_stamp=max(self.path_entry_stamp,track.captured_at_s)
                self.handover_pair=None
                near=straight_near
                # The guards already observed this echo with the turn
                # threshold; explicitly activate the straight guard on
                # the same tick, without clearing any contact latch.
                for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right)):
                    if raw.distance_m<=near:
                        g.active=True
                        g.clear_count=0
                left_near=self.guard_left.active
                right_near=self.guard_right.active
            # C4+C5 is one connected maneuver; retain the sum of the two
            # original watchdog budgets, never use time as exit evidence.
            turn_budget=t.turn_max_s*(2 if t.s_curve_path and self.corner in (4,5) else 1)
            if self.turn_at is not None and now-self.turn_at>turn_budget:
                # Exam-only recovery at the existing watchdog boundary.
                # Before this point the baseline steering, path tracking,
                # and exit behavior are unchanged. Never extend powered
                # turning past the deadline or infer a measured pose.
                eligible=(path_mode and self.cap_pct<=30
                          and (self.path_strong_bend or self.opening_seen))
                # Rejecting a contradictory path is not exit evidence.
                weak_path=(not (path_direction_rejected and self.path_steer_rad is None)
                           and (self.path_steer_rad is None
                                or abs(self.path_steer_rad)<=.10))
                corridor=(raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                          and f.fresh(now,.15) and front is not None
                          and front>stop+.10 and normal and not opening
                          and self._normal(raw_l.distance_m,raw_r.distance_m)
                          and not self._opening(raw_l.distance_m,raw_r.distance_m)
                          # Match the existing near-wall activation boundary;
                          # the latched guard and its 2 cm release band remain.
                          and min(raw_l.distance_m,raw_r.distance_m)>near
                          and not left_near and not right_near)
                # Preserve the predictive inner-wall guard at handover.
                inner_raw=raw_l if self._turn_dir>0 else raw_r
                inner_guard=self.guard_left if self._turn_dir>0 else self.guard_right
                inner_risk=(t.progressive_turn and inner_raw.fresh(now,.15)
                            and inner_raw.distance_m<=t.turn_clearance_m
                            and inner_guard.closing_mps>=.10
                            and inner_raw.distance_m-.15*inner_guard.closing_mps<=near)
                if eligible and weak_path and corridor and not inner_risk:
                    align_c3=(uniform_near and self.corner==3
                              and min(l,r,raw_l.distance_m,raw_r.distance_m)<.10)
                    previous_dir=self._turn_dir
                    self._finish()
                    if align_c3:
                        self.post_turn_dir=previous_dir
                        self.post_turn_pair=None
                        self.post_turn_count=0
                        handover_now=True
                    self.exit_evidence="assumed_corridor_timeout"
                    self.cue_stamp=max(self.cue_stamp,track.captured_at_s)
                    self.path_entry_stamp=max(self.path_entry_stamp,track.captured_at_s)
                else:
                    # Timeout ends camera turning, not safe wall avoidance.
                    # A short, bounded escape may use the UNCHANGED near
                    # guard below. Require fresh safe front and side echoes,
                    # a corridor, and a single active/predicted wall risk.
                    # Never fall through to camera turning after timeout.
                    recovery=(eligible and now-self.turn_at<=t.turn_max_s+1.
                              and (left_near != right_near
                                   or (inner_risk and not (left_near and right_near)))
                              and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                              and f.fresh(now,.15) and front is not None
                              and front>stop+.10 and normal and not opening
                              and self._normal(raw_l.distance_m,raw_r.distance_m)
                              and not self._opening(raw_l.distance_m,raw_r.distance_m)
                              and min(raw_l.distance_m,raw_r.distance_m)>.05
                              and not self.guard_left.contact
                              and not self.guard_right.contact)
                    if not recovery:
                        self.failed=not eligible
                        return self._stop(dbg,"PRIORITY_TURN_TIMEOUT")
                    # Recovery necessarily enters the existing near guard:
                    # it applies the existing reversal stop, freshness,
                    # contact, clearance and duty constraints unchanged.
        # During an active bend, anticipate the inner wall using
        # distinct raw echoes. Limit the prediction to the 12 cm
        # clearance band so a distant/noisy echo cannot trigger it.
        # Do not alter the 8 cm hard guard or the straight 6 cm target.
        if t.progressive_turn and self.phase in ("TURN","RECOVER"):
            inner_guard=self.guard_left if self._turn_dir>0 else self.guard_right
            inner_raw=raw_l if self._turn_dir>0 else raw_r
            # Integrated S control may turn in either direction. Protect
            # both sides using the unchanged predictive inner-wall gate.
            risks=((raw_l,self.guard_left),(raw_r,self.guard_right)) if (
                t.s_curve_path and self.corner in (4,5)) else ((inner_raw,inner_guard),)
            for raw,guard in risks:
                if (raw.fresh(now,.15) and raw.distance_m<=t.turn_clearance_m
                        and guard.closing_mps>=.10
                        and raw.distance_m-.15*guard.closing_mps<=near):
                    guard.active=True
                    guard.clear_count=0
            left_near=self.guard_left.active
            right_near=self.guard_right.active
        if self.post_turn_dir and (left_near or right_near):
            self.post_turn_pair=None
            self.post_turn_count=0
        if left_near and right_near:
            self.requested=self._steer=0.
            return self._stop(dbg,"PRIORITY_BOTH_NEAR")
        if left_near or right_near:
            d=-1 if left_near else 1
            dbg.near_wall=1 if left_near else -1
            dbg.turn_dir=self._turn_dir
            dbg.turn_source="camera_memory" if self.source=="camera" else self.source
            # A recovery never counts as corner completion.
            self.exit_count=0
            self.exit_pair=None
            if path_mode:
                self.path_entry_count=0
                self.straight_frames=0
                self.straight_frame=None
            self.last_pair=self.last_error=None
            self.last_rate=0.
            self.turn_pair=self.turn_error=None
            self.turn_error_rate=0.
            # Do not restart into a wall after a contact or missing echo.
            # Require fresh evidence on both sides before powered escape.
            guard=self.guard_left if left_near else self.guard_right
            mode="PRIORITY_NEAR_LEFT" if left_near else "PRIORITY_NEAR_RIGHT"
            was_away=d*self._steer>0.
            # Emergency target bypasses only the software slew limiter;
            # actual servo motion still takes time. Stop on the reversal
            # tick, and hold zero on repeated unsafe/unknown observations.
            away_frac=p.corner.side_near_steer_frac
            if (t.stable_straight and self.phase in ("STRAIGHT","PREPARE")
                    and not guard.contact and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                    and min(raw_l.distance_m,raw_r.distance_m)>=near+.02
                    and guard.closing_mps==0.):
                # Taper the steering during the last latched recovery
                # echo, not while actually near a wall. Keep duty cap,
                # contact latch and two-echo release unchanged.
                away_frac=min(away_frac,.15)
            self._steer=d*maximum*away_frac
            self._pwm=min(self._pwm,t.fallback_pct/100.)
            out=self._emit(dbg,self._steer,t.fallback_pct,mode,dt)
            if (guard.contact or not raw_l.fresh(now,.15) or not raw_r.fresh(now,.15)
                    or (guard.distance is not None and guard.distance<=.05)
                    or not was_away or d*out.steering_rad<=0.):
                return self._stop(dbg,mode)
            return out
        if exit_flow and self.turn_at is not None:
            # Centered, bounded steering while waiting for the remaining
            # observations. Do not aim into either nearby wall.
            steer=self._stable_line_steer(l,r,pair,straight_near,maximum,0.,
                                          raw_l,raw_r,now)
            reverse=False
            if raw_l.distance_m<=straight_near+.02:
                reverse=reverse or self._steer>0.
                steer=min(0.,steer)
                self._steer=min(0.,self._steer)
            if raw_r.distance_m<=straight_near+.02:
                reverse=reverse or self._steer<0.
                steer=max(0.,steer)
                self._steer=max(0.,self._steer)
            out=self._emit(dbg,steer,t.fallback_pct,"PRIORITY_EXIT_FLOW",dt)
            if reverse:
                return self._stop(dbg,"PRIORITY_EXIT_FLOW")
            return out
        if l is None and r is None:
            return self._stop(dbg,"NO_GUIDANCE")
        # All raw contact, close-echo, predictive near and timeout
        # guards above still own the command. Only an actual TIMEOUT
        # on exactly one side may enter this bounded degraded mode.
        if (t.s_curve_path and self.corner in (4,5)
                and self.phase in ("TURN","RECOVER")
                and (l is None or r is None or
                     not raw_l.fresh(now,.15) or not raw_r.fresh(now,.15))):
            return self._s_single_side(dbg,track,path_kind,now,dt,raw_l,raw_r,
                                       f,front,near,maximum,stop)
        if self.phase in ("TURN","RECOVER") and (l is None or r is None):
            return self._stop(dbg,"PRIORITY_SIDE_UNKNOWN")

        if not handover_now and path_mode and self.phase not in ("TURN","RECOVER"):
            # An observed bend, not a ridge pixel or a PWM/yaw estimate,
            # sets the entry point. Expected course direction is a gate,
            # not a substitute for visual path evidence.
            direction=self.expected
            candidate=(entry_geometry and self.path_steer_rad is not None and path_kind=="BEND"
                       and direction*self.path_steer_rad>=t.path_entry_rad
                       and track.curvature_inv_m is not None
                       and direction*track.curvature_inv_m>=.6
                       and self.cue_direction in (0,direction)
                       and track.captured_at_s>self.cue_stamp)
            if not candidate:
                self.path_entry_count=0
            elif track.captured_at_s>self.path_entry_stamp:
                self.path_entry_stamp=track.captured_at_s
                self.path_entry_count+=1
            self.phase="PREPARE" if candidate or far_ready else "STRAIGHT"
            if (not self.post_turn_dir and (candidate and self.path_entry_count>=2 or far_ready)
                    and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                    and f.fresh(now,.15) and min(l,r)>near and front>stop+.05):
                self._begin(direction,"camera_path",now)
                self._pwm=min(self._pwm,t.approach_pct/100.)
        elif (not handover_now and s_path_entry and (far_ready or s_near_ready)
              and (not self.post_turn_dir or (
                   t.s_curve_path and l is not None and r is not None
                   and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                   and min(l,r,raw_l.distance_m,raw_r.distance_m)>=.10
                   and all(raw.distance_m-.15*g.closing_mps>=.09
                           for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right)))))
              and self.phase not in ("TURN","RECOVER")
              and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
              and f.fresh(now,.15) and front is not None and front>stop+.05
              and l is not None and r is not None
              and min(l,r,raw_l.distance_m,raw_r.distance_m)>near
              and not self.guard_left.contact and not self.guard_right.contact):
            self._begin(self.expected,"camera",now)
            self._pwm=min(self._pwm,t.approach_pct/100.)
        elif not handover_now and self.phase not in ("TURN","RECOVER"):
            # Camera determines direction; only a distinct matching frame
            # may arm/refresh it. One contradictory frame does not cancel
            # the short-lived known-direction hypothesis.
            if (self.expected and self.cue_direction==self.expected
                    and track.captured_at_s>self.cue_stamp):
                if self.armed_direction!=self.expected:
                    self.front_count=0
                    self.front_stamp=-math.inf
                self.cue_stamp=track.captured_at_s
                self.cue_at=track.captured_at_s
                self.armed_direction=self.expected
            if self.armed_direction and now-self.cue_at>t.turn_cue_hold_s:
                if t.camera_turn_row_px>0 and not s_entry_fallback:
                    self.gate_failure="PRIORITY_CAMERA_GATE_EXPIRED"
                    self.requested=self._steer=0.
                    return self._stop(dbg,self.gate_failure)
                self._clear_approach()
                # Preserve this tick's independently confirmed fallback.
            if self.armed_direction:
                self.phase="PREPARE"
                if t.camera_immediate_turn:
                    # The image tracker already confirms the direction in
                    # two frames. No upper front-distance threshold or
                    # repeated front echo gate in this experiment. Keep
                    # valid front clearance and both-side safety evidence.
                    ready=(front is not None and front>stop+.05)
                    if t.camera_turn_row_px>0:
                        # Direction is latched separately from position.
                        # A neutral cue can still contain a usable ridge.
                        # Require two distinct usable frames above the
                        # row threshold; opposite cues invalidate the count.
                        shape_ok=(dbg.camera_ok and self.camera_row>=t.camera_turn_row_px
                                  and (self.cue_direction==self.armed_direction
                                       or (not self.cue_direction
                                           and max(cue.left_span,cue.right_span)>=5)))
                        if not shape_ok:
                            self.row_count=0
                        elif track.captured_at_s>self.row_stamp:
                            self.row_count+=1
                            self.row_stamp=track.captured_at_s
                        ready=ready and shape_ok and self.row_count>=2
                else:
                    if front is not None and front<=t.turn_start_m and front>stop+.05:
                        if f.captured_at_s>self.front_stamp:
                            self.front_count+=1
                            self.front_stamp=f.captured_at_s
                    else:
                        self.front_count=0
                    ready=self.front_count>=t.turn_front_samples
                if ready and not self.post_turn_dir and l is not None and r is not None and min(l,r)>near:
                    self._begin(self.armed_direction,"camera",now)
                    if t.camera_turn_row_px>0:
                        self._pwm=min(self._pwm,t.approach_pct/100.)
            else:
                self.phase="STRAIGHT"
            if self.phase not in ("TURN","RECOVER") and confirmed and front is not None and front>stop+.05:
                if t.camera_turn_row_px>0:
                    # This experiment requires pre-opening camera entry.
                    # A missed visual gate is a failed trial, not late turn.
                    return self._stop(dbg,"PRIORITY_CAMERA_GATE_MISSED")
                self._begin(confirmed,"ultrasonic",now)

        if path_mode and self.phase in ("TURN","RECOVER"):
            d=self._turn_dir
            steer=self.path_steer_rad
            dbg.turn_dir=d
            dbg.turn_source="camera_path"
            # No synthetic OPENING arc, guessed full-lock, or timed exit.
            # Preserve all preceding hard guards and the wall-clock watchdog.
            if steer is None or not f.fresh(now,.15) or not raw_l.fresh(now,.15) or not raw_r.fresh(now,.15):
                self.straight_frames=0
                self.straight_frame=None
                self.exit_count=0
                self.exit_pair=None
                self._steer=0.
                return self._stop(dbg,"PRIORITY_PATH_UNKNOWN")
            if path_kind=="BEND":
                if d*steer<-.08:
                    self._steer=0.
                    self.exit_count=0
                    self.exit_pair=None
                    self.straight_frames=0
                    self.straight_frame=None
                    return self._stop(dbg,"PRIORITY_PATH_OPPOSED")
                if d*steer>=.22:
                    self.path_strong_bend=True
            # Exit is independent of estimated yaw and powered time.
            # A normal corridor alone is not enough: require a witnessed
            # bend/opening followed by an observed aligned straight.
            corridor=(normal and self._normal(left_now,right_now)
                      and min(l,r,left_now,right_now,
                              raw_l.distance_m,raw_r.distance_m)>straight_near
                      and not opening and not observed_opening
                      and front>stop+.10)
            aligned=(path_kind=="STRAIGHT" and track.heading_error_rad is not None
                     and abs(track.heading_error_rad)<=.20
                     and track.curvature_inv_m is not None and abs(track.curvature_inv_m)<=.25
                     and not self.cue_direction and corridor
                     and (self.path_strong_bend or self.opening_seen))
            if not aligned:
                self.straight_frames=0
                self.straight_frame=None
                self.exit_count=0
                self.exit_pair=None
            elif self.straight_frame is None or track.captured_at_s>self.straight_frame:
                self.straight_frames+=1
                self.straight_frame=track.captured_at_s
            if aligned and self.straight_frames>=3 and self.last_moving:
                self.phase="RECOVER"
                self.exit_evidence="observed_path"
                if self._pair_new(pair,self.exit_pair):
                    self.exit_count+=1
                    self.exit_pair=pair
            if self.exit_count>=t.turn_exit_pairs:
                align_c3=(uniform_near and self.corner==3
                          and min(l,r,raw_l.distance_m,raw_r.distance_m)<.10)
                previous_dir=self._turn_dir
                self._finish()
                if align_c3:
                    self.post_turn_dir=previous_dir
                    self.post_turn_pair=None
                    self.post_turn_count=0
                self.cue_stamp=max(self.cue_stamp,track.captured_at_s)
                self.path_entry_stamp=max(self.path_entry_stamp,track.captured_at_s)
            else:
                self.phase="RECOVER" if aligned and self.straight_frames>=3 else "TURN"
                # Signed bounded clearance correction; outer and inner
                # distances constrain the target without inventing a yaw.
                # Only C6 may use the single-direction observed-horizon
                # fit. Keep exit witnesses based on the original path,
                # and apply the same side trim and soft clamp afterwards.
                if (t.bend_continuity and not t.unified_path and path_kind=="BEND"
                        and dbg.camera_ok and 0<=now-track.captured_at_s<=.15
                        and self.cue_direction in (0,d)
                        and now-self.turn_at<=.45 and 0.<=d*steer<.14):
                    # A small near-point pursuit angle can miss a visible
                    # outer branch. Select a compatible observed branch
                    # target, never blend two independent controllers.
                    branch=self._early_branch_steer(track,d)
                    if branch is not None and self._early_steer_safe(
                            branch,now,raw_l,raw_r,f,front,stop,near):
                        steer=d*max(d*steer,min(d*branch,maximum*.45))
                if t.unified_path:
                    plan=self._unified_fit(track,now,dt,raw_l,raw_r,f,
                                           front,stop,near,maximum,d,active=True)
                    if plan is None:
                        self._steer=0.
                        return self._stop(dbg,"PRIORITY_PATH_UNKNOWN")
                    steer=plan.steering
                    self.unified_plan=plan
                    self.unified_source="camera_turn"
                elif dbg.camera_ok and self.corner==6:
                    steer=self._c6_preview_steer(track,steer,now,raw_l,raw_r,
                                                 front,stop,maximum)
                self.turn_feedforward=_clamp(steer,-maximum,maximum)
                self.turn_feedback=0.
                for away,raw,guard in ((-1,raw_l,self.guard_left),(1,raw_r,self.guard_right)):
                    if raw.distance_m<=near+.06:
                        predicted=raw.distance_m-.12*min(guard.closing_mps,.5)
                        amount=_clamp((near+.04-predicted)/.04,0.,1.)
                        self.turn_feedback+=away*maximum*.25*amount
                if self.unified_plan is not None:
                    steer=self._unified_turn_safety(self.turn_feedforward,self.turn_feedback,maximum)
                else:
                    steer=_clamp(self.turn_feedforward+self.turn_feedback,-maximum,maximum)
                # Never steer toward a side inside its soft clearance band.
                if raw_l.distance_m<=near+.02:
                    steer=min(0.,steer)
                    self._steer=min(0.,self._steer)
                if raw_r.distance_m<=near+.02:
                    steer=max(0.,steer)
                    self._steer=max(0.,self._steer)
                dbg.camera_steer=self.turn_feedforward
                pct=t.curve_pct if path_kind=="BEND" else t.approach_pct
                if min(left_now,right_now)<near+.04 or front<=stop+.10:
                    pct=min(pct,t.fallback_pct)
                return self._emit(dbg,steer,pct,
                    "PRIORITY_PATH_RECOVER" if self.phase=="RECOVER" else "PRIORITY_PATH_TURN",dt)

        # P3: measured integrated S connector. One planner from C4 entry
        # until an observed C5 exit; the old yaw/profile is not consulted.
        if t.s_curve_path and self.corner in (4,5) and self.phase in ("TURN","RECOVER"):
            result=self._s_curve_step(dbg,track,path_kind,now,dt,l,r,left_now,right_now,
                                      raw_l,raw_r,f,front,pair,near,maximum,stop,
                                      normal,opening,observed_opening,confirmed)
            if result is not None:
                return result

        # P3: legacy committed turn (including S connector).
        if self.phase in ("TURN","RECOVER"):
            d=self._turn_dir
            elapsed=now-self.turn_at
            if elapsed>t.turn_max_s:
                self.failed=True
                return self._stop(dbg,"PRIORITY_TURN_TIMEOUT")
            if confirmed==d:
                self.opening_seen=True
            # S connector: retain the original sonar handoff. The measured
            # exam profile also permits a camera-confirmed direction change
            # before the next physical opening reaches the side transducers.
            s_progress=(self.corner==4 and d==1 and elapsed>=.35
                        and (not t.progressive_turn
                             or self.turn_yaw>=math.radians(t.turn_release_deg)))
            sonar_reverse=(self.opening_seen and confirmed==-1)
            camera_reverse=False
            if (self.corner==4 and d==1 and uniform_near and t.path_turn
                    and t.progressive_turn and self.cap_pct<=30):
                right_cue=(dbg.camera_ok and self.cue_direction==-1
                           and path_kind=="BEND" and track.confidence>=.6
                           and track.captured_at_s>=self.turn_at
                           and 0<=now-track.captured_at_s<=.15)
                if not right_cue:
                    self.s_reverse_frames=0
                    self.s_reverse_stamp=-math.inf
                elif track.captured_at_s>self.s_reverse_stamp:
                    if track.captured_at_s-self.s_reverse_stamp>.15:
                        self.s_reverse_frames=0
                    self.s_reverse_stamp=track.captured_at_s
                    self.s_reverse_frames=min(3,self.s_reverse_frames+1)
                camera_reverse=(right_cue and self.s_reverse_frames>=3
                                and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                                and f.fresh(now,.15) and front is not None
                                and front>stop+.10
                                and min(l,r,raw_l.distance_m,raw_r.distance_m)>=.08
                                and not left_near and not right_near
                                and not self.guard_left.contact and not self.guard_right.contact
                                and all(raw.distance_m-.15*g.closing_mps>.05
                                        for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right))))
            if s_progress and (sonar_reverse or camera_reverse):
                self.corner=5
                # A camera handoff is not proof that the C5 sonar opening
                # has already occurred. Preserve the existing C5 exit
                # evidence checks and reset the command-derived yaw.
                self._begin(-1,"ultrasonic" if sonar_reverse else "camera",now)
                d=-1
                elapsed=0.
            outer=r if d>0 else l
            inner=l if d>0 else r
            if outer is None:
                return self._stop(dbg,"NO_GUIDANCE")
            # A normal corridor may be off-centre. It must not require
            # centring before the controller is allowed to steer straight.
            corridor=(normal and self._normal(left_now,right_now)
                      and min(l,r)>near and not opening and not observed_opening
                      and front is not None and front>=stop+.15)
            bilateral=(dbg.camera_ok and cue.bilateral and not cue.direction
                       and track.captured_at_s>=self.turn_at)
            if bilateral and corridor:
                if self.straight_frame is None or track.captured_at_s>self.straight_frame:
                    self.straight_frames+=1
                    self.straight_frame=track.captured_at_s
            else:
                self.straight_frames=0
                self.straight_frame=None
            # Secondary evidence only: camera-led turn with estimated
            # signed rotation >= 0.95 rad and two fresh straight cues.
            # Never use elapsed time or estimated rotation alone.
            image_exit=(self.source=="camera" and self.turn_yaw>=.95
                        and self.straight_frames>=2)
            # A single-wall view may remain valid after a corner. For
            # row-gated camera entry, use a retreat of the observed ridge,
            # low curvature, signed progress and *both* fresh normal side
            # ranges together. Neither a lone opening echo nor yaw alone
            # can complete a turn. Thresholds are experimental.
            timed=(t.turn_drive_s>0 and self.source=="camera"
                   and self.corner in (1,2,3,6))
            ridge_mode=(not timed and t.progressive_turn and t.camera_turn_row_px>0
                        and self.source=="camera" and self.corner not in (4,5))
            if ridge_mode and dbg.camera_ok and track.captured_at_s>=self.turn_at:
                self.turn_row_peak=max(self.turn_row_peak,self.camera_row)
            ridge_shape=(ridge_mode and corridor and min(left_now,right_now,l,r)>=near+.02
                         and self.turn_yaw>=math.radians(max(70.,t.turn_release_deg))
                         and dbg.camera_ok and track.captured_at_s>=self.turn_at
                         and not cue.direction and self.camera_row>0
                         and self.turn_row_peak-self.camera_row>=8.
                         and track.curvature_inv_m is not None
                         and abs(track.curvature_inv_m)<=.6)
            if not ridge_shape:
                self.ridge_exit_frames=0
            elif track.captured_at_s>self.ridge_exit_stamp:
                self.ridge_exit_frames+=1
                self.ridge_exit_stamp=track.captured_at_s
            ridge_exit=self.ridge_exit_frames>=3
            # Preserve qualified evidence during straight recovery, but
            # still require fresh normal corridor pairs and neutral camera
            # on every counted pair. Bad echoes stop rather than re-turn.
            ridge_recover=(ridge_mode and self.phase=="RECOVER"
                           and self.exit_evidence=="ridge_return"
                           and corridor and dbg.camera_ok and not cue.direction
                           and self.camera_row>0)
            evidence=("opening" if self.opening_seen else "image_yaw" if image_exit
                      else "ridge_return" if ridge_exit or ridge_recover else "")
            if t.progressive_turn:
                self.turn_progress_peak=max(self.turn_progress_peak,self.turn_yaw)
            # A widened-then-normal corridor alone can occur too early.
            # For the new profile, require at least the release angle as
            # corroboration. Estimate alone never advances the course.
            progress_ok=(not t.progressive_turn
                         or self.turn_yaw>=math.radians(t.turn_release_deg))
            if timed:
                # Time releases the turn command, never certifies the
                # corner. Raw fresh clearance and normal width must
                # corroborate straight motion before advancing the course.
                corridor=(corridor and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                          and f.fresh(now,.15)
                          and min(raw_l.distance_m,raw_r.distance_m)>near)
                if self.turn_drive_s+1e-9>=t.turn_drive_s:
                    self.phase="RECOVER"
                    self.exit_evidence="timed"
                    evidence="timed"
                else:
                    evidence=""
                progress_ok=True
            exit_ok=(self.last_moving and elapsed>=.35 and corridor and bool(evidence) and progress_ok)
            recovering=self.phase=="RECOVER"
            if not exit_ok:
                self.exit_count=0
                self.exit_pair=None
                # Once actual exit evidence releases the steering, do not
                # re-enter full-lock TURN due to one bad echo/frame.
                self.phase="RECOVER" if t.progressive_turn and recovering else "TURN"
                if not (t.progressive_turn and recovering):
                    self.exit_evidence=""
            else:
                self.phase="RECOVER"
                self.exit_evidence=evidence
                if self._pair_new(pair,self.exit_pair):
                    self.exit_count+=1
                    self.exit_pair=pair
            if self.exit_count>=t.turn_exit_pairs:
                self._finish()
                if t.camera_immediate_turn and dbg.camera_ok:
                    # Never reuse the frame that completed the previous
                    # turn as a fresh trigger for the next corner.
                    self.cue_stamp=max(self.cue_stamp,track.captured_at_s)
            elif self.phase=="RECOVER":
                # Restore the straight-line objective while collecting exit
                # pairs, rather than holding full lock during confirmation.
                # C4->C5 connector does not get an outside bias.
                if t.progressive_turn and not corridor:
                    return self._stop(dbg,"PRIORITY_EXIT_UNCERTAIN")
                # A row-return exit starts centering gently, not chasing
                # the full outside bias before the corner is confirmed.
                steer=self._line_steer(l,r,pair,near,maximum,
                                      offset=0. if self.corner==4 or self.exit_evidence in ("ridge_return","timed") else t.race_line_offset_m)
                if self.exit_evidence in ("ridge_return","timed"):
                    if raw_r.fresh(now,.15) and raw_r.distance_m<=near+.02:
                        steer=max(0.,steer)
                        self._steer=max(0.,self._steer)
                    if raw_l.fresh(now,.15) and raw_l.distance_m<=near+.02:
                        steer=min(0.,steer)
                        self._steer=min(0.,self._steer)
                pct=t.approach_pct if exit_ok else t.fallback_pct
                return self._emit(dbg,steer,pct,"PRIORITY_EXIT_RECOVER",dt)
            else:
                if t.progressive_turn:
                    # At the end of the estimated turn, the profile must
                    # not keep driving blindly through ambiguous geometry.
                    if self.turn_progress_peak>=math.radians(t.turn_target_deg):
                        if not corridor:
                            return self._stop(dbg,"PRIORITY_EXIT_UNCERTAIN")
                        # A straight correction is allowed, but no corner
                        # count without independent exit evidence.
                        steer=self._line_steer(l,r,pair,near,maximum,
                                             offset=0. if self.corner==4 else t.race_line_offset_m)
                        # If the estimated yaw reaches its target early,
                        # keep aligned at reduced duty until the timer,
                        # rather than holding full steering or deadlocking
                        # the powered-time accumulator.
                        return self._emit(dbg,steer,t.fallback_pct,
                            "PRIORITY_TIMED_ALIGN" if timed else "PRIORITY_EXIT_CHECK",dt)
                    frac=progressive_fraction(self.turn_progress_peak,t.turn_initial_frac,
                           t.turn_full_frac,t.turn_rise_deg,t.turn_release_deg,t.turn_target_deg)
                    # On C4 in the measured exam profile, use a genuine
                    # compatible observed bend instead of the yaw-based
                    # feedforward. Keep the original progressive fallback
                    # and sonar trim; never invent a path or reverse here.
                    s_camera_path=(self.corner==4 and d==1 and uniform_near
                                   and t.path_turn and self.cap_pct<=30
                                   and path_kind=="BEND" and dbg.camera_ok
                                   and self.cue_direction in (0,d)
                                   and track.captured_at_s>=self.turn_at
                                   and 0<=now-track.captured_at_s<=.15
                                   and raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                                   and f.fresh(now,.15) and front is not None
                                   and front>stop+.05)
                    if s_camera_path:
                        # A distant bend preview is not yet a usable
                        # immediate steering target. Keep the progressive
                        # entry until compatible observations reach the
                        # lookahead neighbourhood.
                        points=[math.hypot(x,y) for x,y in track.centerline
                                if x>0. and d*y>=0. and math.isfinite(x) and math.isfinite(y)]
                        path=self._observed_path_steer(track) if (points and min(points)<=t.lookahead_m+.10) else None
                        if path is not None and d*path<=0.:
                            path=self._observed_path_steer(track,d)
                        s_camera_path=path is not None and d*path>0.
                        if s_camera_path:
                            frac=_clamp(d*path/maximum,0.,1.)
                    # Clearance feedback is not a centerline estimate in a bend.
                    # Differentiate only distinct paired echoes with both sides.
                    trim=self._turn_clearance_feedback(inner,outer,pair)
                    self.turn_feedforward=d*maximum*frac
                    self.turn_feedback=d*maximum*trim
                    steer=d*maximum*_clamp(frac+trim,0.,1.)
                    if s_camera_path:
                        # Even a valid image must not steer into the inner
                        # soft clearance band. Existing raw guards and the
                        # independent supervisor still outrank this branch.
                        if raw_l.distance_m<=near+.02:
                            steer=min(0.,steer)
                            self._steer=min(0.,self._steer)
                else:
                    frac=t.turn_initial_frac+(t.turn_full_frac-t.turn_initial_frac)*min(1.,elapsed/t.turn_ramp_s)
                    trim=_clamp((.12-outer)*2.,0.,.12)
                    if inner is not None:
                        trim-=_clamp((.12-inner)*2.,0.,.12)
                    steer=d*maximum*_clamp(frac+trim,0.,1.)
                dbg.turn_dir=d
                dbg.turn_source="camera_memory" if self.source=="camera" else "ultrasonic"
                dbg.camera_steer=steer if self.source=="camera" else None
                pct=t.curve_pct if self.opening_seen else t.approach_pct
                if front is None or min(v for v in (l,r) if v is not None)<.10:
                    pct=min(pct,t.fallback_pct)
                return self._emit(dbg,steer,pct,"PRIORITY_CAMERA_TURN" if self.source=="camera" else "PRIORITY_US_TURN",dt)

        # The 4 cm hard wall guard is independent of the original straight
        # controller's lateral target, proactive trim, and soft steer clamp.
        # Keep the latter at their previously field-tested reference.
        near=p.corner.side_near_m if uniform_near else straight_near
        # P2: straight and prepare have the SAME lateral target. Use
        # derivative only on a distinct complete pair; never differentiate
        # jumps between one-wall and two-wall geometry.
        if self.post_turn_dir:
            # Same straight controller, temporarily centered and with a
            # greater avoidance authority. Normal next-corner recognition
            # above continues to collect evidence; a confirmed new opening
            # with its existing entry gate may take over. Camera-only entry
            # waits until the old turn's residual image can be separated.
            valid=(raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
                   and f.fresh(now,.15) and front is not None and front>stop+.10
                   and normal and not opening and not observed_opening
                   and self._normal(raw_l.distance_m,raw_r.distance_m)
                   and not self._opening(raw_l.distance_m,raw_r.distance_m)
                   and not self.guard_left.contact and not self.guard_right.contact
                   and min(l,r,raw_l.distance_m,raw_r.distance_m)>.05
                   and all(raw.distance_m-.15*g.closing_mps>.05
                           for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right))))
            if not valid:
                self.post_turn_pair=None
                self.post_turn_count=0
                return self._stop(dbg,"PRIORITY_STRAIGHT_ALIGN_UNCERTAIN")
        if normal:
            aligning=bool(self.post_turn_dir)
            offset=0. if aligning or self.corner==5 else t.race_line_offset_m
            # Preserve the proven 4 cm-reference alignment steering, while
            # ordinary straight tracking retains its original reference.
            if aligning:
                near=straight_near
            plan=None
            if (t.unified_path and dbg.camera_ok and not opening and not observed_opening
                    and (not handover_now or path_kind=="STRAIGHT" or aligning)):
                plan=self._unified_fit(track,now,dt,raw_l,raw_r,f,front,stop,near,
                                       maximum,self.post_turn_dir if aligning else self.expected,
                                       aligning=aligning)
            if plan is not None:
                steer=plan.steering
                self.unified_plan=plan
                self.unified_source="camera_align" if aligning else "camera_approach"
                self.last_pair=self.last_error=None
                self.last_rate=0.
            elif t.stable_straight:
                steer=self._stable_line_steer(l,r,pair,near,maximum,offset,raw_l,raw_r,now)
            else:
                steer=self._line_steer(l,r,pair,near,maximum,offset)
            pct=t.straight_pct
            if aligning:
                if plan is None:
                    steer=self._straight_alignment_steer(steer,track,path_kind,dbg.camera_ok,
                                                          raw_l,raw_r,maximum)
                pct=t.fallback_pct
                # Release the centering overlay using SONAR, not fluctuating
                # camera bend labels, nor elapsed time. Two distinct pairs
                # confirm generous raw/filtered and predicted clearance.
                raw_pair=(raw_l.captured_at_s,raw_r.captured_at_s)
                stable=(self.last_moving
                        and min(l,r,raw_l.distance_m,raw_r.distance_m)>=.10
                        and max(self.guard_left.closing_mps,self.guard_right.closing_mps)<=.04
                        and all(raw.distance_m-.15*g.closing_mps>=.09
                                for raw,g in ((raw_l,self.guard_left),(raw_r,self.guard_right))))
                if not stable:
                    self.post_turn_count=0
                    self.post_turn_pair=None
                elif self._pair_new(raw_pair,self.post_turn_pair):
                    self.post_turn_pair=raw_pair
                    self.post_turn_count+=1
                if self.post_turn_count>=2:
                    self.post_turn_dir=0
                    self.post_turn_pair=None
                    self.post_turn_count=0
                    # Old residual bend frames must not trigger the next
                    # turn immediately. Start fresh recognition next tick.
                    self._clear_approach()
                    if dbg.camera_ok:
                        self.cue_stamp=max(self.cue_stamp,track.captured_at_s)
                        self.path_entry_stamp=max(self.path_entry_stamp,track.captured_at_s)
                    self.phase="STRAIGHT"
                # Keep the previous alignment reversal stop.
                reverse=(raw_r.distance_m<=near+.02 and self._steer<0.
                         or raw_l.distance_m<=near+.02 and self._steer>0.)
            else:
                reverse=False
                # Preview is a steering overlay, not another entry gate.
                # Never reuse an old turn's final image on the handoff tick.
                if (t.bend_continuity and not t.unified_path and not handover_now
                        and early_target is not None and not opening and not observed_opening
                        and self._normal(raw_l.distance_m,raw_r.distance_m)
                        and self._early_steer_safe(early_target,now,raw_l,raw_r,f,
                                                   front,stop,near)):
                    # Mutually exclusive steering ownership. A stronger
                    # existing safe away-wall command is not weakened.
                    d=self.expected
                    if d*early_target>d*steer:
                        steer=d*min(d*early_target,maximum*.45)
                        self.approach_target=steer
                        self.approach_weight=1.
                elif (not t.unified_path and not handover_now and dbg.camera_ok
                        and not opening and not observed_opening):
                    steer=self._approach_preview_steer(
                        steer,track,now,raw_l,raw_r,f,l,r,front,stop,near,maximum)
            if plan is not None:
                # Safety arbitration only: no straight/preview controller
                # competes with the selected path during normal motion.
                steer=self._unified_straight_safety(steer,raw_l,raw_r,near,
                                                     maximum,aligning)
            # Bias is advisory: release toward-wall steering in the
            # soft 2 cm band, without a speed penalty for offset error.
            if raw_r.fresh(now,.15) and raw_r.distance_m<=near+.02:
                steer=max(0.,steer)
                self._steer=max(0.,self._steer)
            if raw_l.fresh(now,.15) and raw_l.distance_m<=near+.02:
                steer=min(0.,steer)
                self._steer=min(0.,self._steer)
            if front is None or front<=stop+.10:
                pct=min(pct,t.fallback_pct)
            mode=("PRIORITY_STRAIGHT_ALIGN" if aligning else
                  "PRIORITY_PREPARE" if self.phase=="PREPARE" else "PRIORITY_STRAIGHT")
            out=self._emit(dbg,steer,pct,mode,dt)
            return self._stop(dbg,mode) if reverse else out
        self.last_pair=self.last_error=None
        self.last_rate=0.
        # Ambiguous geometry cannot trigger camera-free high-speed motion.
        if l is not None and r is not None:
            steer=_clamp(t.center_kp*(l-r)/2,-maximum*.45,maximum*.45)
        elif l is not None:
            steer=-maximum*.25 if l<.12 else 0.
        else:
            steer=maximum*.25 if r<.12 else 0.
        if t.stable_straight:
            # A geometry jump must not produce a large opposite steer.
            # The existing uncertain-geometry duty limit still applies.
            steer=_clamp(steer,-maximum*.20,maximum*.20)
        return self._emit(dbg,steer,t.fallback_pct,"PRIORITY_UNCERTAIN",dt)

    def _s_update_clearance(self,left,right,now,elapsed):
        for i,raw in enumerate((left,right)):
            if raw.fresh(now,.15) and raw.captured_at_s>self.s_clear_stamp[i]:
                self.s_clear_stamp[i]=raw.captured_at_s
                self.s_travel[i]=.60*max(0.,now-raw.captured_at_s)
            elif self.last_moving:
                self.s_travel[i]+=.60*elapsed if 0<=elapsed<=.15 else math.inf
        if left.fresh(now,.15) and right.fresh(now,.15):
            d=self._opening(left.distance_m,right.distance_m)
            if d:
                i=0 if d>0 else 1
                self.s_wide_stamp[i]=min(left.captured_at_s,right.captured_at_s)

    def _s_single_side(self,dbg,track,kind,now,dt,left,right,f,front,near,maximum,stop):
        # No exit evidence, stale plan hold or OPENING probe is allowed
        # during this degraded mode. Require new real bend observations.
        self.exit_count=self.straight_frames=0
        self.exit_pair=self.straight_frame=None
        self.s_left_frames=self.s_right_frames=0
        self.s_probe_frames=self.s_probe_pairs=0
        self.s_probe_pair=None
        self.s_loss_bound=None
        self.s_path_reverse_frames=0
        def reject():
            self.s_loss_frames=0
            self.s_loss_direction=0
            self._steer=0.
            return self._stop(dbg,"PRIORITY_SIDE_UNKNOWN")
        if (left.status==RangeStatus.TIMEOUT and right.fresh(now,.15)):
            missing,other,guard,index,d=left,right,self.guard_right,0,1
            lost=self.guard_left
        elif (right.status==RangeStatus.TIMEOUT and left.fresh(now,.15)):
            missing,other,guard,index,d=right,left,self.guard_left,1,-1
            lost=self.guard_right
        else:
            return reject()
        # Keep front freshness, all latches, measured limits and the
        # one-side TIMEOUT age bound. A recent genuine sonar opening
        # is required on that side; a TIMEOUT alone is never evidence.
        if (self.cap_pct>30 or not self.tune.priority_side_near_m
                or not f.fresh(now,.15) or front is None or front<=stop+.15
                or not 0<=now-missing.captured_at_s<=.15
                or not 0<=now-self.s_clear_stamp[index]<=.85
                or not 0<=now-self.s_wide_stamp[index]<=1.0
                or lost.distance is None or lost.distance<.16
                or lost.active or guard.active or lost.contact or guard.contact
                or other.distance_m<.10
                or (d<0 and not self.s_left_seen) or (d>0 and self.s_right_seen)):
            return reject()
        # Reserve approximate swept coast travel plus one further control
        # interval. The lower bound is deliberately conservative, not a
        # certified pose or a replacement for the missing range sensor.
        bound=lost.distance-self.s_travel[index]-.055-.60*.04
        remaining=other.distance_m-.15*guard.closing_mps
        self.s_loss_bound=bound
        if (bound<near+.02 or remaining<.09 or not dbg.camera_ok
                or kind!="BEND" or track.confidence<.6
                or not 0<=now-track.captured_at_s<=.12
                or self.cue_direction not in (0,d)
                or track.curvature_inv_m is None or d*track.curvature_inv_m<.6
                or not self._entry_bend_geometry(track,d)):
            return reject()
        if self._s_planner is None:
            self._s_planner=SPlanner(self.p.vehicle.wheelbase_m,maximum,self.tune.lookahead_m)
        plan=self._s_planner.plan(track.centerline,self._steer,d,
                     left=bound if d>0 else remaining,
                     right=remaining if d>0 else bound,observed_direction=d)
        if plan is None or plan.error_m>.08 or d*plan.steering<.08:
            return reject()
        stamp=track.captured_at_s
        if self.s_loss_direction!=d or stamp-self.s_loss_stamp>.15:
            self.s_loss_frames=0
        self.s_loss_direction=d
        if stamp>self.s_loss_stamp:
            self.s_loss_frames=min(2,self.s_loss_frames+1)
            self.s_loss_stamp=stamp
        if self.s_loss_frames<2:
            return self._stop(dbg,"PRIORITY_SIDE_UNKNOWN")
        steer=_clamp(plan.steering,-maximum*.65,maximum*.65)
        self.s_plan=plan
        self.s_plan_stamp=stamp
        self.path_steer_rad=steer
        self.turn_feedforward=steer
        self.turn_feedback=0.
        dbg.turn_dir=d
        dbg.turn_source="s_curve"
        dbg.camera_steer=steer
        # Stop on a steering reversal instead of driving with a command
        # still pointing toward the known wall. The real servo may lag.
        reverse=d*self._steer<0.
        self._steer=_clamp(self._steer,-maximum*.65,maximum*.65)
        self._pwm=min(self._pwm,.25)
        out=self._emit(dbg,steer,25,"PRIORITY_S_SINGLE_SIDE",dt)
        if reverse or d*out.steering_rad<=0.:
            return self._stop(dbg,"PRIORITY_SIDE_UNKNOWN")
        return out

    def _s_curve_step(self,dbg,track,kind,now,dt,l,r,left_now,right_now,
                      raw_l,raw_r,f,front,pair,near,maximum,stop,
                      normal,opening,observed_opening,confirmed):
        """Observed-horizon tracker with evidence-gated S reversal.

        No command-integrated yaw gate or invented opposite turn. A
        transient opposite fit triggers a compatible refit or hold/stop.
        """
        t=self.tune
        if now-self.turn_at>2*t.turn_max_s:
            self.failed=True
            return self._stop(dbg,"PRIORITY_TURN_TIMEOUT")
        dbg.turn_source="s_curve"
        self.s_loss_bound=None
        self.s_loss_frames=0
        self.s_loss_direction=0
        fresh=(raw_l.fresh(now,.15) and raw_r.fresh(now,.15)
               and f.fresh(now,.15) and front is not None and front>stop
               and l is not None and r is not None
               and not self.guard_left.active and not self.guard_right.active
               and not self.guard_left.contact and not self.guard_right.contact)
        if not fresh or min(raw_l.distance_m,raw_r.distance_m)<=.05:
            self.exit_count=self.straight_frames=0
            self.exit_pair=self.straight_frame=None
            self.s_left_frames=self.s_right_frames=0
            self.s_probe_frames=self.s_probe_pairs=0
            self.s_probe_pair=None
            self.s_path_reverse_frames=0
            return self._stop(dbg,"PRIORITY_S_PATH_UNKNOWN")

        if confirmed==1:
            self.s_left_seen=True
        camera=(dbg.camera_ok and kind in ("BEND","STRAIGHT")
                and track.confidence>=.6 and 0<=now-track.captured_at_s<=.15
                and track.captured_at_s>=self.turn_at-.15)
        # Fit once per distinct frame, reuse only the current accepted
        # observation. A rejected frame does not refresh the hold budget.
        stamp=track.captured_at_s
        predicted_l=raw_l.distance_m-.15*self.guard_left.closing_mps
        predicted_r=raw_r.distance_m-.15*self.guard_right.closing_mps
        plan=None
        if camera:
            if self._s_planner is None:
                self._s_planner=SPlanner(self.p.vehicle.wheelbase_m,maximum,t.lookahead_m)
            if stamp>self.s_observed_stamp:
                if stamp-self.s_observed_stamp>.15:
                    self.s_left_frames=self.s_right_frames=0
                    self.s_path_reverse_frames=0
                self.s_observed_stamp=stamp
                direction=self.s_path_direction
                observed_direction=(self.cue_direction if
                    kind=="BEND" and (self.cue_direction==1 or self.s_left_seen) else 0)
                kwargs=dict(left=predicted_l,right=predicted_r,
                            observed_direction=observed_direction,
                            preview=(kind=="BEND" and self.cap_pct<=30))
                def fit(**options):
                    if t.unified_path:
                        options.pop("preview",None)
                        return self._s_planner.continuous_plan(
                            track.centerline,self._steer,direction,
                            max_delta=max(t.steer_rate,12.)*dt,
                            clearance=max(.05,near),**options)
                    return self._s_planner.plan(track.centerline,self._steer,direction,**options)
                plan=fit(**kwargs)
                if direction==1 and not self.s_right_seen and kind=="BEND":
                    opposite=(plan is not None and plan.steering<-.08
                              and self.s_left_seen and self.cue_direction!=1)
                    self.s_path_reverse_frames=(min(3,self.s_path_reverse_frames+1)
                                                if opposite else 0)
                    # ImageCornerTracker already requires distinct frames
                    # for its direction. Otherwise require three distinct
                    # compatible metric fits. Never force a right command.
                    reverse_ok=(opposite and
                        (self.cue_direction==-1 or confirmed==-1 or
                         self.s_path_reverse_frames>=3))
                    if reverse_ok:
                        self.s_path_direction=-1
                    elif plan is not None and plan.steering<0.:
                        plan=fit(**{**kwargs,"observed_direction":0,"allowed_sign":1})
                else:
                    self.s_path_reverse_frames=0
                if (t.bend_continuity and not t.unified_path and self.cap_pct<=30
                        and kind=="BEND" and self.s_path_direction==direction
                        and self.cue_direction in (0,direction)
                        and self.s_plan is not None
                        and 0<=stamp-self.s_plan_stamp<=.15
                        and direction*self.s_plan.steering>=.20
                        and plan is not None and 0.<=direction*plan.steering<.06
                        and track.curvature_inv_m is not None
                        and abs(track.curvature_inv_m)>=1.2
                        and front>stop+.10 and min(predicted_l,predicted_r)>=.08):
                    # A single weak fit must not replace a witnessed
                    # strong bend with full-speed straight. Refit ONLY
                    # current observations with a bounded continuity gate.
                    # If unsupported, leave the old stamp unchanged so
                    # the existing 220 ms hold/stop watchdog still applies.
                    minimum=.55*direction*self.s_plan.steering
                    plan=fit(**{**kwargs,"allowed_sign":direction,
                                "min_signed_steer":minimum})
                    self.s_continuity_rejected=True
                if plan is not None:
                    self.s_plan=plan
                    self.s_plan_stamp=stamp
                if self.last_moving and kind=="BEND" and plan is not None:
                    self.s_left_frames=min(3,self.s_left_frames+1) if plan.steering>=.08 else 0
                    if self.s_left_frames>=3:
                        self.s_left_seen=True
                    right=(self.s_left_seen and plan.steering<=-.08
                           and (self.cue_direction==-1 or confirmed==-1
                                or plan.near_curvature<-.5*self._s_planner.limit))
                    self.s_right_frames=min(3,self.s_right_frames+1) if right else 0
                    if self.s_right_frames>=3:
                        self.s_right_seen=True
                else:
                    self.s_left_frames=self.s_right_frames=0
            elif stamp==self.s_plan_stamp:
                plan=self.s_plan
                if t.unified_path and plan is not None:
                    # Reused camera frame cannot authorize an infeasible
                    # command after a new sonar reading or safety override.
                    gap=max(.05,near)
                    y=plan.points[2][1]
                    k=plan.near_curvature
                    arc=(1.-math.cos(.15*k))/k if abs(k)>1e-8 else 0.
                    if (abs(plan.steering-self._steer)>max(t.steer_rate,12.)*dt+1e-9
                            or min(predicted_l-max(0.,y,arc),
                                   predicted_r-max(0.,-y,-arc))<=gap
                            or (plan.steering>0. and predicted_l<gap+.02)
                            or (plan.steering<0. and predicted_r<gap+.02)):
                        plan=None
                        # Do not revive a rejected cached plan via HOLD.
                        self.s_plan=None
                        self.s_plan_stamp=-math.inf
        elif stamp>self.s_observed_stamp:
            self.s_observed_stamp=stamp
            self.s_left_frames=self.s_right_frames=0
            self.s_path_reverse_frames=0

        # As for the ordinary-corner scene handover, the straight
        # controller owns centering once the exit scene is observed.
        # Do not wait for a fitted trajectory, heading alignment, or
        # simultaneous camera/sonar confirmation counters.
        corridor=(normal and self._normal(left_now,right_now)
                  and self._normal(raw_l.distance_m,raw_r.distance_m)
                  and not opening and not observed_opening and front>stop+.15
                  and min(l,r,raw_l.distance_m,raw_r.distance_m)>.06)
        cue=getattr(track,"image_cue",None)
        scene_camera=(dbg.camera_ok and cue is not None
                      and track.confidence>=.6 and 0<=now-stamp<=.15
                      and stamp>=self.turn_at)
        # Witness the missing right boundary during the right leg.
        # The return of both boundaries is visual scene evidence even
        # if the metric perception label briefly changes to OPENING.
        if (self.s_right_seen and scene_camera and stamp>self.scene_frame
                and cue.center_row>0):
            self.scene_frame=stamp
            if cue.right_span<=3 and cue.left_span>=7 and not cue.bilateral:
                self.scene_wall_seen=True
                self.scene_peak_row=max(self.scene_peak_row,cue.center_row)
        scene_changed=(scene_camera and self.scene_wall_seen
                       and cue.center_row>0 and min(cue.left_span,cue.right_span)>=7
                       and (cue.bilateral or self.scene_peak_row-cue.center_row>=6.)
                       and kind in ("STRAIGHT","OPENING"))
        straight_scene=scene_camera and kind=="STRAIGHT"
        safe_handover=(normal and self._normal(left_now,right_now)
                       and self._normal(raw_l.distance_m,raw_r.distance_m)
                       and not opening and not observed_opening
                       and not self._opening(raw_l.distance_m,raw_r.distance_m)
                       and front>stop+.10
                       and min(l,r,raw_l.distance_m,raw_r.distance_m)>.05
                       and min(predicted_l,predicted_r)>.05)
        if (self.s_right_seen and not self.cue_direction and safe_handover
                and (straight_scene or scene_changed)):
            self.corner=5
            self._turn_dir=-1
            self._finish()
            self.exit_evidence=("s_curve_observed_exit" if straight_scene
                                else "s_curve_scene_change")
            self.cue_stamp=max(self.cue_stamp,stamp)
            self.path_entry_stamp=max(self.path_entry_stamp,stamp)
            self.post_turn_dir=-1
            self.post_turn_pair=None
            self.post_turn_count=0
            return None

        # A classified right opening after the witnessed left leg can
        # be re-explored even when its metric path fit has disappeared.
        # Do not use OPENING's invented centreline. Require fresh visual
        # direction + widened sonar corridor and two new independent
        # raw pairs. The one-shot probe cannot certify the right leg.
        probe=None
        widened=(raw_l.distance_m+raw_r.distance_m+2*self.p.ultrasonic.side_sensor_offset_m
                 >=self.p.track.width_max_m+.02)
        probe_ok=(plan is None and self.s_left_seen and not self.s_right_seen
                  and kind=="OPENING" and dbg.camera_ok and self.cue_direction==-1
                  and 0<=now-stamp<=.15 and stamp>=self.turn_at
                  and front>stop+.15 and widened
                  and min(l,r,raw_l.distance_m,raw_r.distance_m)>=.12
                  and min(predicted_l,predicted_r)>=.10)
        if probe_ok:
            if stamp>self.s_probe_stamp:
                if stamp-self.s_probe_stamp>.15:
                    self.s_probe_frames=self.s_probe_pairs=0
                    self.s_probe_pair=None
                self.s_probe_stamp=stamp
                self.s_probe_frames=min(3,self.s_probe_frames+1)
            raw_pair=(raw_l.captured_at_s,raw_r.captured_at_s)
            if self._pair_new(raw_pair,self.s_probe_pair):
                self.s_probe_pair=raw_pair
                self.s_probe_pairs=min(2,self.s_probe_pairs+1)
            if self.s_probe_frames>=3 and self.s_probe_pairs>=2:
                if self._s_planner is None:
                    self._s_planner=SPlanner(self.p.vehicle.wheelbase_m,maximum,t.lookahead_m)
                if self.s_probe_at is None or now-self.s_probe_at<=.65:
                    probe=self._s_planner.opening_probe(-1,predicted_l,predicted_r)
                    if probe is not None and self.s_probe_at is None:
                        self.s_probe_at=now
        else:
            self.s_probe_frames=self.s_probe_pairs=0
            self.s_probe_pair=None

        mode="PRIORITY_S_CURVE"
        if plan is not None:
            steer=plan.steering
            if t.unified_path:
                self.unified_plan=plan
                self.unified_source="camera_s"
        elif probe is not None:
            steer=probe
            self.s_path_direction=-1
            mode="PRIORITY_S_OPENING_PROBE"
        else:
            predicted=min(predicted_l,predicted_r)
            if (self.s_plan is not None and now-self.s_plan_stamp<=.22
                    and front>stop+.10 and predicted>=.08):
                steer=_clamp(self.s_plan.steering,-maximum*.65,maximum*.65)
                mode="PRIORITY_S_PATH_HOLD"
            elif (corridor and front>stop+.10 and predicted>=.08
                  and now-max(self.turn_at,self.s_plan_stamp)<=.40):
                steer=self._stable_line_steer(l,r,pair,near,maximum,0.,raw_l,raw_r,now)
                mode="PRIORITY_S_PATH_CENTER"
            else:
                self._steer=0.
                return self._stop(dbg,"PRIORITY_S_PATH_UNKNOWN")

        self.path_steer_rad=steer
        self.turn_feedforward=steer
        self.turn_feedback=0.
        # The existing path-turn side trim and soft wall clamp, applied
        # symmetrically to a signed trajectory through the entire S.
        for away,raw,guard in ((-1,raw_l,self.guard_left),(1,raw_r,self.guard_right)):
            if raw.distance_m<=near+.06:
                predicted=raw.distance_m-.12*min(guard.closing_mps,.5)
                amount=_clamp((near+.04-predicted)/.04,0.,1.)
                self.turn_feedback+=away*maximum*.25*amount
        if self.unified_plan is not None:
            steer=self._unified_turn_safety(steer,self.turn_feedback,maximum)
        else:
            steer=_clamp(steer+self.turn_feedback,-maximum,maximum)
        if raw_l.distance_m<=near+.02:
            steer=min(0.,steer)
            self._steer=min(0.,self._steer)
        if raw_r.distance_m<=near+.02:
            steer=max(0.,steer)
            self._steer=max(0.,self._steer)
        dbg.turn_dir=1 if steer>0. else -1 if steer<0. else 0
        dbg.camera_steer=self.turn_feedforward
        return self._emit(dbg,steer,t.fallback_pct,mode,dt)

    def _straight_alignment_steer(self,steer,track,path_kind,camera_ok,raw_l,raw_r,maximum):
        """Prior-turn correction shares the normal straight PD baseline."""
        d=self.post_turn_dir
        if path_kind=="BEND" and camera_ok and self.cue_direction in (0,d):
            path=self._observed_path_steer(track)
            if path is not None and d*path<0.:
                path=self._observed_path_steer(track,d)
            if path is not None and d*path>0.:
                steer=d*max(d*steer,min(d*path,maximum*.65))
        predicted_l=raw_l.distance_m-.12*min(self.guard_left.closing_mps,.5)
        predicted_r=raw_r.distance_m-.12*min(self.guard_right.closing_mps,.5)
        threatened=min(predicted_l,predicted_r)
        away=1 if predicted_r<predicted_l else -1
        risk=_clamp((.12-threatened)/.04,0.,1.)
        if risk>0.:
            steer=away*max(away*steer,maximum*.65*risk)
        return _clamp(steer,-maximum*.65,maximum*.65)

    def _entry_bend_geometry(self,track,direction):
        # A laterally displaced straight may have a large pursuit angle
        # and a noisy fitted curvature. Entry needs actual lateral growth
        # across observed points AND a reasonably nearby observation.
        # This is an entry gate only; never change active path tracking.
        if direction not in (-1,1) or track is None:
            return False
        points=sorted((x,direction*y) for x,y in track.centerline
                      if x>0 and math.isfinite(x) and math.isfinite(y))
        if len(points)<3 or min(math.hypot(x,y) for x,y in points)>self.tune.lookahead_m+.10:
            return False
        ys=[y for _,y in points]
        return median(ys[-2:])-median(ys[:2])>=.065

    @staticmethod
    def _far_bend(track,direction):
        # Forward range (m), not the radial Pure Pursuit target. Require
        # distributed points and signed lateral growth, not merely offset.
        if (direction not in (-1,1) or track.perception_mode!="BEND"
                or track.confidence<.6):
            return False
        points=sorted((x,direction*y) for x,y in track.centerline
                      if .40<=x<=.75 and math.isfinite(y))
        if len(points)<3 or points[-1][0]-points[0][0]<.10:
            return False
        ys=[y for _,y in points]
        return median(ys)>=.08 and median(ys[-2:])-median(ys[:2])>=.065

    @staticmethod
    def _unified_turn_safety(steer,trim,maximum):
        # A threatened wall is an override, not another tracking goal.
        # Do not let opposite nominal steering cancel its away command.
        if trim:
            away=1 if trim>0. else -1
            steer=away*max(away*steer,abs(trim))
        return _clamp(steer,-maximum,maximum)

    def _unified_straight_safety(self,steer,raw_l,raw_r,near,maximum,aligning):
        # Retain the proven proactive clearance authority of the previous
        # straight and post-turn overlay, but only as a risk override.
        if aligning:
            predicted_l=raw_l.distance_m-.12*min(self.guard_left.closing_mps,.5)
            predicted_r=raw_r.distance_m-.12*min(self.guard_right.closing_mps,.5)
            risk=_clamp((.12-min(predicted_l,predicted_r))/.04,0.,1.)
            if risk>0.:
                away=1 if predicted_r<predicted_l else -1
                steer=away*max(away*steer,maximum*.65*risk)
        else:
            for away,raw,guard in ((-1,raw_l,self.guard_left),(1,raw_r,self.guard_right)):
                if raw.distance_m<=near+.04:
                    predicted=raw.distance_m-.12*min(guard.closing_mps,.5)
                    risk=_clamp((near+.02-predicted)/.02,0.,1.)
                    if risk>0.:
                        steer=away*max(away*steer,maximum*.20*risk)
        return _clamp(steer,-maximum,maximum)

    def _unified_fit(self,track,now,dt,raw_l,raw_r,f,front,stop,near,maximum,
                     direction,*,active=False,aligning=False):
        """Shared continuous fit for ordinary approach, turn and exit.

        Recognition/state transitions remain independent of the fit.
        A missing/contradictory observation is never made into a path
        by assuming an unobserved corner radius.
        """
        t=self.tune
        kind=getattr(track,"perception_mode","")
        stamp=track.captured_at_s
        if (not t.unified_path or self.cap_pct>30 or not self.armed
                or kind not in ("STRAIGHT","BEND") or track.confidence<.6
                or not 0<=now-stamp<=.15
                or not raw_l.fresh(now,.15) or not raw_r.fresh(now,.15)
                or not f.fresh(now,.15) or front is None
                or front<=stop+(.0 if active else .10)
                or self.guard_left.active or self.guard_right.active
                or self.guard_left.contact or self.guard_right.contact):
            return None
        points=track.centerline
        bend=kind=="BEND"
        if bend:
            if direction not in (-1,1) or self.cue_direction not in (0,direction):
                return None
            if not active and not aligning:
                # Fresh compatible evidence only. The ordinary entry
                # counter/row/sonar gate still owns committed TURN.
                if (stamp<=self.cue_stamp and not (
                        self.corner==4 and self.armed_direction==direction
                        and self.cue_direction==direction
                        and stamp==self.cue_at==self.cue_stamp)):
                    return None
                if not self._entry_bend_geometry(track,direction):
                    return None
                curv=track.curvature_inv_m
                if ((curv is not None and direction*curv<0.)
                        or not ((curv is not None and direction*curv>=.6)
                                or self._far_bend(track,direction))):
                    return None
            raw=self._observed_path_steer(track)
            if not aligning and self.corner==6 and direction==1:
                # The entrance closure can produce minority points on
                # the wrong branch. Use the witnessed left branch only
                # when it contains distributed, growing lateral data.
                branch=sorted((x,y) for x,y in points if x>0. and y>=0.
                              and math.isfinite(x) and math.isfinite(y)
                              and .15<=math.hypot(x,y)<=.85)
                if (len(branch)>=3 and len(branch)*2>=len(points)
                        and branch[-1][0]-branch[0][0]>=.08
                        and median(y for _,y in branch[-2:])-median(y for _,y in branch[:2])>=.065):
                    points=branch
                elif raw is None or direction*raw<0.:
                    return None
            elif raw is None or direction*raw<0.:
                return None
        elif not active and self.cue_direction:
            return None
        if not active and not self._normal(raw_l.distance_m,raw_r.distance_m):
            return None
        left=raw_l.distance_m-.15*self.guard_left.closing_mps
        right=raw_r.distance_m-.15*self.guard_right.closing_mps
        if self._s_planner is None:
            self._s_planner=SPlanner(self.p.vehicle.wheelbase_m,maximum,t.lookahead_m)
        return self._s_planner.continuous_plan(
            points,self._steer,direction if bend else 0,
            left=left,right=right,max_delta=t.steer_rate*dt,
            allowed_sign=direction if bend else 0,turn_only=bend,
            observed_direction=self.cue_direction if bend else 0,
            max_initial=None if active else maximum*(.65 if aligning else .45),
            clearance=max(.05,near))

    def _early_branch_steer(self,track,direction):
        # Signed distributed observations on the actual upcoming branch.
        # Do not infer a bend from a single point or a noisy global
        # curvature estimate; require lateral growth and forward span.
        if (direction not in (-1,1) or track.perception_mode!="BEND"
                or track.confidence<.6):
            return None
        pts=sorted((x,direction*y) for x,y in track.centerline
                   if math.isfinite(x) and math.isfinite(y)
                   and .25<=x<=.75 and direction*y>=0.)
        if (len(pts)<3 or pts[-1][0]-pts[0][0]<.08
                or pts[0][0]>.55 or median(y for _,y in pts)<.055
                or median(y for _,y in pts[-2:])-median(y for _,y in pts[:2])<.045):
            return None
        # Use median signed curvature over the observed branch rather
        # than an unobserved extrapolation or nearest-point-only pursuit.
        angles=[math.atan2(2*self.p.vehicle.wheelbase_m*y,x*x+y*y)
                for x,y in pts]
        angle=median(angles)
        return direction*angle if angle>=.035 else None

    def _early_steer_safe(self,steer,now,raw_l,raw_r,f,front,stop,near):
        if (not raw_l.fresh(now,.15) or not raw_r.fresh(now,.15)
                or not f.fresh(now,.15) or front is None or front<=stop+.10
                or self.guard_left.active or self.guard_right.active
                or self.guard_left.contact or self.guard_right.contact):
            return False
        left=raw_l.distance_m-.15*self.guard_left.closing_mps
        right=raw_r.distance_m-.15*self.guard_right.closing_mps
        inner,outer=(left,right) if steer>0. else (right,left)
        k=abs(math.tan(steer))/self.p.vehicle.wheelbase_m
        arc=(1.-math.cos(.15*k))/k if k>1e-8 else 0.
        return inner-arc>=max(.12,near+.04) and outer>=max(.08,near+.02)

    def _approach_preview_steer(self,base,track,now,raw_l,raw_r,f,l,r,front,stop,near,maximum):
        """Bounded first-frame camera feedforward before committed TURN.

        Use the actual observed path, not a guessed corner radius or a
        synthetic OPENING arc. The ordinary entry state machine is
        unchanged. This is a low-speed advisory overlay, not clearance
        certification or localization.
        """
        t=self.tune
        d=self.expected
        if (not t.approach_preview or self.cap_pct>30 or not self.armed
                or self.phase not in ("STRAIGHT","PREPARE") or self.turn_at is not None
                or self.post_turn_dir or d not in (-1,1)
                or track.perception_mode!="BEND" or track.confidence<.6
                or self.cue_direction not in (0,d)
                or not 0<=now-track.captured_at_s<=.15
                or (track.captured_at_s<=self.cue_stamp and not (
                    self.corner==4 and self.armed_direction==d and self.cue_direction==d
                    and track.captured_at_s==self.cue_at==self.cue_stamp))
                or self.path_steer_rad is None or d*self.path_steer_rad<.035
                or not self._entry_bend_geometry(track,d)
                or not raw_l.fresh(now,.15) or not raw_r.fresh(now,.15)
                or not f.fresh(now,.15) or front is None or front<=stop+.10
                or not self._normal(raw_l.distance_m,raw_r.distance_m)
                or self._opening(raw_l.distance_m,raw_r.distance_m)
                or self.guard_left.active or self.guard_right.active
                or self.guard_left.contact or self.guard_right.contact):
            return base
        # Do not amplify a direction-constrained refit of an initially
        # opposite path before TURN. Require the original signed fit.
        raw_path=self._observed_path_steer(track)
        if raw_path is None or d*raw_path<.035:
            return base
        # Signed path geometry and curvature must agree. Far bend
        # evidence is accepted only with real distributed points.
        curvature=track.curvature_inv_m
        if ((curvature is not None and d*curvature<0.)
                or not ((curvature is not None and d*curvature>=.6)
                        or self._far_bend(track,d))):
            return base
        inner,outer=((raw_l,raw_r) if d>0 else (raw_r,raw_l))
        gi,go=((self.guard_left,self.guard_right) if d>0 else
               (self.guard_right,self.guard_left))
        inner_gap=inner.distance_m-.15*gi.closing_mps
        outer_gap=outer.distance_m-.15*go.closing_mps
        inner_floor=max(.12,near+.04)
        outer_floor=max(.075,near+.015)
        if (min(l,r)<outer_floor or inner_gap<=inner_floor
                or outer_gap<=outer_floor):
            return base
        pts=[math.hypot(x,y) for x,y in track.centerline
             if x>0. and math.isfinite(x) and math.isfinite(y)
             and d*y>=0.]
        if not pts:
            return base
        # Scale with observed distance (not the distance to the front
        # wall), steer magnitude, and available predicted inner space.
        # Never replace a stronger safe away-wall correction with a
        # weaker same-direction command.
        distance=min(pts)
        proximity=_clamp((.55-distance)/.30,0.,1.)
        weight=(.25+.40*proximity)*_clamp((inner_gap-inner_floor)/.05,0.,1.)
        if weight<=0.:
            return base
        camera=d*min(maximum*.45,d*self.path_steer_rad)
        blended=(1.-weight)*base+weight*camera
        if d*blended<=d*base:
            return base
        # Short command-arc lateral allowance: retain the inner floor.
        # Do not interpret it as swept body clearance.
        steer=_clamp(blended,-maximum*.45,maximum*.45)
        k=abs(math.tan(steer))/self.p.vehicle.wheelbase_m
        lateral=(1.-math.cos(.15*k))/k if k>1e-8 else 0.
        if d*steer>0. and inner_gap-lateral<inner_floor:
            return base
        self.approach_weight=weight
        self.approach_target=camera
        return steer

    def _c6_preview_steer(self,track,steer,now,raw_l,raw_r,front,stop,maximum):
        """Fit the observed left branch, not the entrance closure wall.

        The C6 prior is a single left turn, not a fixed radius or a
        mapped wall position. Preserve the existing pursuit command
        unless a physically bounded tighter candidate fits real points.
        """
        if (self.corner!=6 or self._turn_dir!=1 or self.cap_pct>30
                or not self.tune.s_curve_path or not self.tune.priority_side_near_m
                or track.perception_mode!="BEND" or track.confidence<.6
                or self.cue_direction not in (0,1)
                or not 0<=now-track.captured_at_s<=.15
                or track.captured_at_s<self.turn_at or steer<0.
                or front<=stop+.05):
            return steer
        left=raw_l.distance_m-.15*self.guard_left.closing_mps
        right=raw_r.distance_m-.15*self.guard_right.closing_mps
        if left<.12 or right<.06:
            return steer
        points=sorted((x,y) for x,y in track.centerline
                      if math.isfinite(x) and math.isfinite(y) and x>0.
                      and .15<=math.hypot(x,y)<=.85)
        branch=[(x,y) for x,y in points if y>=0.]
        if (len(branch)<3 or len(branch)*2<len(points)
                or branch[-1][0]-branch[0][0]<.08
                or median(y for _,y in branch[-2:])-median(y for _,y in branch[:2])<.065):
            return steer
        if self._s_planner is None:
            self._s_planner=SPlanner(self.p.vehicle.wheelbase_m,maximum,self.tune.lookahead_m)
        plan=self._s_planner.plan(branch,self._steer,1,left=left,right=right,
                                  observed_direction=1,preview=True,
                                  allowed_sign=1,turn_only=True)
        if plan is None or plan.error_m>.08:
            return steer
        return max(steer,min(maximum,plan.steering))

    def _observed_path_steer(self,track,direction=0):
        # Same rear-axle Pure Pursuit geometry as FusionController.
        # Only real wall-fit paths, never the OPENING synthetic arc.
        if (getattr(track,"perception_mode","") not in ("BEND","STRAIGHT")
                or track.confidence<.6):
            return None
        # Direction-constrained retry uses only observed same-side points.
        # No reflection, invented arc, or relaxation of the point-count gate.
        points=sorted((math.hypot(x,y),x,y) for x,y in track.centerline
                      if x>0 and (not direction or direction*y>=0.))
        if len(points)<3 or points[-1][0]<.75*self.tune.lookahead_m:
            return None
        target=self.tune.lookahead_m
        r,x,y=points[-1]
        for i,(r,x,y) in enumerate(points):
            if r>=target:
                if i and r>points[i-1][0]:
                    r0,x0,y0=points[i-1]
                    f=_clamp((target-r0)/(r-r0),0.,1.)
                    x,y=x0+f*(x-x0),y0+f*(y-y0)
                break
        return math.atan2(2*self.p.vehicle.wheelbase_m*y,x*x+y*y)

    def _stable_line_steer(self,l,r,pair,near,maximum,offset,raw_l,raw_r,now):
        # Advisory outside line: reserve 3 cm above the hard near limit.
        # At nominal 45 cm width/15 cm car this limits +6 cm to +4 cm.
        # D acts on lateral motion, not changes in target/deadband.
        self.target_offset=min(offset,max(0.,(l+r)/2-(near+.03)))
        position=(l-r)/2
        error=position-self.target_offset
        error=math.copysign(max(0.,abs(error)-.015),error)
        if self._pair_new(pair,self.last_pair):
            if self.last_pair is not None and self.last_error is not None:
                interval=max(pair)-max(self.last_pair)
                if 0<interval<=.30:
                    rate=_clamp((position-self.last_error)/interval,-.30,.30)
                    self.last_rate=.55*self.last_rate+.45*rate
                else:
                    self.last_rate=0.
            else:
                self.last_rate=0.
            self.last_pair,self.last_error=pair,position
        steer=min(self.tune.center_kp,1.5)*error+max(self.tune.center_kd,.45)*self.last_rate
        limit=maximum*.20
        # Proactive, bounded away steering with no bias-related duty cut.
        # Do not use a single distant echo to authorize a speed increase.
        for d,raw,guard in ((-1,raw_l,self.guard_left),(1,raw_r,self.guard_right)):
            if raw.fresh(now,.15) and raw.distance_m<=near+.04:
                predicted=raw.distance_m-.12*min(guard.closing_mps,.5)
                fraction=_clamp((near+.02-predicted)/.02,0.,1.)
                if fraction>0:
                    steer=d*max(d*steer,limit*fraction)
        return _clamp(steer,-limit,limit)

    def _turn_clearance_feedback(self,inner,outer,pair):
        t=self.tune
        if inner is None or outer is None:
            self.turn_pair=self.turn_error=None
            self.turn_error_rate=0.
            # Do not add steering toward an unobserved inner wall.
            return 0.
        error=max(0.,t.turn_clearance_m-outer)-max(0.,t.turn_clearance_m-inner)
        if self._pair_new(pair,self.turn_pair):
            if self.turn_pair is not None and self.turn_error is not None:
                interval=max(pair)-max(self.turn_pair)
                if 0<interval<=.30:
                    rate=_clamp((error-self.turn_error)/interval,-.5,.5)
                    self.turn_error_rate=.5*self.turn_error_rate+.5*rate
                else:
                    self.turn_error_rate=0.
            self.turn_pair,self.turn_error=pair,error
        # Current close-side proportional term must dominate opposing D.
        feedback=t.turn_clearance_kp*error+t.turn_clearance_kd*self.turn_error_rate
        if error<0:
            feedback=min(0.,feedback)
        elif error>0:
            feedback=max(0.,feedback)
        return _clamp(feedback,-.35,.25)

    def _line_steer(self,l,r,pair,near,maximum,offset):
        t=self.tune
        # The opt-in 6 cm target trades 2 cm of the former 3 cm
        # clearance reserve for a wider corner approach. Never reduce
        # the actual near-wall guard; shrink the target in narrow lanes.
        reserve=max(.01,.03-max(0.,offset-.04))
        self.target_offset=min(offset,max(0.,(l+r)/2-(near+reserve)))
        error=(l-r)/2-self.target_offset
        if offset>.04:
            # One centimeter deadband for the optional wider racing line.
            error=math.copysign(max(0.,abs(error)-.01),error)
        if self._pair_new(pair,self.last_pair):
            if self.last_pair is not None and self.last_error is not None:
                interval=max(pair)-max(self.last_pair)
                if 0<interval<=.30:
                    self.last_rate=.5*self.last_rate+.5*_clamp((error-self.last_error)/interval,-.5,.5)
                else:
                    self.last_rate=0.
            self.last_pair,self.last_error=pair,error
        return _clamp(t.center_kp*error+t.center_kd*self.last_rate,
                      -maximum*t.priority_straight_steer_frac,
                      maximum*t.priority_straight_steer_frac)

    def _emit(self,dbg,steer,pct,mode,dt):
        self.requested=steer
        dbg.mode=mode
        dbg.target_pwm=min(self.cap_pct,pct)/100.
        rate=self.tune.steer_rate
        if mode=="PRIORITY_S_CURVE" and self.cap_pct<=30:
            rate=max(rate,12.)
        self._steer+=_clamp(steer-self._steer,-rate*dt,rate*dt)
        # Immediate hard stop lives in _stop/supervisor; ordinary targets
        # retain the previous acceleration and deceleration limits.
        self._pwm+=_clamp(dbg.target_pwm-self._pwm,
                          -self.p.speed.max_decel_per_s*dt,self.tune.accel_pwm_s*dt)
        return ControlCommand(_clamp(self._pwm,0.,1.),self._steer)
