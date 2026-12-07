"""M1: low-speed angled-sonar field candidate; no racing camera.

Uses the existing race loop, GPIO drivers, measured steering map, recorder and
supervisor. The old measurement file is read-only: the new mount calibration
below is separate because the legacy FusionParams assumes lateral sensors
behind the body front. Only 30% PWM is authorized by this candidate.
"""
import argparse
import csv
import json
import math
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from racing.interfaces import ControlCommand, RangeStatus
from racing.fusion.controller import StepDebug
from racing.fusion.params import FusionParams, HardwareParams
from racing.field.supervisor import SupervisorParams, SupervisedController, SupervisorStop


@dataclass(frozen=True)
class AngledCalibration:
    # 2026-12-06 second measurement ONLY (first had a connector fault).
    left_x_m: float = .240
    right_x_m: float = .240
    left_y_m: float = .065
    right_y_m: float = -.065
    left_yaw_deg: float = 60.
    right_yaw_deg: float = -60.
    front_x_m: float = .261
    left_ref_m: float = .1655
    right_ref_m: float = .1726
    offset_gain: float = .539
    max_age_s: float = .18
    range_m: float = 1.
    wall_max_m: float = .30
    near_m: float = .09
    contact_m: float = .040
    # Provisional low-speed hard floor, only for the confirmed outer wall.
    corner_outer_contact_m: float = .030
    nominal_centerline_radius_m: float = .38
    nominal_track_width_m: float = .45
    corner_full_lock_gap_m: float = .070
    front_turn_m: float = .52
    # Front-assisted left bend: distinct near echoes plus a confirmed opening.
    left_front_prepare_m: float = .65
    left_front_hold_s: float = .30
    turn_loss_hold_s: float = .18
    # Allow several pings to recover, but do not drive blindly beyond hold.
    turn_reacquire_s: float = .45
    # Both side echoes can be valid but beyond the straight-wall cutoff.
    # Briefly continue an already confirmed turn at low duty, never start
    # a turn from this ambiguous geometry and never extend this window on
    # repeated wide echoes alone.
    turn_wide_bridge_s: float = .80
    turn_max_s: float = 5.
    turn_exit_band_m: float = .025
    turn_exit_samples: int = 2
    # A normal bend must see both walls return. The open finish after a
    # front-assisted left bend is the exception, with stronger evidence.
    open_exit_samples: int = 4
    open_exit_min_s: float = 1.2
    # Open-finish signature must be established at turn entry, then the
    # outer echo must recede before it can qualify as a return to straight.
    open_exit_receded_m: float = .20
    open_exit_receded_samples: int = 2
    open_arc_relax_min_s: float = .60
    open_arc_clear_front_m: float = .70
    open_arc_relax_outer_m: float = .26
    open_arc_min_fraction: float = .88
    # General bend widening is opt-in for the fast pacing experiment.
    general_arc_relax_fraction: float = 0.
    # V6 opt-in: bounded steering preparation, not a new turn latch.
    early_turn_enabled: bool = False
    early_turn_v2_enabled: bool = False
    # Hybrid only: known first corner is left; preserve near-wall avoidance.
    first_left_only: bool = False
    segment_s_exit: bool = False
    segment_fast_approach: bool = False
    segment_arc_relief: float = .12
    corner_flow: bool = False
    # Positive physical offset to the right of the straight centreline.
    straight_right_offset_m: float = 0.
    outer_near_m: float = .125
    # Right-turn-only C5 correction: confirmed right opening plus earlier
    # outer-wall approach. Preserve the validated left-turn thresholds.
    right_outer_near_m: float = .160
    right_full_lock_m: float = .140
    corner_diff_m: float = .085


@dataclass(frozen=True)
class AngledTuning:
    kp: float = 3.
    kd: float = .15
    derivative_tau_s: float = .08
    rate_rad_s: float = 6.
    cap_pct: float = 30.
    floor_pct: float = 25.

    def __post_init__(self):
        if not all(math.isfinite(v) for v in asdict(self).values()):
            raise ValueError("nonfinite tuning")
        if not (0 < self.kp <= 8 and 0 <= self.kd <= .6
                and self.derivative_tau_s > 0 and self.rate_rad_s > 0
                and 0 < self.floor_pct <= self.cap_pct <= 30):
            raise ValueError("M1 tuning/cap outside limits")


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def nominal_outer_clearance(distance_m, c):
    """Tangent-pose circular outer-wall model, steering heuristic only.

    Rear axle at origin; outer sensor x=.24, |y|=.065, yaw=60 deg.
    Includes approximate body, sensor mount and bumper envelope.
    Not a guaranteed clearance bound: heading, echo beam and wall shape vary.
    """
    radius = c.nominal_centerline_radius_m+c.nominal_track_width_m/2
    x = c.left_x_m+distance_m*math.cos(math.radians(c.left_yaw_deg))
    y = c.left_y_m+distance_m*math.sin(math.radians(c.left_yaw_deg))
    if x >= radius:
        return None
    rear_radius = math.sqrt(radius*radius-x*x)-y
    if rear_radius <= 0:
        return None
    envelope = max(math.hypot(px,rear_radius+py) for px,py in
                   ((.21,.075),(.24,.065),(.27,.025),(-.04,.075)))
    return radius-envelope


class AngledController:
    """Pure controller. Positive radians steer LEFT (Car.steer sign is opposite)."""

    def __init__(self, p, calibration=None, tuning=None):
        self.p = p
        self.c = calibration or AngledCalibration()
        self.t = tuning or AngledTuning()
        self.reset()

    def reset(self):
        self.debug = StepDebug()
        self._stamps = {"left": None, "right": None}
        self._open_count = {"left": 0, "right": 0}
        self._front_stamp = None
        self._front_timeouts = 0
        self._last_front_ok = None
        self._front_near_count = 0
        self._front_clear_count = 0
        self._last_near_front_at = None
        self._front_left_assist = False
        self._first_left_complete = False
        self._last_right_completed_at = -math.inf
        self._d2_inside_samples={}
        self._d2_inside_previous={}
        self._segment_c6 = False
        self._segment_c6_clear_count = 0
        self._segment_c6_clear_stamp = None
        self._segment_c6_relaxed = False
        self._segment_pair_at=-math.inf
        self._segment_pair_stamps=None
        self._segment_pair_count=0
        self._segment_preview_dir=0
        self._segment_preview_until=-math.inf
        self._segment_preview_stamp=-math.inf
        self._segment_recent_duty=0.
        self._reset_turn()
        self._pd_mode = None
        self._pd_stamps = None
        self._pd_error = 0.
        self._pd_time = None
        self._d = 0.
        self._last_now = None
        self._steer = 0.
        self._evidence = 0
        self._lead_reset()

    def _lead_reset(self):
        self._lead_samples={"left":None,"right":None}
        self._lead_previous={"left":None,"right":None}
        self._lead_center_stamps=None
        self._lead_center_count=0
        self._lead_center_at=-math.inf
        self._lead_pair_stamps=None
        self._lead_dir=0
        self._lead_until=-math.inf
        self._lead_active=0
        self._lead_source=""
        self._lead_wide_dir=0
        self._lead_wide_at=-math.inf
        self._lead_wide_armed=False

    def _reset_turn(self):
        self._turn_dir = 0
        self._turn_started = None
        self._turn_seen = None
        self._turn_fraction = .92
        self._turn_open_exit_allowed = False
        self._turn_outer_receded = False
        self._turn_recede_count = 0
        self._turn_recede_stamp = None
        self._exit_count = 0
        self._exit_stamps = None
        self._exit_kind = None

    def _exit_observed(self, kind, stamps, required=None):
        # Count distinct observations, not control loop iterations.
        if kind != self._exit_kind:
            self._exit_kind, self._exit_count, self._exit_stamps = kind,0,None
        if self._exit_stamps is None or all(a > b for a,b in zip(stamps,self._exit_stamps)):
            self._exit_count += 1
            self._exit_stamps = stamps
        return self._exit_count >= (required if required is not None else self.c.turn_exit_samples)

    def _side(self, name, sample, now):
        c = self.c
        age_ok = 0 <= now - sample.captured_at_s <= c.max_age_s
        stamp = sample.captured_at_s
        previous = self._stamps[name]
        if previous is None or stamp > previous:
            self._stamps[name] = stamp
            wide = age_ok and (sample.status == RangeStatus.TIMEOUT or
                   (sample.status == RangeStatus.OK and
                    c.wall_max_m < sample.distance_m <= c.range_m))
            self._open_count[name] = self._open_count[name] + 1 if wide else 0
        elif stamp < previous:
            self._open_count[name] = 0
            return None, False
        if not age_ok:
            return None, False
        if sample.status == RangeStatus.OK and sample.distance_m <= c.wall_max_m:
            return sample.distance_m, False
        return None, self._open_count[name] >= 2 and (
            sample.status == RangeStatus.TIMEOUT or
            (sample.status == RangeStatus.OK and
             c.wall_max_m < sample.distance_m <= c.range_m))

    def _pd(self, mode, error, stamps):
        # Recalculate P on new readings, D only after all active samples
        # have advanced. Do not manufacture dt for a repeated/stale sample.
        if self._pd_mode != mode:
            self._pd_mode = mode
            self._pd_stamps = None
            self._pd_time = None
            self._d = 0.
        if self._pd_stamps is None or all(a > b for a,b in zip(stamps, self._pd_stamps)):
            at = max(stamps)
            if self._pd_time is not None:
                dt = at - self._pd_time
                if 0 < dt <= .25:
                    rate = clamp((error-self._pd_error)/dt, -1.5, 1.5)
                    self._d += dt/(self.t.derivative_tau_s+dt)*(rate-self._d)
                else:
                    self._d = 0.
            self._pd_error, self._pd_time, self._pd_stamps = error, at, stamps
        return self.t.kp*error + self.t.kd*self._d

    def _stop(self, mode):
        self.debug.mode = mode
        self._pd_mode = None
        self._steer = 0.
        self._evidence = 0
        self._front_left_assist = False
        self._reset_turn()
        self._front_near_count = 0
        self._front_clear_count = 0
        self._last_near_front_at = None
        self._lead_reset()
        return ControlCommand(0., 0.)

    def _observe_open_arc(self, outer_sample, opening, now_s):
        c = self.c
        if self._turn_dir != 1 or not self._turn_open_exit_allowed:
            return
        stamp = outer_sample.captured_at_s
        if self._turn_recede_stamp is None or stamp > self._turn_recede_stamp:
            self._turn_recede_stamp = stamp
            receded = (opening and outer_sample.fresh(now_s,c.max_age_s) and
                       c.open_exit_receded_m <= outer_sample.distance_m <= c.range_m)
            self._turn_recede_count = self._turn_recede_count+1 if receded else 0
            if self._turn_recede_count >= c.open_exit_receded_samples:
                self._turn_outer_receded = True

    def _pause_turn(self, now_s):
        self._exit_count,self._exit_stamps,self._exit_kind = 0,None,None
        if (self._turn_dir and self._turn_seen is not None and
                now_s-self._turn_seen <= self.c.turn_reacquire_s and
                now_s-self._turn_started <= self.c.turn_max_s):
            self.debug.mode = "ANGLED_TURN_PAUSE"
            self.debug.turn_dir = self._turn_dir
            return ControlCommand(0.,self._steer)
        return self._stop("ANGLED_TURN_EVIDENCE_LOST")

    def _opening_lead(self,sensors,now,l,r):
        """V8: one fresh opening AND independently closing outer range,
        after a stable paired corridor. No new turn latch on a lone echo.
        """
        c=self.c
        if not c.early_turn_v2_enabled:
            return 0,0.
        if now-self._lead_center_at>.45:
            self._lead_wide_dir=0
            self._lead_wide_armed=False
            return 0,0.
        for direction,inside,outside,outer,ref in (
                (1,"left","right",r,c.right_ref_m),
                (-1,"right","left",l,c.left_ref_m)):
            a,b=getattr(sensors,inside),getattr(sensors,outside)
            pa,pb=self._lead_previous[inside],self._lead_previous[outside]
            wide=(0<=now-a.captured_at_s<=c.max_age_s
                  and (a.status==RangeStatus.TIMEOUT or
                       (a.status==RangeStatus.OK and c.wall_max_m<a.distance_m<=c.range_m)))
            if not (wide and outer is not None and .10<outer<=.18
                    and b.fresh(now,c.max_age_s)):
                continue
            ir=c.left_ref_m if direction==1 else c.right_ref_m
            if (pa is not None and pa.status==RangeStatus.OK
                    and abs(pa.distance_m-ir)<=.045
                    and .04<=a.captured_at_s-pa.captured_at_s<=.15
                    and a.captured_at_s>self._lead_wide_at):
                self._lead_wide_dir=direction
                self._lead_wide_at=a.captured_at_s
                self._lead_wide_armed=False
            if self._lead_wide_dir!=direction or not 0<=now-self._lead_wide_at<=.19:
                continue
            if (pb is not None and pb.status==RangeStatus.OK
                    and abs(pb.distance_m-ref)<=.045
                    and .04<=b.captured_at_s-pb.captured_at_s<=.15
                    and b.captured_at_s>=self._lead_wide_at-.10
                    and pb.distance_m-outer>=.018 and outer<=ref-.015):
                self._lead_wide_armed=True
            if self._lead_wide_armed and outer<=ref-.015:
                self._lead_active=direction
                self._lead_source="opening_outer_trend"
                return direction,.70
        return 0,0.

    def _early_turn(self,sensors,now,l,r,front):
        """V6: distinguish coherent corner approach from a lone missing echo.
        Only prepare after a recent stable two-wall corridor. A preview is
        short-lived, low-duty and cannot establish a turn by itself.
        """
        c=self.c
        self._lead_active=0
        self._lead_source=""
        if not c.early_turn_enabled:
            return 0,0.
        if self._turn_dir:
            # No anticipation during S handoff or an established turn.
            self._lead_reset()
            return 0,0.
        for name in ("left","right"):
            sample=getattr(sensors,name)
            last=self._lead_samples[name]
            if last is None or sample.captured_at_s>last.captured_at_s:
                self._lead_previous[name]=last
                self._lead_samples[name]=sample
            elif sample.captured_at_s<last.captured_at_s:
                self._lead_reset()
                return 0,0.
        f=sensors.front
        if not (f.fresh(now,c.max_age_s) and front is not None
                and .55<front<=c.range_m):
            self._lead_dir=0
            self._lead_until=-math.inf
            self._lead_center_count=0
            self._lead_center_at=-math.inf
            self._lead_center_stamps=None
            self._lead_wide_dir=0
            self._lead_wide_armed=False
            return 0,0.
        pair=(l is not None and r is not None and l>.10 and r>.10
              and abs(sensors.left.captured_at_s-sensors.right.captured_at_s)<=.10)
        if pair:
            stamps=(sensors.left.captured_at_s,sensors.right.captured_at_s)
            centered=(abs(l-c.left_ref_m)<=.025 and abs(r-c.right_ref_m)<=.025)
            if centered:
                self._lead_wide_dir=0
                self._lead_wide_armed=False
                if self._lead_center_stamps is None or all(
                        a>b for a,b in zip(stamps,self._lead_center_stamps)):
                    self._lead_center_count+=1
                    self._lead_center_stamps=stamps
                    if self._lead_center_count>=2:
                        self._lead_center_at=now
                self._lead_dir=0
                self._lead_until=-math.inf
                return 0,0.
            else:
                self._lead_center_count=0
                self._lead_center_stamps=None
            # Both current echoes must be new relative to their own last
            # distinct observations. They need not arrive on the same tick.
            if now-self._lead_center_at<=.35:
                for direction,inside,outside,ir,orr in (
                        (1,"left","right",c.left_ref_m,c.right_ref_m),
                        (-1,"right","left",c.right_ref_m,c.left_ref_m)):
                    a,b=getattr(sensors,inside),getattr(sensors,outside)
                    pa,pb=self._lead_previous[inside],self._lead_previous[outside]
                    if not (pa is not None and pb is not None
                            and pa.status==RangeStatus.OK and pb.status==RangeStatus.OK
                            and .04<=a.captured_at_s-pa.captured_at_s<=.15
                            and .04<=b.captured_at_s-pb.captured_at_s<=.15
                            and abs(pa.distance_m-ir)<=.035
                            and abs(pb.distance_m-orr)<=.035):
                        continue
                    if (a.distance_m>=ir+.025 and b.distance_m<=orr-.020
                            and a.distance_m-pa.distance_m>=.025
                            and pb.distance_m-b.distance_m>=.018):
                        if stamps!=self._lead_pair_stamps:
                            self._lead_pair_stamps=stamps
                            self._lead_dir=direction
                            self._lead_until=now+.18
                        break
            if (self._lead_dir and now<self._lead_until
                    and now-self._lead_center_at<=.35):
                inside=l if self._lead_dir==1 else r
                outside=r if self._lead_dir==1 else l
                ir=c.left_ref_m if self._lead_dir==1 else c.right_ref_m
                orr=c.right_ref_m if self._lead_dir==1 else c.left_ref_m
                if inside>=ir+.025 and .10<outside<=orr-.020:
                    self._lead_active=self._lead_dir
                    self._lead_source="paired_trend"
                    return self._lead_dir,.55
        elif self._lead_dir and now<self._lead_until:
            # A first wide/timeout echo is only supporting evidence after
            # the paired trend, never an independent start or S cue.
            inside=sensors.left if self._lead_dir==1 else sensors.right
            outside=sensors.right if self._lead_dir==1 else sensors.left
            inside_before=self._lead_previous["left" if self._lead_dir==1 else "right"]
            outer= r if self._lead_dir==1 else l
            if (inside_before is not None and inside_before.status==RangeStatus.OK
                    and inside.captured_at_s>inside_before.captured_at_s
                    and 0<=now-inside.captured_at_s<=c.max_age_s
                    and (inside.status==RangeStatus.TIMEOUT or
                         (inside.status==RangeStatus.OK and c.wall_max_m<inside.distance_m<=c.range_m))
                    and outer is not None and .09<outer<=.18
                    and outside.fresh(now,c.max_age_s)):
                self._lead_active=self._lead_dir
                self._lead_source="opening_after_trend"
                return self._lead_dir,.80
        self._lead_dir=0
        self._lead_until=-math.inf
        return self._opening_lead(sensors,now,l,r)

    def _segment_opening_preview(self,sensors,now,l,r,front):
        """Bounded steering preparation at the first opening, not a turn latch."""
        c=self.c
        if not c.segment_fast_approach or self._turn_dir:
            self._segment_preview_dir=0
            self._segment_pair_count=0
            self._segment_pair_at=-math.inf
            self._segment_pair_stamps=None
            return 0,0.
        a,b=sensors.left,sensors.right
        paired=(l is not None and r is not None and
                abs(l-c.left_ref_m)<=.035 and abs(r-c.right_ref_m)<=.035
                and abs(a.captured_at_s-b.captured_at_s)<=.10)
        if paired:
            stamps=(a.captured_at_s,b.captured_at_s)
            if self._segment_pair_stamps is None or all(x>y for x,y in zip(stamps,self._segment_pair_stamps)):
                self._segment_pair_count+=1
                self._segment_pair_stamps=stamps
                if self._segment_pair_count>=2:self._segment_pair_at=now
            self._segment_preview_dir=0
            return 0,0.
        self._segment_pair_count=0
        f=sensors.front
        if not (front is not None and front>.65 and
                (f.fresh(now,.18) or (f.status==RangeStatus.TIMEOUT
                 and self._last_front_ok is not None and self._last_front_ok.fresh(now,.18)))):
            return 0,0.
        for direction,inside,outside,outer,ir,orr in (
                (1,'left','right',r,c.left_ref_m,c.right_ref_m),
                (-1,'right','left',l,c.right_ref_m,c.left_ref_m)):
            if direction<0 and c.first_left_only and not self._first_left_complete:continue
            raw=getattr(sensors,inside)
            out=getattr(sensors,outside)
            old=self._lead_previous[inside]
            wide=(raw.fresh(now,.12) and .45<raw.distance_m<=c.range_m)
            missing=(raw.status==RangeStatus.TIMEOUT and 0<=now-raw.captured_at_s<=.12)
            if not ((wide or missing) and outer is not None and .11<=outer<=.20
                    and out.fresh(now,.12) and abs(raw.captured_at_s-out.captured_at_s)<=.10):
                continue
            if (self._segment_preview_dir==direction and now<=self._segment_preview_until):
                return direction,.82
            if not (self._segment_recent_duty>=60. and 0<=now-self._segment_pair_at<=.25
                    and old is not None and old.status==RangeStatus.OK
                    and abs(old.distance_m-ir)<=.035
                    and .04<=raw.captured_at_s-old.captured_at_s<=.15
                    and raw.captured_at_s>self._segment_preview_stamp):
                continue
            if missing and outer>orr-.009:
                continue
            self._segment_preview_dir=direction
            self._segment_preview_stamp=raw.captured_at_s
            self._segment_preview_until=now+.11
            return direction,.82 if wide else .65
        return 0,0.

    def step(self, sensors, track, now_s):
        c, t = self.c, self.t
        limit = self.p.vehicle.max_steering_rad
        dt = .032 if self._last_now is None else now_s-self._last_now
        self._last_now = now_s
        self.debug = StepDebug()
        self._evidence = 0
        self._lead_active=0
        self._lead_source=""
        l, lo = self._side("left", sensors.left, now_s)
        r, ro = self._side("right", sensors.right, now_s)
        f = sensors.front
        if self._front_stamp is None or f.captured_at_s > self._front_stamp:
            self._front_stamp = f.captured_at_s
            self._front_timeouts = self._front_timeouts+1 if f.status == RangeStatus.TIMEOUT else 0
            near = f.fresh(now_s,c.max_age_s) and f.distance_m <= c.left_front_prepare_m
            self._front_near_count = self._front_near_count+1 if near else 0
            clear = (f.fresh(now_s,c.max_age_s) and
                     c.open_arc_clear_front_m < f.distance_m <= c.range_m)
            self._front_clear_count = self._front_clear_count+1 if clear else 0
            if near:
                self._last_near_front_at = f.captured_at_s
        front = f.distance_m if f.fresh(now_s,c.max_age_s) and f.distance_m <= c.range_m else None
        if front is not None:
            self._last_front_ok = f
        front_far = (f.status == RangeStatus.TIMEOUT and self._front_timeouts >= 2
                     and 0 <= now_s-f.captured_at_s <= c.max_age_s)
        # A single lost long-range echo may use the last genuinely fresh
        # observation; the independent supervisor retains its original stamp.
        if front is None and not front_far and f.status == RangeStatus.TIMEOUT:
            last = self._last_front_ok
            if (last is not None and last.fresh(now_s,c.max_age_s)
                    and last.distance_m > c.front_turn_m):
                front = last.distance_m
        d = self.debug
        d.left_ok, d.right_ok, d.front_ok = l is not None, r is not None, front is not None
        d.opening_side = 1 if lo and not ro else -1 if ro and not lo else 0
        if dt <= 0 or dt > .25:
            return self._stop("ANGLED_LOOP")
        if front is None and not front_far:
            if self._turn_dir:
                return self._pause_turn(now_s)
            return self._stop("ANGLED_FRONT_UNKNOWN")
        if front is not None and front <= self.p.speed.front_stop_m:
            return self._stop("ANGLED_FRONT_STOP")
        # Relax only the *outer* wall in an already confirmed turn with
        # fresh opening evidence. Straight, inner and uncertain-side limits
        # remain unchanged. The independent raw floor still applies.
        left_contact = c.corner_outer_contact_m if self._turn_dir == -1 and ro else c.contact_m
        right_contact = c.corner_outer_contact_m if self._turn_dir == 1 and lo else c.contact_m
        if ((l is not None and l <= left_contact) or
                (r is not None and r <= right_contact)):
            return self._stop("ANGLED_SIDE_STOP")
        if l is None and r is None:
            if self._turn_dir:
                # Wide valid echoes are different from missing/invalid
                # readings. C6 can have both walls outside the 30 cm
                # straight-PD gate. Preserve the known direction only while
                # all three actual echoes are fresh and clearance is checked.
                both_wide = all(
                    sample.fresh(now_s,c.max_age_s) and
                    c.wall_max_m < sample.distance_m <= c.range_m
                    for sample in (sensors.left,sensors.right))
                if (both_wide and f.fresh(now_s,c.max_age_s)
                        and front is not None and self._turn_seen is not None
                        and now_s-self._turn_seen <= c.turn_wide_bridge_s
                        and now_s-self._turn_started <= c.turn_max_s):
                    # Do NOT update _turn_seen: wide echoes do not establish
                    # a new turn or justify an unbounded blind continuation.
                    self._exit_count,self._exit_stamps,self._exit_kind = 0,None,None
                    self._observe_open_arc(sensors.right,lo,now_s)
                    goal = self._turn_dir*self._turn_fraction*limit
                    # A wide left-arc exit can oversteer at full lock when
                    # both wall rays recede. Only ease an established left
                    # turn after two distinct genuinely long front returns.
                    # This changes steering, not speed or the bridge deadline.
                    if (c.first_left_only and self._turn_dir==1
                            and now_s-self._turn_started>=.60
                            and front>.80 and self._front_clear_count>=2
                            and sensors.left.distance_m>.45
                            and sensors.right.distance_m>.30):
                        goal*=.75
                    self._steer = clamp(goal,self._steer-t.rate_rad_s*dt,
                                        self._steer+t.rate_rad_s*dt)
                    self._evidence = self._turn_dir
                    d.mode = "ANGLED_CORNER_WIDE"
                    d.turn_dir,d.turn_source = self._turn_dir,"ultrasonic"
                    d.ultrasonic_steer,d.target_pwm = self._steer,t.floor_pct/100.
                    return ControlCommand(t.floor_pct/100.,self._steer)
                return self._pause_turn(now_s)
            return self._stop("ANGLED_NO_WALL")

        if l is not None and r is not None:
            mode = "ANGLED_PAIR"
            error = c.offset_gain*(l-r-c.left_ref_m+c.right_ref_m)
            stamps = (sensors.left.captured_at_s, sensors.right.captured_at_s)
        elif r is not None:
            mode = "ANGLED_RIGHT_WALL"
            error = 2*c.offset_gain*(c.right_ref_m-r)
            stamps = (sensors.right.captured_at_s,)
        else:
            mode = "ANGLED_LEFT_WALL"
            error = 2*c.offset_gain*(l-c.left_ref_m)
            stamps = (sensors.left.captured_at_s,)
        goal = self._pd(mode,error,stamps)
        d.offset_m = error
        front_near = front is not None and front <= c.front_turn_m

        # An open side at the start is not a turn cue by itself.
        # Corner assistance requires an outer wall plus front/near-wall evidence.
        # A confirmed left opening with a receding/oblique outer wall can
        # require earlier steering. Far front reflections must not immediately
        # reverse this turn. Keep the assist only while local side evidence
        # persists and a near front echo was received within the bounded window.
        recent_near = (self._last_near_front_at is not None and
                       0 <= now_s-self._last_near_front_at <= c.left_front_hold_s)
        if not (lo and r is not None and recent_near):
            self._front_left_assist = False
        if (lo and r is not None and r > c.outer_near_m and
                self._front_near_count >= 2 and recent_near and
                now_s-self._last_near_front_at <= c.max_age_s):
            self._front_left_assist = True
        lead,lead_fraction=self._early_turn(sensors,now_s,l,r,front)
        pre,pre_fraction=self._segment_opening_preview(sensors,now_s,l,r,front)
        if pre and (not lead or lead==pre):
            lead,lead_fraction=pre,max(lead_fraction,pre_fraction)
            self._lead_active=pre
            self._lead_source='segment_first_opening'
        turn = 0
        if self._front_left_assist:
            turn = 1
        elif lo and r is not None and (front_near or r <= c.outer_near_m):
            turn = 1
        elif ro and l is not None and (front_near or l <= c.right_outer_near_m):
            turn = -1
        elif lead==1 and lo and r is not None and r<=.170:
            turn=1
        elif lead==-1 and ro and l is not None and l<=.180:
            turn=-1
        elif front_near and l is not None and r is not None:
            if l-r >= c.corner_diff_m and r <= .145 and l >= .19:
                turn = 1
            elif r-l >= c.corner_diff_m and l <= .145 and r >= .19:
                turn = -1
        if c.first_left_only and not self._first_left_complete:
            if turn < 0:
                turn = 0
            if lead < 0:
                lead = 0
                self._lead_active = 0
        # The instantaneous cue arms a turn; continuity is decided separately.
        # A fresh confirmed opposite opening can hand off immediately (S-bend).
        # No C1..C6 index or fixed-duration steering command.
        fraction = 1. if turn == 1 and self._front_left_assist else .92
        if turn == -1 and ro and l is not None and l <= c.right_full_lock_m:
            fraction = 1.
        old = self._turn_dir
        if (c.first_left_only and old and turn==-old and front is not None
                and front>.80):
            # A very close former inner-wall return can require avoidance,
            # but is not by itself evidence of a new opposite corner.
            # Keep the normal near-wall steering veto below.
            new_outer=l if turn==-1 else r
            if new_outer is not None and new_outer<c.near_m:
                turn=0
        if turn and (not old or turn == old or (ro if turn == -1 else lo)):
            if turn != old:
                if old==-1 and now_s-self._turn_started>=.60:
                    self._last_right_completed_at=now_s
                self._segment_c6=(c.segment_s_exit and turn==1 and
                                  0<=now_s-self._last_right_completed_at<=4.)
                self._segment_c6_clear_count=0
                self._segment_c6_clear_stamp=None
                self._segment_c6_relaxed=False
                self._reset_turn()
                self._turn_dir, self._turn_started = turn, now_s
                # C2 may acquire front assist halfway through the bend.
                # That must not retroactively permit a one-wall exit.
                self._turn_open_exit_allowed = (
                    turn == 1 and lo and r is not None and r > c.outer_near_m
                    and recent_near and front is not None
                    and front <= c.left_front_prepare_m)
            self._turn_seen = now_s
            self._turn_fraction = max(self._turn_fraction,fraction) if turn == old == 1 else fraction
            self._exit_count,self._exit_stamps,self._exit_kind = 0,None,None
        active = self._turn_dir
        self._observe_open_arc(sensors.right,lo,now_s)
        exit_pending = False
        exit_confirm_pending = False
        if active and turn != active:
            opening = lo if active == 1 else ro
            outer = r if active == 1 else l
            outer_sample = sensors.right if active == 1 else sensors.left
            ref = c.right_ref_m if active == 1 else c.left_ref_m
            paired = l is not None and r is not None
            centered = (outer is not None and abs(outer-ref) <= c.turn_exit_band_m)
            # Normal corner: an isolated centered OUTER echo is not an
            # exit (the sensor can momentarily face a curved wall normally).
            # Require two distinct paired observations, even if balanced.
            if paired:
                if self._exit_observed("pair",(sensors.left.captured_at_s,
                                               sensors.right.captured_at_s)):
                    if active==-1 and now_s-self._turn_started>=.60:
                        self._last_right_completed_at=now_s
                    if active == 1 and now_s-self._turn_started >= .60:
                        self._first_left_complete = True
                    self._reset_turn()
                    active = 0
                else:
                    exit_pending = True
                    exit_confirm_pending = True
            elif opening and outer is not None:
                self._turn_seen = now_s
                # Open finish exception only after a front-assisted left
                # turn. Require four distinct centered echoes with clear
                # front after a short minimum turn age, not a fixed turn
                # duration. Ordinary corners wait for the inner wall.
                clear_front = f.fresh(now_s,c.max_age_s) and front is not None and front > c.left_front_prepare_m
                eligible = (self._turn_open_exit_allowed and self._turn_outer_receded
                            and active == 1 and now_s-self._turn_started >= c.open_exit_min_s)
                if eligible and centered and clear_front:
                    if self._exit_observed("single",(outer_sample.captured_at_s,),
                                           c.open_exit_samples):
                        self._reset_turn()
                        active = 0
                    else:
                        exit_pending = True
                        exit_confirm_pending = True
                else:
                    self._exit_count,self._exit_stamps,self._exit_kind = 0,None,None
            elif ((l is not None or r is not None) and self._turn_seen is not None and
                  now_s-self._turn_seen <= c.turn_loss_hold_s):
                # One fresh wall remains during a brief cue loss or S handoff.
                # Taper steering while awaiting new evidence; both unknown
                # walls already stop above. After the short moving hold,
                # allow bounded zero-drive reacquisition instead of ending.
                self._exit_count,self._exit_stamps,self._exit_kind = 0,None,None
                exit_pending = True
            else:
                return self._pause_turn(now_s)
        if old and not active:
            self._lead_reset()
            # Do not carry a corner/single-wall derivative across the exit.
            self._pd_mode = None
            goal = self._pd(mode,error,stamps)
        turn = active
        if turn:
            if now_s-self._turn_started > c.turn_max_s:
                return self._stop("ANGLED_TURN_UNRESOLVED")
            self._evidence = turn
            if exit_pending:
                # A candidate is not a confirmed exit. Preserve most
                # of the bend steering until independent samples agree.
                if exit_confirm_pending:
                    goal = turn*.80*self._turn_fraction*limit
                else:
                    # Uncertain or paired handoff may taper, never reverse.
                    goal = turn*clamp(turn*goal,0.,.50*limit)
            else:
                # Straight-wall PD is not a curvature estimator. Use the
                # retained bend steering; nominal arc clearance can increase
                # it to full lock near the outer wall, never reduce safety.
                outer = r if turn == 1 else l
                gap = nominal_outer_clearance(outer,c) if outer is not None else None
                corner_fraction = self._turn_fraction
                # Widen the front-assisted left arc only AFTER confirmed
                # front clearance and a receding outer wall. No relaxation
                # at entry, on a close/unknown front, or in ordinary bends.
                if (turn == 1 and self._turn_open_exit_allowed
                        and self._turn_outer_receded and lo and outer is not None
                        and now_s-self._turn_started >= c.open_arc_relax_min_s
                        and f.fresh(now_s,c.max_age_s) and front is not None
                        and front > c.open_arc_clear_front_m and self._front_clear_count >= 2
                        and gap is not None and gap > c.corner_full_lock_gap_m):
                    blend = clamp((outer-c.open_exit_receded_m)/
                                  (c.open_arc_relax_outer_m-c.open_exit_receded_m),0.,1.)
                    corner_fraction -= blend*(corner_fraction-c.open_arc_min_fraction)
                # For the fast trial, ease ordinary bend lock only on a
                # clear, established arc with ample outer range. Never
                # relax near the outer wall or while exit is ambiguous.
                if (c.general_arc_relax_fraction > 0 and d.opening_side == turn
                        and outer is not None and outer > .20
                        and now_s-self._turn_started >= .35
                        and f.fresh(now_s,c.max_age_s) and front is not None
                        and front > c.open_arc_clear_front_m and self._front_clear_count >= 2
                        and gap is not None and gap > c.corner_full_lock_gap_m):
                    blend = clamp((outer-.20)/.06,0.,1.)
                    corner_fraction = min(corner_fraction,
                        self._turn_fraction*(1.-c.general_arc_relax_fraction*blend))
                if gap is not None and gap <= c.corner_full_lock_gap_m:
                    corner_fraction = 1.
                if (c.segment_fast_approach and not self._segment_c6 and
                        outer is not None and outer<.14):
                    corner_fraction=max(corner_fraction,.92+.08*clamp((.14-outer)/.04,0.,1.))
                # Slightly wider ordinary arc after entry, only with
                # genuine outer clearance. Retain full steering on outer
                # approach and all raw contact/near-wall overrides.
                if (c.segment_fast_approach and not self._segment_c6
                        and now_s-self._turn_started>=.20
                        and outer is not None and outer>=.155
                        and gap is not None and gap>.085
                        and f.fresh(now_s,.12) and front is not None and front>.70):
                    relief=.06+(c.segment_arc_relief-.06)*clamp((outer-.155)/.065,0.,1.)
                    corner_fraction=min(corner_fraction,.92-relief)
                goal = turn*corner_fraction*limit
                # C6 follows a confirmed sustained right turn (C5).
                # A returning left echo arrives too late to prevent the
                # observed inside-wall approach. Require two distinct
                # genuinely clear front/outer observations before easing.
                if (self._segment_c6 and turn==1 and
                        now_s-self._turn_started>=.55 and outer is not None):
                    fstamp=f.captured_at_s
                    valid=(f.fresh(now_s,c.max_age_s) and front is not None and
                           front>.75 and outer>=.24 and
                           sensors.right.fresh(now_s,c.max_age_s))
                    stamps=(fstamp,sensors.right.captured_at_s)
                    if not valid:
                        self._segment_c6_clear_count=0
                    elif (self._segment_c6_clear_stamp is None or
                          all(a>b for a,b in zip(stamps,self._segment_c6_clear_stamp))):
                        self._segment_c6_clear_count+=1
                        self._segment_c6_clear_stamp=stamps
                    if self._segment_c6_clear_count>=2:
                        self._segment_c6_relaxed=True
                    # Once the exit geometry was confirmed, a missing
                    # front ping must not reapply full left lock. This is
                    # steering continuity only; the supervisor still owns
                    # the raw front stop, speed, and timeout decisions.
                    front_support=(front is not None and front>.65) or (
                        f.status==RangeStatus.TIMEOUT and front_far)
                    if (self._segment_c6_relaxed and outer>=.20 and
                            front_support and
                            gap is not None and gap>c.corner_full_lock_gap_m):
                        # Exit hysteresis: the measured S-fast-04 outer ray
                        # fell from .24 to .21 m while the front stayed clear.
                        # Do not reapply full lock merely at the .23 m threshold.
                        goal=min(goal,.66*limit)
            mode = "ANGLED_CORNER"
            d.turn_dir, d.turn_source = turn, "ultrasonic"
        # Apply only a proportional target shift in a confirmed straight
        # corridor. Keep the measured central references and PD derivative
        # unchanged, and never bias a corner or single-wall approach.
        if (c.straight_right_offset_m>0. and mode=="ANGLED_PAIR"
                and not turn and not old and not lead and not lo and not ro
                and l is not None and r is not None
                and .12<=l<=.25 and .12<=r<=.25
                and sensors.left.fresh(now_s,.12) and sensors.right.fresh(now_s,.12)
                and abs(sensors.left.captured_at_s-sensors.right.captured_at_s)<=.10
                and f.fresh(now_s,.12) and front is not None and front>.65):
            # Fade the bias before the right wall becomes close.
            fade=clamp((r-.12)/.025,0.,1.)
            bias=c.straight_right_offset_m*fade
            goal-=t.kp*bias
            d.offset_m=error-bias
        if not turn and lead:
            # Preview never relaxes the normal safety/avoidance limits.
            goal=lead*max(lead*goal,lead_fraction*limit)
        if c.corner_flow and turn and self._turn_started is not None:
            from racing.field.corner_flow import steering_goal
            inside=sensors.left if turn==1 else sensors.right
            outside=sensors.right if turn==1 else sensors.left
            old=self._d2_inside_samples.get(turn)
            if old is None or inside.captured_at_s>old.captured_at_s:
                self._d2_inside_previous[turn]=old
                self._d2_inside_samples[turn]=inside
            if f.fresh(now_s,.12) and front is not None and front>.70:
                gap=nominal_outer_clearance(outside.distance_m,c) if outside.fresh(now_s,.12) else None
                goal=steering_goal(goal,turn,inside,outside,self._d2_inside_previous.get(turn),
                                   now_s,now_s-self._turn_started,gap)
        if l is not None and l < c.near_m:
            if r is not None and r < c.near_m:
                return self._stop("ANGLED_BOTH_NEAR")
            goal = min(goal, -.7*limit)
            d.near_wall = 1
        if r is not None and r < c.near_m:
            goal = max(goal, .7*limit)
            d.near_wall = -1
        if turn and turn*goal < 0:
            # A genuinely near inner wall may require opposite avoidance.
            # Safety overrides continuity; clear the retained turn in that case.
            self._reset_turn()
            d.turn_dir, d.turn_source, self._evidence = 0, "", 0
        goal = clamp(goal,-limit,limit)
        self._steer = clamp(goal,self._steer-t.rate_rad_s*dt,self._steer+t.rate_rad_s*dt)
        self._steer = clamp(self._steer,-limit,limit)
        risk = clamp(abs(self._steer)/limit,0.,1.)
        if turn or lead or d.near_wall or front_near:
            risk = 1.
        if mode != "ANGLED_PAIR":
            risk = max(.5,risk)
        duty = t.cap_pct - (t.cap_pct-t.floor_pct)*risk
        d.mode = mode
        d.ultrasonic_steer = self._steer
        d.target_pwm = duty/100.
        return ControlCommand(duty/100.,self._steer)


@dataclass
class AngledSupervisorParams(SupervisorParams):
    # The front_stop_m budget already includes elapsed sensing latency.
    # Reserve at least one control/actuation interval after the decision.
    front_age_credit_s: float = 0.


def low_speed_front_budget(speed_mps, coast_m, cycle_s, read_p95_s):
    """Provisional 30%-cap budget, not a measured peak at 11.9 V.

    A lower PWM command is NOT an instantaneous speed measurement. Retain
    the highest measured-duty bound for all 25-30% commands until more
    speed/coast rows exist. Count the elapsed acquisition delay only once.
    """
    values = (speed_mps, coast_m, cycle_s, read_p95_s)
    if not all(math.isfinite(v) and v > 0 for v in values):
        raise ValueError("positive finite motion and sonar measurements required")
    vmax = max(.60,1.5*speed_mps)
    delay = max(.14,cycle_s+read_p95_s)
    reserve = .04
    # Sensor-to-bumper 9 mm, coast factor 1.5, discretionary margin 20 mm.
    stop = 1.5*coast_m+vmax*delay+.02+.009
    return vmax,stop,max(0.,delay-reserve)


class AngledSupervisor(SupervisedController):
    """Reuse the existing fault/loop/contact/clearance gate with angled evidence."""

    def _filtered(self, sensors):
        # The new controller confirms opening on distinct raw samples.
        return sensors, ""

    def _update_bound(self, s):
        if s.status == RangeStatus.OK:
            if s.distance_m <= self.sp.front_reliable_range_m:
                super()._update_bound(s)
        elif s.status == RangeStatus.TIMEOUT:
            last = self._last_ok["front"]
            # Never clear a previously close obstacle merely because it stopped
            # echoing. Two long-echo timeouts are a provisional far observation
            # at low speed only, not proof of an empty corridor.
            if self._timeouts["front"] >= 2 and (
                    last is None or last.distance_m > self.inner.c.front_turn_m):
                super()._update_bound(s)

    def _front_bound(self, now):
        # Base supervisor subtracts v*age. The stop budget already includes
        # that latency up to the credit; subtract only the excess. The
        # resulting debug front_bound_m is budget-adjusted, not physical gap.
        bound,source = super()._front_bound(now)
        if bound is not None and self._bound is not None:
            _,at,_ = self._bound
            credit = getattr(self.sp,"front_age_credit_s",0.)
            bound += self.sp.v_max_mps*min(max(0.,now-at),credit)
        return bound,source

    def _open_evidence(self, side):
        return self.inner._evidence == (1 if side == "left" else -1)

    def step(self, sensors, track, now_s):
        cmd = super().step(sensors, track, now_s)
        # No automatic restart after a hard close-wall stop. Initial unknown
        # samples may recover, but a real close obstacle must end the trial.
        reason = self.debug.stop_reason or self.debug.b_mode
        if reason in ("FRONT_CLEARANCE","ANGLED_FRONT_STOP","ANGLED_SIDE_STOP",
                      "SIDE_CONTACT_LEFT","SIDE_CONTACT_RIGHT","ANGLED_BOTH_NEAR",
                      "ANGLED_TURN_EVIDENCE_LOST","ANGLED_TURN_UNRESOLVED"):
            raise SupervisorStop(reason)
        return cmd


def resolve_m1(data, tuning):
    """Reuse measured motion and pin contracts, not legacy sensor extrinsics."""
    from racing.field import measurements as m
    if data.get("target_pilot"):
        raise ValueError("pilot/estimated measurements are not accepted")
    report = m.check(data,1.)
    blockers = list(report["blocking"]) + ["unchecked: "+k for k in report["open_checks"]]
    steering_map = m.steering_map(data,1.)
    maximum = steering_map.max_steering_rad()
    if maximum is None:
        blockers.append("measured steering at +/-1 required")
    rows = data["motor"]["speed_table"]
    row = next((r for r in rows if r["duty_pct"] == 30),None)
    if not row or not row.get("speed_mps") or not row.get("coast_stop_m"):
        blockers.append("measured 30% speed and coast required")
    if data["motor"]["min_moving_duty_pct"] > tuning.floor_pct:
        blockers.append("tuning below measured moving duty")
    if float(data["motor"]["max_duty_pct"]) < tuning.cap_pct:
        blockers.append("configured duty cap too low")
    if data["ultrasonic"]["max_range_m"] != 1.:
        blockers.append("expected measured 1 m front reliable range")
    hw = HardwareParams(min_moving_duty=tuning.floor_pct,max_duty=tuning.cap_pct,steer_at_max=1.)
    wiring = data["ultrasonic"]["wiring"]
    for name,pins in hw.ultrasonic_pins(True).items():
        if tuple(wiring[name]) != pins:
            blockers.append("pin mismatch "+name)
    blockers += hw.problems(require_front=True)
    if blockers:
        raise ValueError("; ".join(blockers))
    p = FusionParams()
    p.vehicle = replace(p.vehicle,wheelbase_m=data["vehicle"]["wheelbase_m"],
                        max_steering_rad=maximum)
    # Only these vehicle/speed fields are used by AngledController. Do not
    # export these compatibility params as the actual new sensor geometry.
    # Current operator correction: 0.37 mm (0.00037 m) at 30%.
    # 3.7 mm (0.0037 m) belongs to 100%; see docs/COAST_CALIBRATION.md.
    # Never silently rewrite the user's local measurement file.
    if any(math.isclose(float(row["coast_stop_m"]),obsolete,rel_tol=0.,abs_tol=1e-7) for obsolete in (.037,.0037)):
        raise ValueError("Obsolete 30% coast_stop_m: current operator correction is 0.00037 m (0.37 mm); 0.0037 m belongs to 100%. Use a corrected copy; preserve original evidence.")
    vmax,stop,credit = low_speed_front_budget(
        float(row["speed_mps"]),float(row["coast_stop_m"]),
        float(data["ultrasonic"]["cycle_period_s"]),
        float(data["ultrasonic"]["read_ms_p95"])/1000.)
    p.speed = replace(p.speed,front_stop_m=stop)
    sp = AngledSupervisorParams(front_stop_m=stop,v_max_mps=vmax,front_reliable_range_m=1.,
                                side_contact_m=AngledCalibration().corner_outer_contact_m,
                                front_age_credit_s=credit)
    if sp.problems():
        raise ValueError("; ".join(sp.problems()))
    return p,hw,sp,steering_map


def run_once(data,tuning,battery,seconds,dry,label,pace=None):
    from racing.field.hardware import open_hardware
    from racing.field.hooks import RecordingCarProxy,RecordingSonar,patched,recording_controller_class,servo_duty_fn
    from racing.field.race_session import CommandAdapter
    from racing.field.recorder import RunRecorder,new_run_dir
    from racing.fusion import run_course as rc

    p,hwparams,sp,smap = resolve_m1(data,tuning)
    calibration = AngledCalibration()
    if pace is not None:
        from racing.field.angled_pace import PacedSupervisor, FastPacePlan
        if isinstance(pace,FastPacePlan):
            calibration = replace(calibration,general_arc_relax_fraction=pace.arc_relax_fraction,
                                  early_turn_enabled=bool(pace.early_turn_enabled),
                                  early_turn_v2_enabled=bool(pace.early_turn_v2_enabled))
        hwparams = replace(hwparams,max_duty=pace.straight_pct)
        supervisor_class = PacedSupervisor
    else:
        supervisor_class = AngledSupervisor
    folder = new_run_dir(Path("logs/field"),"angled-"+label)
    end = "exception"
    rec = hw = None
    print("log:",folder,flush=True)
    try:
        hw = open_hardware(False,dry=dry,sensors=("left","front","right"),
                           camera=False,max_range_m=1.,motor=True,hw=hwparams)
        rec = RunRecorder(folder,metadata={
            "tool":"angled_race","dry":dry,"battery_v":battery,"camera":False,
            "calibration":asdict(calibration),"tuning":asdict(tuning),
            "supervisor":asdict(sp),"steering_map":smap.describe(),
            "legacy_measurements_read_only":data,
            "speed_bound_provisional":True,
            "pace":asdict(pace) if pace is not None else None},clock=hw.clock,video=False)
        rec.set_phase("RACE")
        rec.event("race_start",{"dry":dry,"max_run_s":seconds})
        car = RecordingCarProxy(hw.car,rec,servo_duty_fn(False))
        sonar = RecordingSonar(hw.sonar,rec)
        inner = AngledController(p,calibration=calibration,tuning=tuning)
        cls = recording_controller_class(supervisor_class,rec,"angled",hw.clock)
        class StopRecordingController(cls):
            def step(self,sensors,track,now_s):
                try:
                    return super().step(sensors,track,now_s)
                except SupervisorStop as exc:
                    # Cut motor before any logging/console I/O.
                    car.drive(0)
                    from racing.field.hooks import sensor_columns
                    detail = sensor_columns(sensors)
                    detail.update(reason=exc.reason,now_s=now_s,
                                  controller_steering_state_rad=inner._steer,
                                  supervisor=asdict(self.debug))
                    rec.event("angled_terminal_stop",detail)
                    print("STOP detail:",json.dumps(detail,default=str),flush=True)
                    raise
        controller = StopRecordingController(inner,sp,pace) if pace is not None else StopRecordingController(inner,sp)
        adapter = CommandAdapter(smap,hwparams,rec,True)
        with patched(rc,to_car_command=adapter):
            rc.race(car,dry,sonar,controller,hwparams,seconds,clock=hw.clock,
                    camera=None,log_path=folder/"race.csv",recorder=None)
        end = "max_run_s"
    except SupervisorStop as exc:
        end = "supervisor: "+exc.reason
    except KeyboardInterrupt:
        end = "ctrl-c"
    finally:
        try:
            if hw is not None:
                hw.close()
        finally:
            if rec is not None:
                rec.close({"end_reason":end,"dry":dry})
    print("end:",end,"log:",folder,flush=True)
    return folder,end


def dry_gate(folder,end):
    if end != "max_run_s":
        return False,"ended: "+end
    with (folder/"control.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 30:
        return False,"too few control rows"
    start = float(rows[0]["now_s"])
    active = [r for r in rows if float(r["now_s"])-start >= .5]
    if not active:
        return False,"no steady rows"
    pairs = [r for r in active if r["mode"] == "ANGLED_PAIR"]
    positive = [r for r in active if float(r["motor_pwm"]) > 0]
    summary = json.loads((folder/"summary.json").read_text())
    if (len(pairs)/len(active)<.8 or len(positive)/len(active)<.95
            or max(abs(float(r["steering_rad"])) for r in pairs or active)>.15
            or any(summary["rows_dropped"].values()) or not summary["threads_finished"]):
        return False,"centered dry gate: pair/motion/steering/log check failed"
    return True,"centered dry gate passed"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--dry",action="store_true",help="stationary dry run (default)")
    group.add_argument("--drive",action="store_true",help="dry gate, then explicit operator GO")
    parser.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    parser.add_argument("--battery",type=float,default=11.9)
    parser.add_argument("--seconds",type=float,default=8.)
    parser.add_argument("--kp",type=float,default=3.)
    parser.add_argument("--kd",type=float,default=.15)
    parser.add_argument("--label",default="m1")
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 120:
        parser.error("seconds must be 1..120")
    if not math.isfinite(args.battery) or args.battery <= 0:
        parser.error("battery must be positive finite")
    data = json.loads(args.measurements.read_text())
    tuning = AngledTuning(kp=args.kp,kd=args.kd)
    _,_,sp,_ = resolve_m1(data,tuning)
    print("M1: 30% MAX; camera OFF; original measurements read-only.")
    print(f"Front budget {100*sp.front_stop_m:.2f} cm; speed bound {sp.v_max_mps:.3f} m/s; "
          f"elapsed latency credit {1000*sp.front_age_credit_s:.0f} ms; provisional.")
    print("Place stationary car in the CENTER of a straight, both walls visible.")
    folder,end = run_once(data,tuning,args.battery,5.,True,args.label+"-dry")
    passed,why = dry_gate(folder,end)
    print("DRY","PASS" if passed else "FAIL",why,flush=True)
    if not passed:
        return 2
    if not args.drive:
        return 0
    print("30% trial only. Clear track, check connectors, operator at Ctrl+C.")
    print("Measured speed is old average, NOT verified peak at this battery.")
    if input("Reposition at chosen start; type GO to move: ").strip() != "GO":
        return 1
    folder,end = run_once(data,tuning,args.battery,args.seconds,False,args.label+"-drive")
    return 0 if end == "max_run_s" else 2


if __name__ == "__main__":
    raise SystemExit(main())
