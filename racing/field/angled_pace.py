"""Opt-in staged pacing on the successful 30% angled-sonar baseline.

Current operator correction: 30%=0.37 mm, 100%=3.7 mm.
80% is unmeasured; 3.7 mm is a provisional planning allowance.
See docs/COAST_CALIBRATION.md; earlier numbers are superseded.
80/100 speeds are old engineering estimates, NOT measured peak bounds.
No sensor timing change, no modification of the legacy measurement file.
"""
import argparse
import copy
import json
import math
from dataclasses import dataclass
from pathlib import Path

from racing.field.angled_race import (
    AngledTuning, AngledSupervisor, resolve_m1, run_once, dry_gate,
    nominal_outer_clearance,
)
from racing.interfaces import ControlCommand, RangeStatus
from racing.field.supervisor import SupervisedDebug, SupervisorStop


@dataclass(frozen=True)
class PacePlan:
    straight_pct: float = 40.
    corner_pct: float = 25.
    speed30_mps: float = .317
    cycle_s: float = .0962
    read_p95_s: float = .04367
    accel_pct_s: float = 40.
    history_s: float = .50
    # 80/100: old post-repair pilot estimates, not certified limits.
    speed80_est_mps: float = 1.10
    speed100_est_mps: float = 1.45
    coast30_user_m: float = .00037
    coast80_user_m: float = .0037  # provisional, not a measured upper bound
    coast100_user_m: float = .0037  # operator-reported

    def front_recheck_confirm_m(self,recent):
        return .52

    def _corner_limit(self):
        return 40.

    def __post_init__(self):
        if not (all(math.isfinite(v) and v > 0 for k,v in vars(self).items()
                    if k not in ('side_recheck_enabled','front_recheck_enabled','corner_preview_enabled','early_turn_enabled','exit_flow_enabled','adaptive_exit_enabled','early_turn_v2_enabled','age_prediction','corner_flow'))
                and 30 <= self.straight_pct <= 100
                and 25 <= self.corner_pct <= min(self._corner_limit(),self.straight_pct)
                and self.speed30_mps < self.speed80_est_mps < self.speed100_est_mps):
            raise ValueError("invalid staged pace parameters")

    @staticmethod
    def _interp(duty,a,b,c):
        if duty <= 30:
            return a
        if duty <= 80:
            return a+(b-a)*(duty-30)/50
        return b+(c-b)*(duty-80)/20

    def budget(self,duty):
        speed=self._interp(duty,self.speed30_mps,self.speed80_est_mps,self.speed100_est_mps)
        coast=self._interp(duty,self.coast30_user_m,self.coast80_user_m,self.coast100_user_m)
        vmax=max(.60,1.5*speed)
        delay=max(.14,self.cycle_s+self.read_p95_s)
        # User's sub-centimetre coast observations have unknown resolution.
        # Keep a 5 mm model floor above baseline; still reserve sensing,
        # bumper offset and additional 20 mm clearance.
        coast_budget=max(.005 if duty>30 else 0.,1.5*coast)
        stop=coast_budget+vmax*delay+.029
        credit=max(0.,delay-.04)
        return vmax,stop,credit


@dataclass(frozen=True)
class FastPacePlan(PacePlan):
    """Opt-in experimental pacing; baseline defaults remain reproducible."""
    accel_pct_s: float = 150.
    straight_confirm: int = 2
    side_error_m: float = .045
    straight_steer_rad: float = .14
    straight_entry_front_m: float = .70
    straight_hold_front_m: float = .65
    corner_boost_start_m: float = .105
    corner_boost_full_m: float = .165
    corner_boost_front_m: float = .55
    arc_relax_fraction: float = .08
    side_recheck_enabled: int = 1
    front_recheck_enabled: int = 1
    corner_preview_enabled: int = 1
    early_turn_enabled: int = 0
    exit_flow_enabled: int = 0
    adaptive_exit_enabled: int = 0
    early_turn_v2_enabled: int = 0

    def _corner_limit(self):
        return 60.

    def __post_init__(self):
        super().__post_init__()
        if not (type(self.straight_confirm) is int and 2 <= self.straight_confirm <= 4
                and .035 <= self.side_error_m <= .045
                and .10 <= self.straight_steer_rad <= .14
                and .65 <= self.straight_hold_front_m <= self.straight_entry_front_m <= 1.
                and .105 <= self.corner_boost_start_m < self.corner_boost_full_m <= .20
                and .55 <= self.corner_boost_front_m <= 1.
                and 0 < self.arc_relax_fraction <= .08
                and 0 < self.accel_pct_s <= 150.
                and all(type(v) is int and v in (0,1) for v in
                        (self.side_recheck_enabled,self.front_recheck_enabled,self.corner_preview_enabled,self.early_turn_enabled,self.exit_flow_enabled,self.adaptive_exit_enabled,self.early_turn_v2_enabled))
                and (not self.adaptive_exit_enabled or self.exit_flow_enabled)
                and (not self.early_turn_v2_enabled or self.early_turn_enabled)):
            raise ValueError("fast pace parameters outside trial envelope")


@dataclass(frozen=True)
class SegmentFastPacePlan(FastPacePlan):
    """Explicit sonar-only high-cap trial; 50% is a conditional cruise target."""
    approach_horizon_s: float = .18
    arc_relief: float = .12
    age_prediction: int = 0
    corner_flow: int = 0

    def __post_init__(self):
        super().__post_init__()
        if not (.12 <= self.approach_horizon_s <= .30
                and .06 <= self.arc_relief <= .18
                and type(self.age_prediction) is int and self.age_prediction in (0,1)
                and type(self.corner_flow) is int and self.corner_flow in (0,1)):
            raise ValueError("segment trial tuning outside envelope")

    def _corner_limit(self):
        return 80.


@dataclass(frozen=True)
class V23PacePlan(SegmentFastPacePlan):
    """V3 branch calibration: operator clarified 30% and 100% coast.

    80% coast is unmeasured; use the 100% reported value as a provisional
    floor at 80%, NOT a demonstrated upper bound on stopping distance.
    Keep the recent-duty velocity envelope and raw emergency gate intact.
    """
    coast30_user_m: float = .00037
    coast80_user_m: float = .0037
    coast100_user_m: float = .0037
    approach_horizon_s: float = .30

    def __post_init__(self):
        super().__post_init__()
        if self.coast30_user_m != .00037 or min(self.coast80_user_m,self.coast100_user_m)<.0037:
            raise ValueError("V3 requires confirmed 0.37 mm at 30% and at least 3.7 mm high-duty allowance")

    def front_recheck_confirm_m(self,recent):
        # Reduce the old arbitrary 52cm confirmation threshold only.
        # No restart on this threshold; the existing fresh >55cm recovery
        # requirement and the independent raw stop check still apply.
        return max(.40,self.budget(max(30.,recent))[1]+.02)


@dataclass
class PaceDebug(SupervisedDebug):
    pace_reason: str = ""
    recenter_reason: str = ""
    corner_limits: str = ""
    corner_flow_detail: str = ""
    pace_straight_count: int = 0
    pace_target_pct: float = 0.
    pace_applied_pct: float = 0.
    pace_recent_pct: float = 30.
    pace_front_hold: bool = False
    side_recheck_side: str = ""
    side_recheck_count: int = 0
    side_recheck_clear: int = 0
    side_recheck_elapsed_s: float = 0.
    front_recheck_count: int = 0
    front_recheck_clear: int = 0
    front_recheck_elapsed_s: float = 0.
    corner_preview_side: str = ""
    corner_phase: str = ""
    corner_clear_samples: int = 0
    corner_outer_pred_m: float = 0.
    early_turn_dir: int = 0
    early_turn_source: str = ""
    exit_flow_active: bool = False
    exit_flow_pred_m: float = 0.
    exit_flow_target_pct: float = 0.
    exit_flow_reason: str = ""
    exit_flow_recenter_delta_m: float = 0.


def corrected_copy(data):
    """Return a run-local copy; preserve and record the previous raw number."""
    out=copy.deepcopy(data)
    rows=[r for r in out["motor"]["speed_table"] if r["duty_pct"]==30]
    if len(rows)!=1 or rows[0].get("coast_stop_m") not in (.037,.0037,.00037):
        raise ValueError("expected known 30% coast record; inspect measurement manually")
    old=rows[0]["coast_stop_m"]
    rows[0]["coast_stop_m"]= .00037
    out.setdefault("sources",{})["motor.speed_table.30.coast_stop_m"]=(
        f"User clarified 2026-12-07: 0.37 mm at 30%; original input {old} m; resolution unverified")
    return out


class PacedSupervisor(AngledSupervisor):
    """Increase speed ONLY after the baseline controller and supervisor pass.

    Keep a recent-command maximum envelope during braking. Commands are not
    measured velocity: this envelope is provisional and track trials are
    required. Geometry and emergency stops in the base controller stay active.
    """
    def __init__(self,inner,params,pace):
        self.pace=pace
        super().__init__(inner,params)

    def reset(self):
        super().reset()
        self._pace_at=None
        self._applied_pct=0.
        self._history=[]
        self._straight_count=0
        self._straight_stamps=None
        self._pace_recent_pct=30.
        self._side_recheck=None
        self._side_recheck_count=0
        self._side_recovery_until=0.
        self._side_recovery_ended=-math.inf
        self._front_recheck=None
        self._front_recheck_count=0
        self._front_recovery_until=-math.inf
        self._preview_until=-math.inf
        self._preview_side=""
        from racing.field.corner_flow import CornerFlow
        self._corner_flow=CornerFlow()
        self._recenter_reason="not_evaluated"
        self._corner_limits=""
        self._segment_front_sample=None
        self._segment_front_slope=0.
        self._clear_arc()
        self._clear_exit_flow()

    def _clear_exit_flow(self):
        self._exit_flow_until=-math.inf
        self._exit_flow_samples={}
        self._exit_flow_pred=0.
        self._exit_flow_target_pct=0.
        self._exit_flow_reason=""
        self._exit_flow_pair=None
        self._exit_flow_delta=0.
        self._exit_flow_wait_stamps=None

    def _clear_arc(self):
        self._arc_key=None
        self._arc_stamps=None
        self._arc_count=0
        self._segment_flow_count=0
        self._segment_flow_stamps=None
        self._arc_outer=None
        self._arc_pred=0.
        self._corner_phase=""
        self._exit_armed_until=-math.inf

    def _update_bound(self,s):
        # Two timeouts were only validated as provisional far evidence in
        # the low-speed baseline. While braking from boost, do not replace
        # the last real clearance with a synthetic 1 m range.
        if (isinstance(self.pace,FastPacePlan) and
                self._pace_recent_pct>30 and s.status==RangeStatus.TIMEOUT):
            return
        super()._update_bound(s)

    def _pace_budget(self,duty):
        vmax,stop,credit=self.pace.budget(max(30.,duty))
        self.sp.v_max_mps=vmax
        self.sp.front_stop_m=stop
        self.sp.front_age_credit_s=credit

    def _eligible_front(self,sample,now,duty,margin):
        if not (sample.fresh(now,self.inner.c.max_age_s)
                and 0 < sample.distance_m <= self.inner.c.range_m):
            return False
        vmax,stop,credit=self.pace.budget(max(30.,duty))
        excess=max(0.,now-sample.captured_at_s-credit)
        return sample.distance_m > stop+vmax*excess+margin

    def _side_spike_candidate(self,sensors,now,recent):
        """Only an abrupt, isolated sub-floor echo can enter zero-drive recheck.

        Never classify it as false: the car stops on the original sample.
        Compare to the previous distinct *raw OK* sample, not a filtered value.
        """
        if (not isinstance(self.pace,FastPacePlan) or not self.pace.side_recheck_enabled
                or self._side_recheck_count>=2 or self._applied_pct<=0
                or now-self._side_recovery_ended<3.0 or self._latched):
            return None
        c=self.inner.c
        f=sensors.front
        if not (f.fresh(now,c.max_age_s) and f.distance_m>.52
                and self._eligible_front(f,now,recent,.12)):
            return None
        for name,other in (("left","right"),("right","left")):
            s,o=getattr(sensors,name),getattr(sensors,other)
            last=self._last_ok[name]
            if not (s.fresh(now,c.max_age_s) and s.distance_m<self.sp.side_contact_m
                    and last is not None and self._last_status[name]==RangeStatus.OK
                    and self._last_seen[name]==last.captured_at_s
                    and 0<s.captured_at_s-last.captured_at_s<=.15
                    and last.distance_m>=.12 and last.distance_m-s.distance_m>=.08):
                continue
            if not (0<=now-o.captured_at_s<=c.max_age_s and
                    (o.status==RangeStatus.TIMEOUT or
                     (o.status==RangeStatus.OK and .09<o.distance_m<=c.range_m))):
                continue
            return name
        return None

    def _recheck_output(self,now,reason,steering,pwm=0.):
        state=self._side_recheck
        self._applied_pct=pwm
        self._history.append((now,pwm))
        self._straight_count=0
        self._straight_stamps=None
        dbg=vars(self.debug).copy()
        dbg["mode"]="ANGLED_SIDE_RECHECK" if pwm==0 else "ANGLED_SIDE_RECOVERY"
        self.debug=PaceDebug(**dbg,pace_reason=reason,pace_applied_pct=pwm,
                             pace_target_pct=pwm,pace_recent_pct=self._pace_recent_pct,
                             side_recheck_side=state["side"] if state else "",
                             side_recheck_count=self._side_recheck_count,
                             side_recheck_clear=state["clear"] if state else 0,
                             side_recheck_elapsed_s=now-state["start"] if state else 0.)
        return ControlCommand(pwm/100.,steering)

    def _recheck_step(self,sensors,track,now,recent):
        state=self._side_recheck
        name=state["side"]
        other="left" if name=="right" else "right"
        s,o,f=getattr(sensors,name),getattr(sensors,other),sensors.front
        c=self.inner.c
        age=now-state["start"]
        # Still execute the original safety and geometry controller. Do not
        # replace or hide the suspect echo. The only tolerated exception is
        # the same already-stopped, retained contact sample.
        try:
            base=super().step(sensors,track,now)
        except SupervisorStop as exc:
            if (exc.reason not in ("SIDE_CONTACT_"+name.upper(),"ANGLED_SIDE_STOP")
                    or s.captured_at_s!=state["trigger_stamp"]
                    or self._latched
                    or (o.status==RangeStatus.OK and o.distance_m<=c.contact_m)):
                raise
            base=ControlCommand(0.,state["steer"])
        if age>=.75:
            raise SupervisorStop("SIDE_RECHECK_TIMEOUT_"+name.upper())
        if (f.fresh(now,c.max_age_s) and f.distance_m<=self.sp.front_stop_m):
            raise SupervisorStop("FRONT_CLEARANCE")
        if o.status==RangeStatus.OK and o.distance_m<=c.contact_m:
            raise SupervisorStop("SIDE_RECHECK_OTHER_NEAR_"+other.upper())
        if s.captured_at_s>state["last_stamp"]:
            state["last_stamp"]=s.captured_at_s
            if s.status==RangeStatus.OK and s.distance_m<=c.contact_m:
                raise SupervisorStop("SIDE_RECHECK_CONFIRMED_"+name.upper())
            clear=(s.captured_at_s-state["start"]>=.12 and s.fresh(now,c.max_age_s)
                   and .09<s.distance_m<=c.wall_max_m)
            state["clear"]=state["clear"]+1 if clear else 0
        other_clear=(o.fresh(now,c.max_age_s) and .09<o.distance_m<=c.range_m)
        other_open=(o.status==RangeStatus.TIMEOUT and self._timeouts[other]>=2
                    and 0<=now-o.captured_at_s<=c.max_age_s
                    and self.inner.debug.opening_side==(1 if other=="left" else -1))
        if (age>=.30 and state["clear"]>=2 and s.fresh(now,c.max_age_s)
                and .09<s.distance_m<=c.wall_max_m and (other_clear or other_open)
                and f.fresh(now,c.max_age_s) and f.distance_m>.52
                and self._eligible_front(f,now,recent,.12)
                and base.motor_pwm>0 and not self.debug.stop_reason and not self.debug.latched
                and not self.inner.debug.near_wall):
            self._side_recovery_until=now+.60
            self._side_recovery_ended=self._side_recovery_until
            # Re-enter via the original steering controller at low duty.
            # Keep the prior high-speed history and front safety envelope.
            out=self._recheck_output(now,"side_recheck_clear",base.steering_rad,
                                     min(25.,base.motor_pwm*100.))
            self._side_recheck=None
            return out
        return self._recheck_output(now,"side_recheck_wait",state["steer"])

    def _front_spike_candidate(self,sensors,now,recent):
        """Only allow a *stopped* recheck of an abrupt, moderate front echo
        during a confirmed bend with recent high duty. No low-distance bypass.
        """
        p,c=self.pace,self.inner.c
        if (not isinstance(p,FastPacePlan) or not p.front_recheck_enabled
                or self._front_recheck_count>=2 or self._applied_pct<=0
                or recent<=30 or self._latched
                or now<self._side_recovery_until or now<self._front_recovery_until+3.):
            return False
        f=sensors.front
        last=self._last_ok["front"]
        return (f.fresh(now,c.max_age_s) and last is not None
                and self._last_status["front"]==RangeStatus.OK
                and self._last_seen["front"]==last.captured_at_s
                and 0<f.captured_at_s-last.captured_at_s<=.15
                and last.distance_m>.65 and last.distance_m-f.distance_m>=.35
                and self.pace.budget(30)[1]+.04<f.distance_m<=self.sp.front_stop_m)

    def _front_turn_clear(self,sensors,now,turn):
        c=self.inner.c
        outer=sensors.right if turn==1 else sensors.left
        inner=sensors.left if turn==1 else sensors.right
        return (turn in (-1,1) and outer.fresh(now,c.max_age_s)
                and c.near_m<outer.distance_m<=c.wall_max_m
                and 0<=now-inner.captured_at_s<=c.max_age_s
                and (inner.status==RangeStatus.TIMEOUT or
                    (inner.status==RangeStatus.OK and c.wall_max_m<inner.distance_m<=c.range_m)))

    def _front_recheck_output(self,now,reason,steer,pwm=0.):
        state=self._front_recheck
        self._applied_pct=pwm
        self._history.append((now,pwm))
        self._straight_count=0
        self._straight_stamps=None
        dbg=vars(self.debug).copy()
        dbg["mode"]="ANGLED_FRONT_RECHECK" if pwm==0 else "ANGLED_FRONT_RECOVERY"
        self.debug=PaceDebug(**dbg,pace_reason=reason,pace_applied_pct=pwm,
                pace_target_pct=pwm,pace_recent_pct=self._pace_recent_pct,
                front_recheck_count=self._front_recheck_count,
                front_recheck_clear=state["clear"] if state else 0,
                front_recheck_elapsed_s=now-state["start"] if state else 0.)
        return ControlCommand(pwm/100.,steer)

    def _front_recheck_step(self,sensors,track,now,recent):
        state=self._front_recheck
        f=sensors.front
        c=self.inner.c
        age=now-state["start"]
        # No synthetic front bound and no restart on a timeout. Stop on a
        # second distinct close echo, side contact, faults or expired recheck.
        for name in ("left","right"):
            s=getattr(sensors,name)
            if s.status==RangeStatus.OK and s.distance_m<=c.contact_m:
                raise SupervisorStop("FRONT_RECHECK_SIDE_NEAR_"+name.upper())
        if f.captured_at_s>state["last_stamp"]:
            state["last_stamp"]=f.captured_at_s
            if f.status==RangeStatus.OK and f.distance_m<=self.pace.front_recheck_confirm_m(recent):
                raise SupervisorStop("FRONT_RECHECK_CONFIRMED")
            clear=(f.captured_at_s-state["start"]>=.12
                   and f.fresh(now,c.max_age_s) and .55<f.distance_m<=c.range_m
                   and self._eligible_front(f,now,recent,.12))
            state["clear"]=state["clear"]+1 if clear else 0
        try:
            base=super().step(sensors,track,now)
        except SupervisorStop as exc:
            if (exc.reason!="FRONT_CLEARANCE" or self._latched
                    or f.captured_at_s!=state["trigger_stamp"]):
                raise
            base=ControlCommand(0.,state["steer"])
        if age>=.90:
            raise SupervisorStop("FRONT_RECHECK_TIMEOUT")
        b=self.inner.debug
        paired=(b.mode=="ANGLED_PAIR" and not b.turn_dir and not b.opening_side
                and all(s.fresh(now,c.max_age_s) and c.near_m<s.distance_m<=c.wall_max_m
                        for s in (sensors.left,sensors.right)))
        same_turn=(b.turn_dir==state["turn"] and b.mode=="ANGLED_CORNER"
                   and self._front_turn_clear(sensors,now,b.turn_dir))
        if (age>=max(.50,self.pace.history_s) and state["clear"]>=2
                and f.fresh(now,c.max_age_s) and f.distance_m>.55
                and self._eligible_front(f,now,recent,.12)
                and (paired or same_turn) and base.motor_pwm>0
                and not self.debug.stop_reason and not self.debug.latched and not b.near_wall):
            self._front_recovery_until=now+.60
            out=self._front_recheck_output(now,"front_recheck_clear",
                    base.steering_rad,min(25.,base.motor_pwm*100.))
            self._front_recheck=None
            return out
        return self._front_recheck_output(now,"front_recheck_wait",state["steer"])

    def _preview_corner(self,sensors,now):
        """Early speed-only warning from distinct side echoes in a corridor.
        Ray range is not lateral velocity; use it only as a conservative
        trigger for reducing PWM, never to override steering or a stop.
        """
        p,c=self.pace,self.inner.c
        if not isinstance(p,FastPacePlan) or not p.corner_preview_enabled:
            return
        if self.inner.debug.mode!="ANGLED_PAIR" or self._applied_pct<=40:
            return
        if isinstance(p,SegmentFastPacePlan):
            # Predict closing OUTER wall before the usual near-wall gate.
            # Use only distinct real samples; an opening or timeout alone
            # cannot establish a corner or a safe steering direction.
            for inside,outside in (("left","right"),("right","left")):
                a,b=getattr(sensors,inside),getattr(sensors,outside)
                pa,pb=self._last_ok[inside],self._last_ok[outside]
                # Round-robin sonar updates one ray per tick. For the
                # retained ray use its preceding distinct real observation.
                prior=getattr(self.inner,'_lead_previous',{})
                if pa is not None and a.captured_at_s==pa.captured_at_s:
                    pa=prior.get(inside)
                if pb is not None and b.captured_at_s==pb.captured_at_s:
                    pb=prior.get(outside)
                if not (pa is not None and pb is not None and
                        pa.status==RangeStatus.OK and pb.status==RangeStatus.OK and
                        a.fresh(now,.12) and b.fresh(now,.12) and
                        abs(a.captured_at_s-b.captured_at_s)<=.10 and
                        .10<pa.distance_m<.24 and .10<pb.distance_m<.24 and
                        .10<b.distance_m<.25 and
                        .04<=a.captured_at_s-pa.captured_at_s<=.15 and
                        .04<=b.captured_at_s-pb.captured_at_s<=.15):
                    continue
                da=a.distance_m-pa.distance_m
                db=b.distance_m-pb.distance_m
                horizon=.20
                projected=b.distance_m+min(0.,db)/(b.captured_at_s-pb.captured_at_s)*horizon
                if da>=.025 and db<=-.015 and projected<.145:
                    self._preview_side=inside
                    self._preview_until=now+.22
                    return
        for name in ("left","right"):
            s=getattr(sensors,name)
            old=self._last_ok[name]
            if not (s.fresh(now,c.max_age_s) and old is not None
                    and self._last_status[name]==RangeStatus.OK
                    and self._last_seen[name]==old.captured_at_s
                    and .04<=s.captured_at_s-old.captured_at_s<=.15
                    and .09<old.distance_m<=c.wall_max_m
                    and .04<s.distance_m<=c.wall_max_m):
                continue
            change=s.distance_m-old.distance_m
            dt=s.captured_at_s-old.captured_at_s
            predicted=s.distance_m+change/dt*.14
            if ((change<=-.035 and predicted<.115) or
                    (change>=.05 and s.distance_m>.21)):
                self._preview_side=name
                self._preview_until=now+.18
                return

    def _phased_corner(self,base,sensors,now):
        legacy=self._legacy_phased_corner(base,sensors,now)
        b=self.inner.debug;c=self.inner.c;turn=b.turn_dir
        outer=sensors.right if turn==1 else sensors.left
        f=sensors.front
        limits=[]
        for condition,label in (
            (base.motor_pwm<=0,"base_stop"),(bool(b.near_wall),"near_wall"),
            (b.mode!="ANGLED_CORNER","not_corner"),(not turn,"no_turn"),
            (b.opening_side!=turn,"opening_mismatch"),(bool(self.inner._exit_count),"exit_pending"),
            (not self._front_turn_clear(sensors,now,turn),"opening_or_outer_unusable"),
            (not f.fresh(now,c.max_age_s),"front_age_or_status"),
            (f.fresh(now,c.max_age_s) and f.distance_m<=.55,"front_below_055"),
            (turn*base.steering_rad<.7*self.inner.p.vehicle.max_steering_rad,"steering_below_70pct"),
            (self._arc_key is None,"outer_prediction_unavailable"),
            (self._arc_key is not None and self._arc_pred<.145,"outer_prediction_below_0145"),
            (self._pace_recent_pct>60,"recent_above_60"),
            (self._arc_count<2,"arc_evidence_below_2")):
            if condition:limits.append(label)
        self._corner_limits=legacy[1]+":"+",".join(limits)
        if getattr(self.pace,'corner_flow',0):
            candidate=self._corner_flow.target(self,base,sensors,now)
            if candidate is not None:return candidate
            if (turn==1 and getattr(self.inner,'_segment_c6',False)
                    and getattr(self.inner,'_segment_c6_relaxed',False)):
                return base.motor_pwm*100.,"segment_c6_exit_align",False
        return legacy

    def _legacy_phased_corner(self,base,sensors,now):
        """Experimental corner cap >40. No new steering commands.
        Distinct echoes, geometry heuristic and speed envelope are required
        for extra pace. A positive ray range is not a certified body gap.
        """
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        duty=base.motor_pwm*100.
        turn=b.turn_dir
        if (duty<=0 or b.near_wall or b.mode!="ANGLED_CORNER" or not turn
                or b.opening_side!=turn or self.inner._turn_started is None
                or self.inner._exit_count):
            armed=self._exit_armed_until if (duty>0 and not b.near_wall and b.mode=="ANGLED_CORNER" and turn and self.inner._exit_kind=="pair" and self.inner._exit_count>0) else -math.inf
            self._clear_arc()
            self._exit_armed_until=armed
            self._corner_phase="corner_uncertain"
            return duty,"corner_uncertain",False
        outer=sensors.right if turn==1 else sensors.left
        f=sensors.front
        if not (self._front_turn_clear(sensors,now,turn)
                and f.fresh(now,c.max_age_s) and .55<f.distance_m<=c.range_m
                and turn*base.steering_rad>=.7*self.inner.p.vehicle.max_steering_rad):
            self._clear_arc()
            self._corner_phase="corner_uncertain"
            return duty,"corner_uncertain",False
        key=(turn,self.inner._turn_started)
        if key!=self._arc_key:
            self._clear_arc()
            self._arc_key=key
        d=outer.distance_m
        stamp=outer.captured_at_s
        if self._arc_outer is None:
            self._arc_outer=(stamp,d,0.)
        elif stamp>self._arc_outer[0]:
            last_at,last_d,_=self._arc_outer
            interval=stamp-last_at
            slope=(d-last_d)/interval if .04<=interval<=.15 else -1.
            self._arc_outer=(stamp,d,min(0.,slope))
        self._arc_pred=d+self._arc_outer[2]*.14
        gap=nominal_outer_clearance(min(d,max(.001,self._arc_pred)),c)
        # Entry uses at most V4-style 40% pacing. A shrinking outer
        # echo, high recent straight duty or uncertain arc retains low pace.
        q=max(0.,min(1.,(d-p.corner_boost_start_m)/
                          (p.corner_boost_full_m-p.corner_boost_start_m)))
        entry=30.+10.*q if d>p.corner_boost_start_m else duty
        if self._arc_pred<.105 or self._pace_recent_pct>60:
            entry=duty
        if (isinstance(p,SegmentFastPacePlan) and self._pace_recent_pct<=p.corner_pct
                and d>=.155 and self._arc_pred>=.15 and gap is not None and gap>.085
                and f.distance_m>.70 and self._eligible_front(f,now,max(50.,self._pace_recent_pct),.15)):
            # Already established steering and clear outer trajectory:
            # do not wait for the full high-speed arc count at 25%.
            entry=max(entry,min(50.,p.corner_pct))
        if not self._eligible_front(f,now,max(entry,duty),.12):
            entry=duty
        recent_limit=(p.corner_pct if isinstance(p,SegmentFastPacePlan)
                      and self._arc_count>=2 else 60.)
        clear=(d>=.15 and self._arc_pred>=.145 and gap is not None and gap>.085
                and f.distance_m>.70 and self._pace_recent_pct<=recent_limit
                and now-self.inner._turn_started>=.25)
        if clear:
            stamps=(outer.captured_at_s,f.captured_at_s)
            if self._arc_stamps is None or all(a>b for a,b in zip(stamps,self._arc_stamps)):
                self._arc_count+=1
                self._arc_stamps=stamps
        else:
            self._arc_count=0
            self._arc_stamps=None
        if self._arc_count>=2:
            # Full additional corner pace only on genuinely wide outer
            # echoes; cap scales down before reaching the near-wall band.
            fraction=max(0.,min(1.,(min(d,self._arc_pred)-.15)/.05))
            target=40.+(p.corner_pct-40.)*fraction
            if self._eligible_front(f,now,target,.15):
                self._corner_phase="corner_arc"
                self._exit_armed_until=now+.25
                return target,"corner_arc_boost",False
        # Distinct stable outer-wall observations justify intermediate
        # pace, not the 80% arc boost. The usual raw safety gate still
        # governs the command and the retained recent-duty budget.
        if isinstance(p,SegmentFastPacePlan):
            steady=(d>=.12 and self._arc_pred>=.12 and gap is not None and gap>.085
                    and self._pace_recent_pct<=60. and f.distance_m>.70
                    and now-self.inner._turn_started>=.25
                    and self._eligible_front(f,now,max(50.,self._pace_recent_pct),.15))
            if steady:
                stamps=(outer.captured_at_s,f.captured_at_s)
                if self._segment_flow_stamps is None or all(a>b for a,b in zip(stamps,self._segment_flow_stamps)):
                    self._segment_flow_count+=1
                    self._segment_flow_stamps=stamps
                if self._segment_flow_count>=2:
                    self._corner_phase="corner_steady"
                    return min(50.,p.corner_pct),"segment_steady_50",False
            else:
                self._segment_flow_count=0
                self._segment_flow_stamps=None
        self._corner_phase="corner_entry"
        return entry,"corner_entry_limit",False

    def _adaptive_exit_target(self,base,sensors,now):
        """V8: a temporary pace limit does not discard the confirmed exit.
        Reassess only on distinct fresh echoes. No acceleration on a near
        wall, new opening, lost side, preview, or insufficient front range.
        """
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        duty=base.motor_pwm*100.
        self._exit_flow_pred=0.
        self._exit_flow_target_pct=0.
        self._exit_flow_reason=""
        if now>=self._exit_flow_until:
            self._clear_exit_flow()
            return None
        l,r,f=sensors.left,sensors.right,sensors.front
        if (duty<=0 or b.mode!="ANGLED_PAIR" or b.turn_dir or b.opening_side
                or b.near_wall or self.inner._lead_active or now<self._preview_until):
            self._clear_exit_flow()
            self._exit_flow_reason="new_turn_or_near"
            return duty,"exit_flow_cancel",False
        def wait(reason):
            self._exit_flow_reason=reason
            self._exit_flow_wait_stamps=(l.captured_at_s,r.captured_at_s,f.captured_at_s)
            return duty,"exit_flow_wait",False
        if not (all(s.fresh(now,c.max_age_s) for s in (l,r))
                and abs(l.captured_at_s-r.captured_at_s)<=.10
                and c.near_m<l.distance_m<=c.wall_max_m and c.near_m<r.distance_m<=c.wall_max_m):
            self._clear_exit_flow()
            self._exit_flow_reason="side_unknown"
            return duty,"exit_flow_cancel",False
        stamps=(l.captured_at_s,r.captured_at_s)
        error=abs(c.offset_gain*(l.distance_m-r.distance_m-c.left_ref_m+c.right_ref_m))
        old_pair=self._exit_flow_pair
        if old_pair is None:
            self._exit_flow_pair=(stamps,error)
        elif all(a>b for a,b in zip(stamps,old_pair[0])):
            self._exit_flow_delta=old_pair[1]-error
            self._exit_flow_pair=(stamps,error)
        predicted=[]
        for name,sample,ref in (("left",l,c.left_ref_m),("right",r,c.right_ref_m)):
            old=self._exit_flow_samples.get(name)
            stamp,d=sample.captured_at_s,sample.distance_m
            if old is None:
                rate=0.
            elif stamp>old[0]:
                interval=stamp-old[0]
                rate=min(0.,(d-old[1])/interval) if .04<=interval<=.15 else -1.
            elif stamp==old[0]:
                rate=old[2]
            else:
                self._clear_exit_flow()
                self._exit_flow_reason="timestamp"
                return duty,"exit_flow_cancel",False
            self._exit_flow_samples[name]=(stamp,d,rate)
            # On the far side, shrinking range while recentering can be
            # normal. Only shorten the forecast if BOTH walls have supplied
            # a new coherent pair and the centering error is improving.
            horizon=.14
            if (self._exit_flow_delta>.005 and d>=ref
                    and self._exit_flow_pair[0]==stamps):
                horizon=.08
            predicted.append(d+rate*horizon)
        gap=min(predicted)
        self._exit_flow_pred=gap
        if min(l.distance_m,r.distance_m)<=.105 or gap<=.105:
            return wait("side_margin")
        if not (abs(l.distance_m-c.left_ref_m)<=.10
                and abs(r.distance_m-c.right_ref_m)<=.10
                and abs(base.steering_rad)<=.26):
            return wait("alignment")
        if not (f.fresh(now,c.max_age_s) and .65<f.distance_m<=c.range_m):
            return wait("front_missing_or_near")
        if self._exit_flow_wait_stamps is not None:
            if not all(a>b for a,b in zip((*stamps,f.captured_at_s),self._exit_flow_wait_stamps)):
                self._exit_flow_reason="await_fresh_after_wait"
                return duty,"exit_flow_wait",False
            self._exit_flow_wait_stamps=None
        q_gap=max(0.,min(1.,(gap-.105)/.045))
        q_steer=max(0.,min(1.,(.26-abs(base.steering_rad))/.16))
        # Recenter progress may raise the intermediate cap, but never
        # above the original 60% envelope or the clearance-derived cap.
        q=min(q_gap,q_steer)
        if self._exit_flow_delta>.005:
            q=min(q_gap,max(q_steer,.35))
        target=min(p.straight_pct,35.+25.*q)
        if not (self._eligible_front(f,now,target,.15)
                and self._eligible_front(f,now,self._pace_recent_pct,.12)):
            return wait("front_budget")
        self._exit_flow_target_pct=max(duty,target)
        self._exit_flow_reason="recenter_improving" if self._exit_flow_delta>.005 else "clearance"
        return self._exit_flow_target_pct,"exit_flow_recenter",False

    def _exit_flow_target(self,base,sensors,now):
        if self.pace.adaptive_exit_enabled:
            return self._adaptive_exit_target(base,sensors,now)
        """Accelerate while the existing PD recenters after confirmed exit.
        Ray trends are warnings, not body velocity. Do not alter steering,
        front budget or zero commands. Cancel on ambiguity or closing gap.
        """
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        self._exit_flow_pred=0.
        self._exit_flow_target_pct=0.
        if not p.exit_flow_enabled or now>=self._exit_flow_until:
            self._clear_exit_flow()
            return None
        l,r,f=sensors.left,sensors.right,sensors.front
        duty=base.motor_pwm*100.
        valid=(duty>0 and b.mode=="ANGLED_PAIR" and not b.turn_dir
               and not b.opening_side and not b.near_wall
               and not self.inner._lead_active and now>=self._preview_until
               and all(s.fresh(now,c.max_age_s) for s in (l,r,f))
               and abs(l.captured_at_s-r.captured_at_s)<=.10
               and .105<l.distance_m<=.27 and .105<r.distance_m<=.27
               and abs(l.distance_m-c.left_ref_m)<=.085
               and abs(r.distance_m-c.right_ref_m)<=.085
               and abs(base.steering_rad)<=.26 and .65<f.distance_m<=c.range_m)
        if not valid:
            self._clear_exit_flow()
            return duty,"exit_flow_cancel",False
        predicted=[]
        for name,sample in (("left",l),("right",r)):
            old=self._exit_flow_samples.get(name)
            stamp,d=sample.captured_at_s,sample.distance_m
            if old is None:
                rate=0.
            elif stamp>old[0]:
                interval=stamp-old[0]
                rate=min(0.,(d-old[1])/interval) if .04<=interval<=.15 else -1.
            elif stamp==old[0]:
                rate=old[2]
            else:
                self._clear_exit_flow()
                return duty,"exit_flow_cancel",False
            self._exit_flow_samples[name]=(stamp,d,rate)
            predicted.append(d+rate*.14)
        gap=min(predicted)
        if gap<=.105:
            self._clear_exit_flow()
            return duty,"exit_flow_cancel",False
        self._exit_flow_pred=gap
        q_gap=max(0.,min(1.,(gap-.105)/.045))
        q_steer=max(0.,min(1.,(.26-abs(base.steering_rad))/.16))
        target=min(p.straight_pct,35.+25.*min(q_gap,q_steer))
        if not (self._eligible_front(f,now,target,.15)
                and self._eligible_front(f,now,self._pace_recent_pct,.12)):
            self._clear_exit_flow()
            return duty,"exit_flow_cancel",False
        self._exit_flow_target_pct=max(duty,target)
        return self._exit_flow_target_pct,"exit_flow_recenter",False

    def _segment_front_approach(self,sensors,now):
        """Anticipate a closing front ray; no change to the raw stop gate.
        The ray derivative is a warning, not a vehicle speed measurement.
        """
        f=sensors.front
        if not f.fresh(now,.12):
            return None
        old=self._segment_front_sample
        if old is None or f.captured_at_s>old.captured_at_s:
            interval=0. if old is None else f.captured_at_s-old.captured_at_s
            self._segment_front_slope=(
                min(0.,(f.distance_m-old.distance_m)/interval)
                if .04<=interval<=.15 else 0.)
            self._segment_front_sample=f
        if self._segment_front_slope>=-.30:
            return None
        horizon=getattr(self.pace,'approach_horizon_s',.18)
        if getattr(self.pace,'age_prediction',0):
            horizon+=max(0.,now-f.captured_at_s)
        projected=f.distance_m+self._segment_front_slope*horizon
        # Preserve high speed on clear approaches; progressively limit
        # only when the projected ray would consume the braking reserve.
        for pct in range(int(self.pace.straight_pct),49,-5):
            if projected>self.pace.budget(pct)[1]+.15:
                return float(pct)
        return 30.

    def _segment_recenter_target(self,base,sensors,now):
        """Accelerate while recentering in a measured paired corridor.
        No centre-reference requirement; side clearance and steering
        continuously limit speed. Raw stop, preview and recovery vetoes
        remain outside and ahead of this ordinary pacing branch.
        """
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        l,r,f=sensors.left,sensors.right,sensors.front
        if (not isinstance(p,SegmentFastPacePlan) or base.motor_pwm<=0
                or b.mode!="ANGLED_PAIR" or b.turn_dir or b.opening_side
                or b.near_wall or self.inner._lead_active
                or now<self._preview_until
                or getattr(self.debug,"stop_reason","")):
            self._recenter_reason="state_preview_or_safety"
            return None
        if not (all(q.fresh(now,.12) and .115<=q.distance_m<=.27 for q in (l,r))
                and abs(l.captured_at_s-r.captured_at_s)<=.10
                and .27<=l.distance_m+r.distance_m<=.43
                and f.fresh(now,.12) and .65<f.distance_m<=c.range_m
                and abs(base.steering_rad)<=.24):
            issues=[]
            if not all(q.fresh(now,.12) for q in (l,r)):issues.append("side_age_or_status")
            elif not all(.115<=q.distance_m<=.27 for q in (l,r)):issues.append("side_range")
            if abs(l.captured_at_s-r.captured_at_s)>.10:issues.append("side_skew")
            if all(q.fresh(now,.12) for q in (l,r)) and not .27<=l.distance_m+r.distance_m<=.43:issues.append("corridor_width")
            if not f.fresh(now,.12):issues.append("front_age_or_status")
            elif not .65<f.distance_m<=c.range_m:issues.append("front_range")
            if abs(base.steering_rad)>.24:issues.append("steering_over_024")
            self._recenter_reason=",".join(issues)
            return None
        # Retain the side-history check for a shrinking wall even when
        # the current sample is still outside the near-wall band.
        for name,sample in (("left",l),("right",r)):
            prev=self.inner._lead_previous.get(name)
            if (prev is not None and prev.status==RangeStatus.OK
                    and .04<=sample.captured_at_s-prev.captured_at_s<=.15):
                slope=min(0.,(sample.distance_m-prev.distance_m)/
                              (sample.captured_at_s-prev.captured_at_s))
                if sample.distance_m+.14*slope<.105:
                    self._recenter_reason="closing_side"
                    return None
        q_gap=max(0.,min(1.,(min(l.distance_m,r.distance_m)-.115)/.045))
        q_steer=max(0.,min(1.,(.24-abs(base.steering_rad))/.12))
        cap=min(p.straight_pct,50.+(p.straight_pct-50.)*min(q_gap,q_steer))
        for candidate in range(int(cap),49,-1):
            if self._eligible_front(f,now,max(float(candidate),self._pace_recent_pct),.15):
                self._recenter_reason="accelerating"
                return float(candidate),"segment_recenter_accel",False
        self._recenter_reason="front_budget"
        return None

    def _segment_cruise_floor(self,base,target,reason,sensors,now,recent):
        """Raise positive ordinary commands only on corroborated geometry.
        Never raise a stop, preview brake, or recovery command.
        """
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        if (not isinstance(p,SegmentFastPacePlan) or target<=0 or target>=50
                or base.motor_pwm<=0 or b.near_wall or self.inner._lead_active
                or now<self._preview_until or getattr(self.debug,'stop_reason','')):
            return target,reason
        f=sensors.front
        if not (f.fresh(now,.12) and .65<f.distance_m<=c.range_m
                and self._eligible_front(f,now,max(50.,recent),.15)):
            return target,reason
        l,r=sensors.left,sensors.right
        if b.mode=='ANGLED_PAIR' and not b.turn_dir and not b.opening_side:
            if (all(q.fresh(now,.12) and .125<=q.distance_m<=.25 for q in (l,r))
                    and abs(l.captured_at_s-r.captured_at_s)<=.10
                    and abs(l.distance_m-c.left_ref_m)<=.045
                    and abs(r.distance_m-c.right_ref_m)<=.045
                    and abs(base.steering_rad)<=.14):
                return min(50.,p.straight_pct),'segment_cruise_50'
        if (b.mode=='ANGLED_CORNER' and b.turn_dir and b.opening_side==b.turn_dir
                and self._arc_key==(b.turn_dir,self.inner._turn_started)
                and self._arc_count>=2 and self._arc_pred>=.15
                and self._front_turn_clear(sensors,now,b.turn_dir)
                and abs(base.steering_rad)>=.7*self.inner.p.vehicle.max_steering_rad
                and not self.inner._exit_count):
            return min(50.,p.corner_pct),'segment_arc_50'
        return target,reason

    def _fast_target(self,base,sensors,now):
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        l,f,r=sensors.left,sensors.front,sensors.right
        base_pct=base.motor_pwm*100.
        if base_pct<=0:
            self._clear_exit_flow()
            self._clear_arc()
            self._straight_count=0
            self._straight_stamps=None
            return base_pct,"base_stop",False
        if (isinstance(p,SegmentFastPacePlan) and b.turn_dir==1
                and getattr(self.inner,'_segment_c6',False)
                and getattr(self.inner,'_segment_c6_relaxed',False)
                and not getattr(p,'corner_flow',0)):
            # A relaxed C6 exit is not an ordinary high-curvature arc.
            # Do not re-arm the arc boost if steering briefly increases.
            self._clear_arc()
            self._straight_count=0
            self._straight_stamps=None
            return base_pct,"segment_c6_exit_align",False
        if p.early_turn_enabled and self.inner._lead_active and not b.turn_dir:
            self._clear_exit_flow()
            self._clear_arc()
            self._straight_count=0
            self._straight_stamps=None
            if isinstance(p,SegmentFastPacePlan):
                direction=self.inner._lead_active
                outer=r if direction==1 else l
                if (outer.fresh(now,.12) and .145<=outer.distance_m<=.25
                        and f.fresh(now,.12) and f.distance_m>.70
                        and not b.near_wall and abs(base.steering_rad)>=.5*self.inner.p.vehicle.max_steering_rad
                        and self._eligible_front(f,now,max(50.,self._pace_recent_pct),.15)):
                    return min(50.,p.corner_pct),"segment_early_turn_50",False
            return min(base_pct,25.),"early_turn_prepare",False
        paired=(b.mode=="ANGLED_PAIR" and not b.turn_dir and not b.opening_side
                and not b.near_wall and l.fresh(now,c.max_age_s)
                and r.fresh(now,c.max_age_s)
                and abs(l.distance_m-c.left_ref_m)<=p.side_error_m
                and abs(r.distance_m-c.right_ref_m)<=p.side_error_m
                and abs(base.steering_rad)<=p.straight_steer_rad)
        if now<self._preview_until and b.mode=="ANGLED_PAIR":
            self._clear_exit_flow()
            self._straight_count=0
            self._straight_stamps=None
            # For the new profile use an intermediate approach speed
            # only when the two real side rays and front support it.
            if (isinstance(p,SegmentFastPacePlan) and not b.near_wall
                    and all(q.fresh(now,.12) and .145<=q.distance_m<=.25 for q in (l,r))
                    and f.fresh(now,.12) and f.distance_m>.70
                    and self._eligible_front(f,now,max(50.,self._pace_recent_pct),.15)):
                return min(50.,p.corner_pct),"segment_preview_50",False
            return base_pct,"corner_preview_brake",False
        flow=self._exit_flow_target(base,sensors,now)
        if flow is not None and flow[1]=="exit_flow_wait":
            self._straight_count=0
            self._straight_stamps=None
            return flow
        if flow is not None and flow[1]=="exit_flow_cancel":
            self._straight_count=0
            self._straight_stamps=None
            if b.mode=="ANGLED_PAIR":
                return flow
            flow=None
        if p.corner_pct>40 and b.mode=="ANGLED_PAIR":
            # The normal controller has already confirmed the exit with
            # distinct paired echoes. Permit a bounded intermediate pace
            # only while those echoes still support a centred corridor.
            if (not p.exit_flow_enabled and now<self._exit_armed_until and not b.turn_dir and not b.opening_side
                    and not b.near_wall and all(s.fresh(now,c.max_age_s) for s in (l,r,f))
                    and abs(l.distance_m-c.left_ref_m)<=.035
                    and abs(r.distance_m-c.right_ref_m)<=.035
                    and abs(base.steering_rad)<=.18 and f.distance_m>.70
                    and self._eligible_front(f,now,min(50.,p.straight_pct),.15)
                    and not paired):
                self._corner_phase="corner_exit"
                return min(50.,p.straight_pct),"corner_exit_ramp",False
            self._clear_arc()
        entered=self._straight_count>=p.straight_confirm
        front_min=p.straight_hold_front_m if entered else p.straight_entry_front_m
        if paired and f.fresh(now,c.max_age_s) and f.distance_m>front_min and self._eligible_front(f,now,p.straight_pct,.12):
            stamps=(l.captured_at_s,r.captured_at_s,f.captured_at_s)
            if self._straight_stamps is None or all(a>b for a,b in zip(stamps,self._straight_stamps)):
                self._straight_count+=1
                self._straight_stamps=stamps
            if self._straight_count>=p.straight_confirm:
                self._clear_exit_flow()
                return p.straight_pct,"straight_boost",False
            recenter=self._segment_recenter_target(base,sensors,now)
            if recenter is not None:
                return recenter
            return flow if flow is not None else (base_pct,"straight_confirming",False)
        # Hold (never increase) an already active straight boost over ONE
        # timeout, only with fresh genuine previous front clearance. No
        # synthetic timeout range and no new confirmation from old data.
        if (paired and entered and self._applied_pct>30
                and f.status==RangeStatus.TIMEOUT and self._timeouts["front"]==1
                and 0<=now-f.captured_at_s<=c.max_age_s):
            last=self._last_ok["front"]
            if (last is not None and last.fresh(now,c.max_age_s)
                    and last.distance_m>p.straight_entry_front_m
                    and last.distance_m-self.sp.v_max_mps*(now-last.captured_at_s)>.52
                    and self._eligible_front(last,now,self._applied_pct,.12)):
                return min(self._applied_pct,p.straight_pct),"one_timeout_hold",True
        self._straight_count=0
        self._straight_stamps=None
        if flow is not None:
            return flow
        recenter=self._segment_recenter_target(base,sensors,now)
        if recenter is not None:
            return recenter
        if p.corner_pct>40:
            return self._phased_corner(base,sensors,now)
        if (p.corner_pct>base_pct and b.mode=="ANGLED_CORNER"
                and b.turn_dir and not b.near_wall and b.opening_side==b.turn_dir):
            outer=r if b.turn_dir==1 else l
            if (outer.fresh(now,c.max_age_s)
                    and p.corner_boost_start_m<outer.distance_m<=c.wall_max_m
                    and abs(base.steering_rad)>=.7*self.inner.p.vehicle.max_steering_rad
                    and f.fresh(now,c.max_age_s) and f.distance_m>p.corner_boost_front_m):
                # Keep the old 30% corner pace near the outer wall, with
                # progressive boost only on larger valid outer echoes.
                q=max(0.,min(1.,(outer.distance_m-p.corner_boost_start_m)/
                                  (p.corner_boost_full_m-p.corner_boost_start_m)))
                target=min(p.corner_pct,30.)+max(0.,p.corner_pct-30.)*q
                if self._eligible_front(f,now,target,.12):
                    return target,"corner_clearance_scaled",False
        return base_pct,"geometry_or_front_limit",False

    def step(self,sensors,track,now_s):
        p=self.pace
        c=self.inner.c
        self._recenter_reason="not_evaluated"
        self._corner_limits=""
        self._corner_flow.detail={}
        dt=0. if self._pace_at is None else max(0.,now_s-self._pace_at)
        self._pace_at=now_s
        self._history=[(at,d) for at,d in self._history if now_s-at<=p.history_s]
        # Never use just the newly requested lower duty as current speed.
        recent=max([30.,self._applied_pct]+[d for _,d in self._history])
        self._pace_recent_pct=recent
        if isinstance(p,SegmentFastPacePlan):
            self.inner._segment_recent_duty=recent
        self._pace_budget(recent)
        if self._side_recheck is not None:
            self._clear_exit_flow()
            self._clear_arc()
            return self._recheck_step(sensors,track,now_s,recent)
        if self._front_recheck is not None:
            self._clear_exit_flow()
            self._clear_arc()
            return self._front_recheck_step(sensors,track,now_s,recent)
        approach_cap=self._segment_front_approach(sensors,now_s) if isinstance(p,SegmentFastPacePlan) else None
        self._preview_corner(sensors,now_s)
        front_candidate=self._front_spike_candidate(sensors,now_s,recent)
        candidate=self._side_spike_candidate(sensors,now_s,recent)
        prior_steer=self.inner._steer
        prior_turn=self.inner._turn_dir
        prior_exit_kind=self.inner._exit_kind
        prior_exit_samples={name:self._last_ok[name] for name in ("left","right")} if (isinstance(p,FastPacePlan) and p.exit_flow_enabled and prior_turn and prior_exit_kind=="pair") else {}
        try:
            base=super().step(sensors,track,now_s)
        except SupervisorStop as exc:
            self._clear_exit_flow()
            self._clear_arc()
            b=self.inner.debug
            if (front_candidate and exc.reason=="FRONT_CLEARANCE" and not self._latched
                    and b.mode=="ANGLED_CORNER" and b.turn_dir and not b.near_wall
                    and b.opening_side==b.turn_dir
                    and self._front_turn_clear(sensors,now_s,b.turn_dir)):
                stamp=sensors.front.captured_at_s
                self._front_recheck_count+=1
                self._front_recheck=dict(start=now_s,trigger_stamp=stamp,last_stamp=stamp,
                    clear=0,steer=b.ultrasonic_steer,turn=b.turn_dir)
                return self._front_recheck_output(now_s,"front_recheck_trigger",b.ultrasonic_steer)
            if (candidate is None or self._latched or
                    exc.reason not in ("SIDE_CONTACT_"+candidate.upper(),"ANGLED_SIDE_STOP")):
                raise
            stamp=getattr(sensors,candidate).captured_at_s
            self._side_recheck_count+=1
            self._side_recheck=dict(side=candidate,start=now_s,trigger_stamp=stamp,
                                    last_stamp=stamp,clear=0,steer=prior_steer)
            return self._recheck_output(now_s,"side_recheck_trigger",prior_steer)
        if isinstance(p,FastPacePlan):
            if now_s<self._front_recovery_until:
                self._clear_exit_flow()
                self._clear_arc()
                return self._front_recheck_output(now_s,"front_recovery_low_duty",
                    base.steering_rad,min(25.,base.motor_pwm*100.))
            if now_s<self._side_recovery_until:
                self._clear_exit_flow()
                self._clear_arc()
                # Do not inherit pre-stop straight confirmations or boost.
                return self._recheck_output(now_s,"side_recovery_low_duty",
                    base.steering_rad,min(25.,base.motor_pwm*100.))
            b=self.inner.debug
            if (p.exit_flow_enabled and prior_turn and prior_exit_kind=="pair" and not b.turn_dir
                    and b.mode=="ANGLED_PAIR" and base.motor_pwm>0
                    and not b.near_wall and not b.opening_side):
                self._clear_exit_flow()
                self._exit_flow_until=now_s+(1.0 if p.adaptive_exit_enabled else .65)
                # First exit tick can already compare to the previous paired
                # observation; a retained sample never creates a new slope.
                for name,old in prior_exit_samples.items():
                    sample=getattr(sensors,name)
                    if (old is not None and .105<old.distance_m<=.27
                            and 0<=sample.captured_at_s-old.captured_at_s<=.15):
                        self._exit_flow_samples[name]=(old.captured_at_s,old.distance_m,0.)
            target,reason,held=self._fast_target(base,sensors,now_s)
            if isinstance(p,SegmentFastPacePlan):
                if not (p.corner_flow and b.mode=="ANGLED_CORNER"):
                    target,reason=self._segment_cruise_floor(base,target,reason,sensors,now_s,recent)
                if approach_cap is not None and target>approach_cap:
                    target=approach_cap
                    reason='segment_front_approach'
            requested=target
            base_pct=base.motor_pwm*100.
            if target>base_pct:
                target=min(target,max(base_pct,self._applied_pct)+p.accel_pct_s*min(dt,.10))
            self._applied_pct=target
            self._history.append((now_s,target))
            self.debug=PaceDebug(**vars(self.debug),pace_reason=reason,
                                 recenter_reason=self._recenter_reason,
                                 corner_limits=self._corner_limits,
                                 corner_flow_detail=json.dumps(self._corner_flow.detail),
                                 pace_straight_count=self._straight_count,
                                 pace_target_pct=requested,pace_applied_pct=target,
                                 pace_recent_pct=recent,pace_front_hold=held,
                                 side_recheck_count=self._side_recheck_count,
                                 front_recheck_count=self._front_recheck_count,
                                 corner_preview_side=self._preview_side if now_s<self._preview_until else "",
                                 corner_phase=self._corner_phase,corner_clear_samples=self._arc_count,
                                 corner_outer_pred_m=self._arc_pred,
                                 early_turn_dir=self.inner._lead_active,
                                 early_turn_source=self.inner._lead_source,
                                 exit_flow_active=now_s<self._exit_flow_until,
                                 exit_flow_pred_m=self._exit_flow_pred,
                                 exit_flow_target_pct=self._exit_flow_target_pct,
                                 exit_flow_reason=self._exit_flow_reason,
                                 exit_flow_recenter_delta_m=self._exit_flow_delta)
            return ControlCommand(target/100.,base.steering_rad)
        b=self.inner.debug
        raw=(sensors.left,sensors.right,sensors.front)
        fresh=all(s.fresh(now_s,c.max_age_s) for s in raw)
        l,r,f=raw
        straight=(base.motor_pwm>0 and b.mode=="ANGLED_PAIR"
                  and not b.turn_dir and not b.opening_side and not b.near_wall
                  and fresh and abs(l.distance_m-c.left_ref_m)<=.035
                  and abs(r.distance_m-c.right_ref_m)<=.035
                  and f.distance_m>.70 and abs(base.steering_rad)<=.10)
        if straight:
            stamps=(l.captured_at_s,r.captured_at_s,f.captured_at_s)
            if self._straight_stamps is None or all(a>b for a,b in zip(stamps,self._straight_stamps)):
                self._straight_count+=1
                self._straight_stamps=stamps
        else:
            self._straight_count=0
            self._straight_stamps=None

        target=base.motor_pwm*100.
        if target>0 and self._straight_count>=3:
            if self._eligible_front(f,now_s,p.straight_pct,.12):
                target=p.straight_pct
        elif target>0 and p.corner_pct>target and b.mode=="ANGLED_CORNER" and b.turn_dir and not b.near_wall:
            outer=r if b.turn_dir==1 else l
            if (b.opening_side==b.turn_dir and outer.fresh(now_s,c.max_age_s)
                    and .105 < outer.distance_m <= c.wall_max_m
                    and abs(base.steering_rad)>=.7*self.inner.p.vehicle.max_steering_rad
                    and f.fresh(now_s,c.max_age_s) and f.distance_m>.55
                    and self._eligible_front(f,now_s,p.corner_pct,.12)):
                target=p.corner_pct
        # Immediate return to the baseline command on uncertainty; never
        # ramp a stop upward. Acceleration is bounded and opt-in only.
        base_pct=base.motor_pwm*100.
        if target>base_pct:
            target=min(target,max(base_pct,self._applied_pct)+p.accel_pct_s*min(dt,.10))
        self._applied_pct=target
        self._history.append((now_s,target))
        return ControlCommand(target/100.,base.steering_rad)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--drive",action="store_true",help="dry gate then explicit GO")
    ap.add_argument("--straight",type=int,choices=(30,40,50,60,70,80,90,100),default=40)
    ap.add_argument("--corner",type=int,choices=(25,30,35,40,45,50,55,60),default=25)
    ap.add_argument("--fast",action="store_true",help="opt-in fast acceleration and clearance-scaled corner pace")
    ap.add_argument("--no-side-recheck",action="store_true",help="restore immediate terminal side contact stop")
    ap.add_argument("--no-front-recheck",action="store_true",help="disable stationary front echo recheck")
    ap.add_argument("--no-corner-preview",action="store_true",help="disable side trend early braking")
    ap.add_argument("--early-turn",action="store_true",help="opt-in V6 bounded paired-trend early steering")
    ap.add_argument("--exit-flow",action="store_true",help="opt-in V7 simultaneous PD recentering and bounded acceleration")
    ap.add_argument("--adaptive-exit",action="store_true",help="opt-in V8 retry exit acceleration on fresh echoes")
    ap.add_argument("--early-turn-v2",action="store_true",help="opt-in V8 opening plus outer trend preview")
    ap.add_argument("--accept-estimated",action="store_true",
                    help="explicit acknowledgement of unverified high-speed model")
    ap.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    ap.add_argument("--battery",type=float,default=11.9)
    ap.add_argument("--seconds",type=float,default=120.)
    ap.add_argument("--label",default="paced")
    args=ap.parse_args(argv)
    if not math.isfinite(args.seconds) or not 1<=args.seconds<=120:
        ap.error("seconds must be 1..120")
    if not math.isfinite(args.battery) or args.battery<=0:
        ap.error("battery must be positive finite")
    if args.corner>args.straight:
        ap.error("corner exceeds straight cap")
    if args.adaptive_exit and not args.exit_flow:
        ap.error("adaptive exit requires --exit-flow")
    if args.early_turn_v2 and not args.early_turn:
        ap.error("early-turn-v2 requires --early-turn")
    if (args.early_turn or args.exit_flow) and not args.fast:
        ap.error("early turn and exit flow require --fast")
    if args.corner>40 and not args.fast:
        ap.error("corner above 40 requires --fast")
    if args.drive and (args.straight>30 or args.corner>25) and not args.accept_estimated:
        ap.error("high pace requires --accept-estimated; verify speed/coast before escalation")
    data=corrected_copy(json.loads(args.measurements.read_text()))
    row=next(r for r in data["motor"]["speed_table"] if r["duty_pct"]==30)
    plan_type=FastPacePlan if args.fast else PacePlan
    pace=plan_type(straight_pct=args.straight,corner_pct=args.corner,
                  speed30_mps=float(row["speed_mps"]),
                  cycle_s=float(data["ultrasonic"]["cycle_period_s"]),
                  read_p95_s=float(data["ultrasonic"]["read_ms_p95"])/1000.)
    if args.fast:
        from dataclasses import replace
        pace=replace(pace,side_recheck_enabled=int(not args.no_side_recheck),
                     front_recheck_enabled=int(not args.no_front_recheck),
                     corner_preview_enabled=int(not args.no_corner_preview),
                     early_turn_enabled=int(args.early_turn),
                     exit_flow_enabled=int(args.exit_flow),
                     adaptive_exit_enabled=int(args.adaptive_exit),
                     early_turn_v2_enabled=int(args.early_turn_v2))
    tuning=AngledTuning()
    resolve_m1(data,tuning)
    print("PACED: provisional motion model, no camera. Original file unchanged.")
    print("Coast calibration: 30=0.37 mm, 80=3.7 mm (provisional), 100=3.7 mm (operator-reported).")
    print(f"Straight cap {pace.straight_pct:g}%, corner cap {pace.corner_pct:g}%; fast={args.fast}, acceleration={pace.accel_pct_s:g} pct/s.")
    if args.fast:
        print(f"FAST V{8 if (pace.adaptive_exit_enabled or pace.early_turn_v2_enabled) else (7 if pace.exit_flow_enabled else (6 if pace.early_turn_enabled else 5))}: side_recheck={pace.side_recheck_enabled}, front_recheck={pace.front_recheck_enabled}, corner_preview={pace.corner_preview_enabled}, phased_corner={int(pace.corner_pct>40)}, early_turn={pace.early_turn_enabled}, exit_flow={pace.exit_flow_enabled}, adaptive_exit={pace.adaptive_exit_enabled}, early_turn_v2={pace.early_turn_v2_enabled}")
    for duty in sorted({30,pace.straight_pct,pace.corner_pct}):
        v,stop,_=pace.budget(duty)
        print(f"PWM {duty:g}%: provisional speed bound {v:.3f} m/s, front budget {100*stop:.2f} cm")
    print("Place stationary car in center of straight, both walls visible.")
    folder,end=run_once(data,tuning,args.battery,5.,True,args.label+"-dry",pace=pace)
    passed,why=dry_gate(folder,end)
    print("DRY","PASS" if passed else "FAIL",why,flush=True)
    if not passed:
        return 2
    if not args.drive:
        return 0
    print("Clear closed track, no people near car. Operator at Ctrl+C.")
    print("Keep the previous clean pace as fallback; increase only after motion verification.")
    if input("Reposition at chosen start; type GO to move: ").strip()!="GO":
        return 1
    _,end=run_once(data,tuning,args.battery,args.seconds,False,args.label+"-drive",pace=pace)
    return 0 if end in ("max_run_s","ctrl-c") else 2


if __name__=="__main__":
    # run_once imports this module by its canonical name. Construct the
    # plan there too so the opt-in class is identical under python -m.
    from racing.field.angled_pace import main as canonical_main
    raise SystemExit(canonical_main())
