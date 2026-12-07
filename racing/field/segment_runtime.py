"""Integrated, non-actuating entry -> local registration -> raceline proposal.

Called after the existing traffic-light stage releases racing. No light detection.
No controller is allowed to send its proposal to GPIO here. Initial entry
uses the existing low-speed angled controller/supervisor; the raceline
candidate is independently checked against actual sensor evidence.
"""
from dataclasses import dataclass, replace
import math
import time

import numpy as np
from racing.interfaces import ControlCommand, RangeStatus, STOP_REQUEST, TrackState
from racing.field.segment_entry import EntrySync
from racing.field.angled_race import AngledCalibration, AngledController, AngledSupervisor
from racing.field.supervisor import SupervisorStop
from racing.field.angled_pace import FastPacePlan
from racing.field.segment_narrow_entry import NarrowEntryController, NARROW_RAW_MIN
from racing.simulation.segment_closed_loop import RollingFilter
from racing.simulation.segment_raceline import speed, NAMES


def straight_prior(model,sensors,now,allow_front_timeout=False):
    """Broad post-C6 straight prior; no guessed entry distance or exact s reset.

    One asynchronous snapshot, evaluated with deliberately broad noise.
    The front observation must carry longitudinal information. This is a
    candidate fit to a nominal map, not a verified physical pose.
    """
    values=[]
    for name in NAMES:
        sample=getattr(sensors,name)
        if (name=="front" and allow_front_timeout and sample.status==RangeStatus.TIMEOUT
                and 0<=now-sample.captured_at_s<=.12):
            values.append(None)
            continue
        if not sample.fresh(now,.12) or not .04<sample.distance_m<=1.:
            return None,"missing_or_stale_echo"
        values.append(sample.distance_m)
    l,f,r=values
    if not (.09<=l<=.30 and .09<=r<=.30 and (f is None or .18<=f<=1.)):
        return None,"not_clear_paired_corridor"
    stamps=[getattr(sensors,n).captured_at_s for n in NAMES]
    if max(stamps)-min(stamps)>.10:
        return None,"echo_skew"
    a,b=model.table.bounds["6:after"]
    # The map origin is C6 exit, not the traffic light. Include a small
    # pre-tangent band but never search other straights or other corners.
    grid=np.meshgrid(np.arange(a-.08,b+.001,.02),
                     np.arange(-.10,.101,.01),
                     np.arange(-.32,.321,.04),indexing="ij")
    states=np.column_stack([g.ravel() for g in grid]+[np.ones(grid[0].size)])
    sigmas=(.045,.065,.045)
    score=np.zeros(len(states))
    valid=np.ones(len(states),dtype=bool)
    for j,z in enumerate(values):
        pred=model.table.expected(states,j)
        if z is None:
            score+=np.log(np.where(np.isfinite(pred),.20,.80))
            continue
        err=np.where(np.isfinite(pred),abs(pred-z),np.inf)
        valid&=err<=2.5*sigmas[j]
        score-=.5*(err/sigmas[j])**2
    if not np.any(valid):
        return None,"map_mismatch"
    states=states[valid]; score=score[valid]
    w=np.exp(score-score.max());w/=w.sum()
    # Preserve ambiguity; no handoff until a moving filter converges.
    return (states,w),"provisional_candidate"


def duty_for_speed(v):
    return float(np.interp(v,[0.,.2387,.317,1.10,1.45],[0.,25.,30.,80.,100.]))


def straight_consensus(model,pf,margin=.20):
    """Geometry-only slow fallback when posterior mass is on one straight.

    This is not a position reset. The longitudinal distribution remains
    unchanged and must be refined by real echoes approaching a corner.
    """
    mean=pf.w@pf.p
    turn=math.floor(mean[0]/model.total)
    for a,_,length_m,k in model.pieces:
        if abs(k)>1e-9 or length_m<=2*margin:
            continue
        lo=turn*model.total+a+margin
        hi=turn*model.total+a+length_m-margin
        mask=(pf.p[:,0]>=lo)&(pf.p[:,0]<=hi)
        if float(pf.w[mask].sum())>=.95:
            return float(np.clip(-2.5*mean[1]-.8*mean[2],-.12,.12))
    return None


def posterior_speed_cap(model,reference,pf,plan,nominal_speed):
    """Conservative upcoming reference speeds over the posterior support.

    Reserve 180ms reaction time and use 1.5m/s² planning deceleration.
    Applies only in the simulated experimental mode.
    """
    c=np.cumsum(pf.w);c[-1]=1.
    ids=np.searchsorted(c,(np.arange(32)+.5)/32)
    q=pf.p[ids,0]
    delay=max(0.,nominal_speed)*.18
    offsets=np.linspace(0.,.65,27)
    j=np.rint((q[:,None]+offsets[None,:]+delay)/model.total*reference.n).astype(int)%reference.n
    limits=np.sqrt(plan[j]**2+3.*offsets[None,:])
    return float(np.quantile(limits.min(axis=1),.10))


def upcoming_turn_consensus(model,states,horizon=.35):
    """Same eight lookahead positions as before, vectorized across particles."""
    positions=(states[:,0,None]+np.linspace(0.,horizon,8)[None,:])%model.total
    positive=np.zeros(len(states),dtype=bool)
    negative=np.zeros(len(states),dtype=bool)
    for start,_,length,k in model.pieces:
        if abs(k)<=1e-9:
            continue
        hits=np.any((positions>=start)&(positions<start+length),axis=1)
        if k>0:
            positive|=hits
        else:
            negative|=hits
    if np.count_nonzero(positive&~negative)>=.875*len(states):
        return 1
    if np.count_nonzero(negative&~positive)>=.875*len(states):
        return -1
    return 0


def field_degraded_command(model,reference,pf,plan,now,sensors,accepted_history,
                           last_confident,previous_duty,previous_wheel,v_est,pace,map_guard,last_front=None):
    """Short continuation after recent valid localization, never a pose reset.

    Fresh raw front clearance, at least one recently map-matched side echo,
    tight posterior, agreement and nominal braking footprint are required.
    The guard is conditional on model accuracy, not a physical safety proof.
    """
    if last_confident is None or not 0<=now-last_confident<=.30:
        return None,"grace_expired"
    if pf is None or pf.lost or map_guard is None:
        return None,"no_filter_or_map"
    if any(getattr(sensors,n).status in (RangeStatus.INVALID,RangeStatus.MISSING)
           for n in NAMES):
        return None,"sensor_fault"
    f=sensors.front
    vmax,stop,credit=pace.budget(max(30.,previous_duty))
    real=f.fresh(now,.18) and 0<f.distance_m<=1.
    held=(f.status==RangeStatus.TIMEOUT and 0<=now-f.captured_at_s<=.18
          and last_front is not None and last_front.fresh(now,.22)
          and last_front.distance_m<=1.)
    # Same recent genuine front evidence used by the independent gate.
    # Never count a held echo as a new observation or invent a distance.
    if real:
        clearance=f.distance_m-vmax*max(0.,now-f.captured_at_s-credit)
    elif held:
        clearance=last_front.distance_m-vmax*(now-last_front.captured_at_s)
    else:
        return None,"front_unconfirmed"
    if clearance<=stop+.10:
        return None,"front_braking"
    sides=[j for j,n in ((0,"left"),(2,"right"))
           if getattr(sensors,n).fresh(now,.18)
           and .09<=getattr(sensors,n).distance_m<=.30]
    if not sides or any(getattr(sensors,n).fresh(now,.18)
                       and getattr(sensors,n).distance_m<.09 for n in ("left","right")):
        return None,"side_clearance"
    evidence=sum(j in accepted_history and 0<=now-accepted_history[j]<=.24 for j in sides)
    if not evidence:
        return None,"recent_side_evidence_missing"
    mean,spread,xy,yaw=pf.report([])
    if spread[0]>.25 or spread[1]>.045 or spread[2]>.20:
        return None,"posterior_wide"
    c=np.cumsum(pf.w);c[-1]=1.
    ids=np.searchsorted(c,(np.arange(16)+.5)/16)
    states=pf.p[ids]
    positions,headings=model.pose(states)
    proposals=np.asarray([reference.command(pos,h,q[0],v_est,plan)
                          for pos,h,q in zip(positions,headings,states)])
    angle=float(np.median(proposals[:,0]))
    disagreement=np.quantile(abs(proposals[:,0]-angle),.9)>.12
    why="field_degraded_localization"
    if disagreement:
        # At a straight-to-turn transition, a few centimetres of progress
        # uncertainty can produce very different pursuit angles. Permit a
        # bounded local correction only if the upcoming turn direction is
        # shared and both actual side echoes support corridor guidance.
        if not hasattr(model,"pieces") or not hasattr(model,"total"):
            return None,"steering_disagreement"
        direction=upcoming_turn_consensus(model,states)
        if not direction or len(sides)!=2:
            return None,"steering_disagreement"
        if direction*previous_wheel<-.05:
            return None,"turn_direction_conflict"
        # The inside wall changes naturally at turn entry. Use the
        # outer wall's measured-minus-map residual, not a straight
        # left-minus-right centering error on a curved corridor.
        outer=2 if direction>0 else 0
        if outer not in sides or outer not in accepted_history or not 0<=now-accepted_history[outer]<=.24:
            return None,"outer_wall_evidence_missing"
        predicted=model.table.expected(states,outer)
        good=np.isfinite(predicted)
        if np.count_nonzero(good)<.75*len(states):
            return None,"outer_wall_prediction_missing"
        expected=float(np.median(predicted[good]))
        measured=getattr(sensors,NAMES[outer]).distance_m
        correction=float(np.clip(direction*2*.539*(expected-measured),-.08,.08))
        change=float(np.clip(.5*(angle-previous_wheel)+.5*correction,-.06,.06))
        angle=float(np.clip(previous_wheel+change,-.384,.384))
        if direction*angle<0.:
            return None,"wall_feedback_turn_conflict"
        why="field_degraded_turn_feedback"
    # Keep the normal plan, but no acceleration while degraded.
    target=min(35. if disagreement or held else 40.,max(25.,previous_duty),duty_for_speed(float(np.quantile(proposals[:,1],.1))))
    if target<25.:
        return None,"plan_below_moving_floor"
    ok,detail=map_guard.check(pf,angle,previous_wheel,max(30.,previous_duty),v_est,evidence)
    if not ok:
        return None,detail
    return (angle,speed(target)),why


class EntryPace:
    """Simulation-only acceleration with real echoes and recent-duty budget.

    Never replace a baseline stop or steering. Opening is a topology cue,
    not free-space evidence. A plausible side echo alone cannot authorize
    fast travel. No hardware activation is provided.
    """
    def __init__(self,cap,pace):
        if cap not in (30,50,60,80):
            raise ValueError("entry cap must be 30/50/60/80")
        self.cap=cap
        self.pace=pace
        self.history=[]
        self.last=None
        self.stop_reason=None
        self.last_front=None
        self.front_stamp=None
        self.front_timeouts=0

    def observe_front(self,f,now):
        if self.front_stamp is None or f.captured_at_s>self.front_stamp:
            self.front_stamp=f.captured_at_s
            self.front_timeouts=self.front_timeouts+1 if f.status==RangeStatus.TIMEOUT else 0
            if f.fresh(now,.18) and f.distance_m<=1.:
                self.last_front=f

    def command(self,base,sensors,now,previous_duty,uncertain,narrow=False,allow_timeout=False,allow_boost=True):
        dt=.032 if self.last is None else now-self.last
        self.last=now
        self.history=[(t,v) for t,v in self.history if now-t<=.50]
        self.history.append((now,previous_duty))
        recent=max(30.,max(v for _,v in self.history))
        if self.stop_reason:
            return STOP_REQUEST
        self.observe_front(sensors.front,now)
        if base.motor_pwm<=0:
            if recent>30:
                self.stop_reason="entry_baseline_stop_at_speed"
            return base
        f=sensors.front
        side=sensors.right
        side_ok=side.fresh(now,.12) and .105<=side.distance_m<=.30
        l=sensors.left
        left_ok=(not l.fresh(now,.18) or l.distance_m>=.105)
        real_front=f.fresh(now,.12) and f.distance_m<=1.
        if real_front:
            self.last_front=f
        # A known empty entrance plus two distinct fresh misses is a
        # provisional far observation, never an exact one-metre range.
        side_evidence=(side.fresh(now,.12) and NARROW_RAW_MIN<=side.distance_m<=.30
                       and 0<=now-l.captured_at_s<=.18 and
                       (l.status==RangeStatus.TIMEOUT or l.fresh(now,.18)))
        far=(allow_timeout and self.front_timeouts>=2 and f.status==RangeStatus.TIMEOUT
             and 0<=now-f.captured_at_s<=.12 and side_evidence
             and (self.last_front is None or self.last_front.distance_m>.52))
        # While braking retain the previous high-duty stopping envelope.
        def enough(duty,margin):
            vmax,stop,credit=self.pace.budget(max(recent,duty))
            available=(f.distance_m if real_front else .75 if far else None)
            return available is not None and available>stop+vmax*max(0.,now-f.captured_at_s-credit)+margin
        if recent>30 and not enough(recent,.02):
            # A lost ping does not create free space. Use only a recent
            # genuine clearance, reduced by upper-speed travel, while
            # reducing the duty. Never retain it on INVALID/MISSING.
            old=self.last_front
            vmax,stop,credit=self.pace.budget(recent)
            held=(f.status==RangeStatus.TIMEOUT and
                  0<=now-f.captured_at_s<=.18 and old is not None and
                  old.fresh(now,.22) and
                  old.distance_m-vmax*(now-old.captured_at_s)>stop+.02)
            if held:
                return ControlCommand(min(base.motor_pwm,.30),base.steering_rad)
            self.stop_reason="entry_high_speed_clearance"
            return STOP_REQUEST
        if self.cap==30 or not allow_boost:
            return base
        target=100*base.motor_pwm
        maximum=min(self.cap,50 if uncertain or far else self.cap)
        if narrow:
            # Near-contact corridors are not high-speed verified. Allow
            # intermediate boost only with two fresh, balanced echoes.
            paired=all(s.fresh(now,.12) and .06<=s.distance_m<=.30 for s in (l,side))
            balanced=paired and abs(l.distance_m-side.distance_m+.0071)<=.02
            if balanced:
                side_ok=left_ok=True
                if min(l.distance_m,side.distance_m)<.105:
                    maximum=min(maximum,50)
            else:
                maximum=30
        if side_ok and left_ok and abs(base.steering_rad)<=.12 and (real_front or far):
            for candidate in range(maximum,30,-5):
                # Reserve approach clearance before registration. This is
                # deliberately conservative until front geometry is known.
                if enough(candidate,.30):
                    target=max(target,float(candidate))
                    break
        target=min(target,max(100*base.motor_pwm,previous_duty+150*max(0.,dt)))
        return ControlCommand(target/100.,base.steering_rad)


class ProposalSafety:
    """Independent stop gate. No synthetic front clearance from TIMEOUT.

    Defaults to 30% and its existing provisional front stopping budget.
    Higher caps are simulation only and use the existing pace budget.
    """
    def __init__(self,params,max_steer,cap=30,pace=None):
        self.sp=params
        self.max_steer=max_steer
        self.cap=cap
        self.pace=pace
        self.history=[]
        self.last_now=None
        self.latched=""
        self.last_front=None
        self.stamps={}
        self.faults=dict.fromkeys(NAMES,0)

    def check(self,sensors,now,cmd,localized,previous_duty=0.,timeout_guard=None,recovery_guard=None,field_timeout_guard=None,pause_uncertain=False):
        if self.latched:
            return STOP_REQUEST,self.latched
        def stop(reason):
            self.latched=reason
            return STOP_REQUEST,reason
        if not math.isfinite(now) or (self.last_now is not None and
                not 0<now-self.last_now<=.15):
            return stop("clock_or_loop_gap")
        self.last_now=now
        for name in NAMES:
            s=getattr(sensors,name)
            stamp=s.captured_at_s
            if stamp>now or stamp<self.stamps.get(name,-math.inf):
                return stop("echo_clock")
            if stamp>self.stamps.get(name,-math.inf):
                self.stamps[name]=stamp
                self.faults[name]=self.faults[name]+1 if s.status in (RangeStatus.INVALID,RangeStatus.MISSING) else 0
            if self.faults[name]>=self.sp.fault_stop_count:
                return stop("sensor_fault_"+name)
            if name!="front" and s.fresh(now,.18) and s.distance_m<.05:
                return stop("side_contact_"+name)
        if not localized and not pause_uncertain:
            return stop("localization_uncertain")
        if not 0<=cmd.motor_pwm<=self.cap/100. or abs(cmd.steering_rad)>self.max_steer:
            return stop("command_outside_low_speed_envelope")
        f=sensors.front
        if f.status==RangeStatus.OK and f.fresh(now,.18) and f.distance_m<=1.:
            self.last_front=f
        elif f.status in (RangeStatus.INVALID,RangeStatus.MISSING):
            return stop("front_fault")
        self.history=[(t,v) for t,v in self.history if now-t<=.50]
        self.history.append((now,previous_duty))
        recent=max(30.,100*cmd.motor_pwm,max(v for _,v in self.history))
        vmax,stop_m,credit=(self.sp.v_max_mps,self.sp.front_stop_m,getattr(self.sp,"front_age_credit_s",0.))
        if recent>30:
            if self.pace is None:
                return stop("high_speed_budget_missing")
            vmax,stop_m,credit=self.pace.budget(recent)
        real=f.fresh(now,.18) and f.distance_m<=1.
        reason="shadow_guard_pass"
        if real:
            bound=f.distance_m-vmax*max(0.,now-f.captured_at_s-credit)
            if bound<=stop_m+.02:
                return stop("front_clearance")
        else:
            if f.status!=RangeStatus.TIMEOUT or not 0<=now-f.captured_at_s<=.18:
                return stop("front_unknown")
            old=self.last_front
            held=(old is not None and old.fresh(now,.22) and
                  old.distance_m-vmax*(now-old.captured_at_s)>stop_m+.02)
            if held:
                cmd=ControlCommand(min(cmd.motor_pwm,max(.30,previous_duty/100.)),cmd.steering_rad)
                reason="front_held_no_acceleration"
            elif field_timeout_guard is not None:
                # Actual TIMEOUT plus corroborating map/side evidence; no
                # synthetic exact range. Do not erase a close real return.
                if old is not None and old.distance_m<=stop_m+.10:
                    return stop('timeout_after_close_front')
                ok,detail=field_timeout_guard(recent)
                if not ok:
                    return stop('field_timeout_'+detail)
                cmd=ControlCommand(min(cmd.motor_pwm,.50,max(.30,previous_duty/100.)),cmd.steering_rad)
                reason='field_map_consistent_timeout'
            elif timeout_guard is not None:
                # Explicitly simulation-only geometry. No invented range.
                ok,detail=timeout_guard(recent)
                if not ok:
                    return stop("map_timeout_"+detail)
                cmd=ControlCommand(min(cmd.motor_pwm,max(.30,previous_duty/100.)),cmd.steering_rad)
                reason="simulated_map_timeout"
            else:
                return stop("high_speed_front_unknown" if recent>30 else "front_unknown")
        near=[name for name in ("left","right")
              if getattr(sensors,name).fresh(now,.18) and getattr(sensors,name).distance_m<.09]
        if near:
            # Preserve the regular-track near-wall threshold. Experimental
            # simulation-only avoidance (analogous to the existing V8 near
            # response) does not lower the independent .05 raw stop floor.
            if recovery_guard is None or len(near)!=1:
                return stop("near_side_"+near[0])
            direction=-1. if near[0]=="left" else 1.
            angle=direction*max(.10,direction*cmd.steering_rad)
            angle=float(np.clip(angle,-self.max_steer,self.max_steer))
            ok,detail=recovery_guard(angle,max(30.,previous_duty))
            if not ok:
                return stop("near_recovery_"+detail)
            return ControlCommand(min(cmd.motor_pwm,.30),angle),"simulated_near_recovery"
        if not any(getattr(sensors,name).fresh(now,.18) and
                   .09<=getattr(sensors,name).distance_m<=.30 for name in ("left","right")):
            # Only bounded recent map-consistent side evidence can support
            # a missed-ping bridge. The map guard owns the evidence check.
            if recovery_guard is None or any(getattr(sensors,n).status in
                    (RangeStatus.INVALID,RangeStatus.MISSING) for n in ("left","right")):
                return stop("side_unknown")
            ok,detail=recovery_guard(cmd.steering_rad,max(30.,previous_duty))
            if not ok:
                return stop("side_recovery_"+detail)
            return ControlCommand(min(cmd.motor_pwm,.30),cmd.steering_rad),"simulated_side_recovery"
        if not localized:
            # All independent sensor and timing gates have run. A zero
            # command here is recoverable, not a permission to move blind.
            return STOP_REQUEST,"localization_pause"
        return cmd,reason


@dataclass(frozen=True)
class ShadowStep:
    state: str
    reason: str
    proposal: ControlCommand
    guarded: ControlCommand
    physical_pose_verified: bool=False
    actuation_enabled: bool=False


class EntryRacelineShadow:
    """Duck-typed control pipeline for replay or dry inspection only.

    Motion updates use previous *mapped applied* commands supplied by caller.
    Never use a hypothetical command as the actual applied command in replay.
    Filter time is maintained at the most recent control tick; newly received
    samples older than that tick are not reapplied to the current pose.
    """
    def __init__(self,model,reference,p,sp,seed=42,entry_cap=30,straight_cap=30,corner_cap=25,simulation_timeout_guard=None,field_pace=None,field_map_guard=None):
        self.model=model;self.reference=reference
        self.field_pace=field_pace
        self.field_map_guard=field_map_guard
        if field_map_guard is not None and field_pace is None:
            raise ValueError('field map guard requires explicit field pace')
        if field_pace is not None and simulation_timeout_guard is not None:
            raise ValueError('field pace cannot use simulated clearance')
        self.simulation_timeout_guard=simulation_timeout_guard
        if not 30<=straight_cap<=100 or not 25<=corner_cap<=straight_cap:
            raise ValueError("invalid simulation profile")
        self.cap=max(entry_cap,straight_cap)
        self.plan=None if reference is None else reference.plan(straight_cap,corner_cap)
        pace=FastPacePlan(straight_pct=max(30,self.cap),corner_pct=min(60,corner_cap))
        if field_pace is not None:
            pace=field_pace
            if pace.straight_pct!=straight_cap or pace.corner_pct!=corner_cap or entry_cap>straight_cap:
                raise ValueError('field pace profile mismatch')
        self.entry_pace=EntryPace(entry_cap,pace)
        self.straight_cap=straight_cap
        self.corner_cap=corner_cap
        self.p=p
        self.entry=EntrySync(retain_candidate=field_pace is not None)
        self.baseline=AngledSupervisor(AngledController(p),replace(sp))
        self.narrow=AngledSupervisor(NarrowEntryController(p),replace(sp,side_contact_m=NARROW_RAW_MIN))
        self.field_entry_open=False
        self.field_corner_ready=False
        self.advisory_only=False
        self.hybrid_entry_stabilize=False
        self.v3_entry_boost=False  # opt-in by V3 only
        self.entry_recheck_since=None
        self.guard=ProposalSafety(replace(sp),p.vehicle.max_steering_rad,straight_cap,pace)
        self.seed=seed
        self.filter=None
        self.clock=None
        self.last={}
        self.accepted_echo={}
        self.accepted_history={}
        self.last_confident=None
        self.localization_debug={}
        self.recovery_since=None
        self.last_registration=None
        self.registration_count=0
        self.registration_travel=0.
        self.compute_ms=[]
        self.speed_nominal=0.
        self.terminal=None

    def step(self,sensors,now,
             previous_duty=0.,previous_wheel=0.):
        begin=time.perf_counter()
        try:
            return self._step(sensors,now,
                              previous_duty,previous_wheel)
        finally:
            self.compute_ms.append((time.perf_counter()-begin)*1000.)

    def _step(self,sensors,now,previous_duty,previous_wheel):
        def stopped(reason):
            self.terminal=reason
            return ShadowStep("STOP",reason,STOP_REQUEST,STOP_REQUEST)
        if self.terminal:
            return stopped(self.terminal)
        if not math.isfinite(previous_wheel) or abs(previous_wheel)>.42:
            return stopped("invalid_mapped_wheel")
        if not math.isfinite(previous_duty) or not 0<=previous_duty<=self.cap:
            return stopped("mapped_duty_outside_profile")
        old=self.clock
        if not math.isfinite(now) or (old is not None and not 0<now-old<=.15):
            return stopped("clock_or_loop_gap")
        self.clock=now
        state=self.entry.feed(sensors,now)
        if state.state=="FAILED":
            return stopped(state.reason)
        if state.state=="START_READY":
            return ShadowStep(state.state,state.reason,STOP_REQUEST,STOP_REQUEST)
        base=None
        if state.state!="TRACKING":
            try:
                is_narrow=state.state=='ENTRY_PAIR'
                active=self.narrow if is_narrow or self.field_pace is not None else self.baseline
                if self.field_pace is not None and not is_narrow and not self.field_entry_open:
                    # Retain the same supervisor's front history through the
                    # opening. Restore normal clearance and right-wall target.
                    self.field_entry_open=True
                    self.narrow.inner.open_confirmed=True
                    self.narrow.sp.side_contact_m=max(.05,self.baseline.sp.side_contact_m)
                    if not self.hybrid_entry_stabilize:
                        self.narrow.inner._right_reference=self.narrow.inner.c.right_ref_m
                    else:
                        # The entrance right-wall distance is not the full
                        # width track reference until the pair returns.
                        self.narrow.inner._pd_mode=None
                if self.field_pace is not None and state.anchor_candidate and not self.field_corner_ready:
                    # Keep the independent supervisor and its real sensor
                    # history. Replace only the straight-only inner policy.
                    calibration=replace(AngledCalibration(),early_turn_enabled=True,
                                        early_turn_v2_enabled=True,
                                        first_left_only=self.hybrid_entry_stabilize)
                    previous=active.inner
                    corner=AngledController(self.p,calibration=calibration)
                    corner._last_now=previous._last_now
                    corner._steer=previous._steer
                    corner._last_front_ok=self.entry_pace.last_front
                    corner._front_stamp=self.entry_pace.front_stamp
                    corner._front_timeouts=self.entry_pace.front_timeouts
                    active.inner=corner
                    self.field_corner_ready=True
                base=active.step(sensors,TrackState(now),now)
            except SupervisorStop as exc:
                return stopped("entry_supervisor:"+exc.reason)
            if active.debug.turn_dir and not self.field_corner_ready:
                return stopped("unexpected_entry_turn_before_registration")
            if self.field_pace is not None and sensors.front.status in (RangeStatus.INVALID,RangeStatus.MISSING):
                base=STOP_REQUEST
            if self.hybrid_entry_stabilize and not self.field_corner_ready:
                # Stop for one ambiguous wide pair; never continue on a
                # fabricated wall. Only real far front and no raw contact
                # qualify for bounded stationary re-acquisition.
                raw=[sensors.left,sensors.right]
                unknown=(active.debug.b_mode=='ENTRY_NARROW_UNKNOWN' and base.motor_pwm<=0
                         and not active.debug.latched and not active.debug.stop_reason
                         and sensors.front.fresh(now,.18) and sensors.front.distance_m>.55
                         and all(q.fresh(now,.18) and q.distance_m>.30 for q in raw))
                if unknown:
                    if self.entry_recheck_since is None:self.entry_recheck_since=now
                    self.entry_pace.observe_front(sensors.front,now)
                    self.entry_pace.history=[(t,d) for t,d in self.entry_pace.history if now-t<=.50]+[(now,previous_duty)]
                    self.entry_pace.last=now
                    if now-self.entry_recheck_since<=.45:
                        return ShadowStep(state.state,'entry_stationary_recheck',STOP_REQUEST,STOP_REQUEST)
                    return stopped('entry_wall_recheck_expired')
                if self.entry_recheck_since is not None:
                    if base.motor_pwm<=0:
                        return stopped('entry_wall_recheck_failed')
                    self.entry_recheck_since=None
                base=ControlCommand(min(.30,base.motor_pwm),base.steering_rad)
            base=self.entry_pace.command(base,sensors,now,previous_duty,state.anchor_candidate,
                                         narrow=is_narrow,allow_timeout=self.field_pace is not None and not self.field_corner_ready,
                                         allow_boost=(not self.field_corner_ready and (not self.hybrid_entry_stabilize or self.v3_entry_boost)) or (
                                             self.field_corner_ready and active.debug.b_mode=='ANGLED_PAIR' and not active.debug.turn_dir
                                             and not active.debug.near_wall and not active.inner._lead_active))
            if self.entry_pace.stop_reason:
                reason=self.entry_pace.stop_reason
                if reason=="entry_baseline_stop_at_speed":
                    # Expose the original stop source rather than just the
                    # downstream latch, so field logs identify the failure.
                    source=active.debug.stop_reason or active.debug.b_mode
                    if self.field_pace is not None and sensors.front.status in (RangeStatus.INVALID,RangeStatus.MISSING):
                        source="front_fault"
                    if source:
                        reason+=":"+source
                return stopped(reason)
            # Segment-only trials reuse the existing physical entrance
            # gate and never allocate a particle filter or raceline.
            if self.reference is None:
                return ShadowStep(state.state,state.reason,base,base)
            early_pair=(self.field_pace is not None and state.state=='ENTRY_OPEN'
                        and state.pair_count>=1)
            retaining=(self.field_pace is not None and self.filter is not None
                       and state.state=='ENTRY_OPEN')
            if not (state.anchor_candidate or early_pair or retaining):
                self.filter=None
                self.registration_count=0
                self.registration_travel=0.
                self.accepted_echo={}
                self.accepted_history={}
                return ShadowStep(state.state,state.reason,base,base)
            if base.motor_pwm<=0:
                if self.field_pace is not None and sensors.front.status==RangeStatus.TIMEOUT:
                    return ShadowStep(state.state,"waiting_for_entry_front_confirmation",base,base)
                return stopped("baseline_stop_at_sync")
            if self.filter is None:
                prior,reason=straight_prior(self.model,sensors,now,allow_front_timeout=(self.field_pace is not None and self.entry_pace.front_timeouts>=2))
                if prior is None:
                    return ShadowStep(state.state,reason,base,base)
                states,w=prior
                pf=RollingFilter(self.model,self.reference,self.seed)
                pf.p=states[pf.rng.choice(len(states),size=pf.n,p=w)].copy()
                pf.p[:,3]=pf.rng.uniform(.70,1.30,pf.n)
                pf.w.fill(1/pf.n)
                self.filter=pf
                self.last={n:getattr(sensors,n).captured_at_s for n in NAMES}
                self.accepted_echo={}
                self.accepted_history={}
                self.registration_travel=0.
                self.registration_count=0
                self.speed_nominal=speed(previous_duty)
                return ShadowStep(state.state,"provisional_pose_initialized",base,base)
        dt=now-old
        if self.field_pace is not None:
            self.entry_pace.observe_front(sensors.front,now)
        target=speed(previous_duty)
        v0=self.speed_nominal
        v1=v0+max(-3*dt,min(2*dt,target-v0))
        def advance_to(start,end):
            if end>start:
                alpha=((start+end)/2-old)/dt
                self.filter.step(v0+(v1-v0)*alpha,previous_wheel,dt=end-start)
        cursor=old
        updates=[]
        for j,name in enumerate(NAMES):
            s=getattr(sensors,name)
            if s.captured_at_s>self.last.get(name,-math.inf):
                self.last[name]=s.captured_at_s
                # A missed echo does not erase an earlier accepted sample.
                # Retain its original timestamp; INVALID/MISSING is different.
                if s.status in (RangeStatus.INVALID,RangeStatus.MISSING):
                    self.accepted_echo.pop(j,None)
                    self.accepted_history.pop(j,None)
                if old<=s.captured_at_s<=now:
                    updates.append((s.captured_at_s,j,s))
        for stamp,j,s in sorted(updates,key=lambda x:(x[0],x[1])):
            advance_to(cursor,stamp);cursor=stamp
            before=self.filter.stats["accepted"]
            if self.field_pace is not None and s.status==RangeStatus.TIMEOUT:
                self.filter.observe_timeout(j)
            else:
                transition=False
                if self.field_pace is not None and (state.state=="TRACKING" or self.field_corner_ready) and not self.filter.lost:
                    # A bounded sample of the posterior determines whether
                    # a common curve is imminent; no fixed corner reset.
                    cdf=np.cumsum(self.filter.w);cdf[-1]=1.
                    ids=np.searchsorted(cdf,(np.arange(16)+.5)/16)
                    transition=bool(upcoming_turn_consensus(self.model,self.filter.p[ids]))
                self.filter.observe(j,s.distance_m if s.status==RangeStatus.OK else None,transition=transition)
            if self.filter.stats["accepted"]>before:
                self.accepted_echo[j]=stamp
                self.accepted_history[j]=stamp
            elif s.status==RangeStatus.OK:
                # A contradictory genuine echo is not just a dropout.
                self.accepted_echo.pop(j,None)
        advance_to(cursor,now)
        self.speed_nominal=v1
        report=self.filter.report([])
        if report is None:
            return stopped("localization_lost")
        mean,spread,xy,yaw=report
        recent=sum(0<=now-t<=.20 for t in self.accepted_echo.values())
        localized=(recent>=2 and spread[0]<=.16 and spread[1]<=.045 and spread[2]<=.20)
        if localized:
            self.last_confident=now
        self.localization_debug=dict(recent=recent,accepted_ages={NAMES[j]:now-t for j,t in self.accepted_echo.items()},
             history_ages={NAMES[j]:now-t for j,t in self.accepted_history.items()},
             filter_stats=dict(self.filter.stats),localized=bool(localized),
             confident_age=None if self.last_confident is None else now-self.last_confident,
             entry_corner_ready=self.field_corner_ready,
             entry_control_mode=None if base is None else active.debug.b_mode)
        if state.state!="TRACKING":
            self.registration_travel+=(v0+v1)*dt/2
            self.registration_count=self.registration_count+1 if localized else 0
            # Require movement and consecutive confident filter reports,
            # not multiple independent resets from static snapshots.
            if not (state.anchor_candidate and self.registration_travel>=.06 and self.registration_count>=3
                    and spread[0]<=.13 and spread[2]<=.16):
                return ShadowStep(state.state,"provisional_pose_updating",base,base)
            if not self.entry.accept_registration(True):
                return stopped("registration_state_invalid")
            self.guard.history=list(self.entry_pace.history)
            self.guard.last_front=self.entry_pace.last_front
            return ShadowStep("TRACKING","moving_registration_candidate",base,base)
        # After hybrid handoff, skip expensive map-only motion recovery.
        # Still run the cheap raw-sensor gate each tick, with its original
        # timestamp, fault and recent-duty history. Only advisory-specific
        # soft vetoes are cleared; physical hard vetoes remain terminal.
        def advisory_result(cmd,usable):
            guarded,reason=self.guard.check(sensors,now,cmd,usable,previous_duty,pause_uncertain=True)
            soft=(reason in ('localization_pause','front_unknown','high_speed_front_unknown',
                            'side_unknown','near_side_left','near_side_right'))
            if soft:
                self.guard.latched=''
                return ShadowStep('TRACKING','advisory_'+reason,cmd,STOP_REQUEST)
            if guarded.motor_pwm<=0 and not usable and not self.guard.latched:
                return ShadowStep('TRACKING','advisory_unavailable',cmd,STOP_REQUEST)
            if self.guard.latched:
                return stopped(reason)
            return ShadowStep('TRACKING','map_advisory' if reason=='shadow_guard_pass' else reason,cmd,guarded)
        if self.advisory_only:
            raw_front=sensors.front
            self.localization_debug['advisory_only']=True
            if localized:
                planned=posterior_speed_cap(self.model,self.reference,self.filter,self.plan,v1)
                self.localization_debug['map_speed_cap_pct']=float(max(25.,min(self.straight_cap,duty_for_speed(planned))))
            if not localized or not (raw_front.fresh(now,.18) and raw_front.distance_m<=1.):
                return advisory_result(STOP_REQUEST,False)
        angle,v=self.reference.command(xy,yaw,mean[0],v1,self.plan)
        degraded=False
        field_degraded=False
        if not localized and self.field_pace is not None:
            fallback,why=field_degraded_command(self.model,self.reference,self.filter,self.plan,
                now,sensors,self.accepted_history,self.last_confident,previous_duty,previous_wheel,
                v1,self.field_pace,self.field_map_guard,self.guard.last_front)
            self.localization_debug['degraded_reason']=why
            if fallback is not None:
                angle,v=fallback
                localized=True
                field_degraded=True
        if not localized and self.simulation_timeout_guard is not None:
            # In simulation only, retain slow control if the posterior's
            # steering commands agree and its braking footprint is clear.
            side_count=sum(j in self.accepted_echo and 0<=now-self.accepted_echo[j]<=.24 for j in (0,2))
            if side_count and spread[0]<=.35 and spread[1]<=.055 and spread[2]<=.28:
                c=np.cumsum(self.filter.w); c[-1]=1.
                ids=np.searchsorted(c,(np.arange(16)+.5)/16)
                states=self.filter.p[ids]
                positions,headings=self.model.pose(states)
                proposals=np.asarray([self.reference.command(pos,h,q[0],v1,self.plan)
                                      for pos,h,q in zip(positions,headings,states)])
                agree=np.quantile(abs(proposals[:,0]-angle),.9)<=.16
                straight=straight_consensus(self.model,self.filter)
                if straight is not None and spread[1]<=.025 and spread[2]<=.12:
                    angle=straight
                    agree=True
                if agree:
                    localized=True
                    degraded=True
                    v=min(v,.317,float(np.quantile(proposals[:,1],.1)))
        if self.advisory_only:
            v=min(v,planned)
        elif self.simulation_timeout_guard is not None or self.field_pace is not None:
            v=min(v,posterior_speed_cap(self.model,self.reference,self.filter,self.plan,v1))
        # Invert the provisional speed interpolation and use measured
        # symmetric steering cap. Motion commands remain proposals.
        duty=max(25.,min(self.straight_cap,duty_for_speed(v),max(30.,previous_duty+150*dt)))
        angle=max(-self.p.vehicle.max_steering_rad,min(self.p.vehicle.max_steering_rad,angle))
        cmd=ControlCommand(duty/100.,angle)
        # Genuine front range can reduce the requested speed before the
        # retained recent-duty envelope is exhausted. Cannot override stop.
        f=sensors.front
        if f.fresh(now,.18) and f.distance_m<=1.:
            while duty>30:
                vmax,stop_m,credit=self.guard.pace.budget(duty)
                if f.distance_m>stop_m+vmax*max(0.,now-f.captured_at_s-credit)+.10:
                    break
                duty=max(30.,duty-5.)
            cmd=ControlCommand(duty/100.,angle)
        if self.field_pace is not None:
            # Additional physical-trial speed caps, never a clearance override.
            # Start slowing before the ordinary nine-centimetre near-side stop.
            sides=[q.distance_m for q in (sensors.left,sensors.right) if q.fresh(now,.18)]
            if sides and min(sides)<.12:
                duty=min(duty,30.+50.*max(0.,min(sides)-.09)/.03)
            if f.status==RangeStatus.TIMEOUT:
                duty=min(duty,50.)
            cmd=ControlCommand(duty/100.,angle)
        bridge=None
        recovery=None
        if self.simulation_timeout_guard is not None:
            side_count=sum(j in self.accepted_echo and 0<=now-self.accepted_echo[j]<=.24 for j in (0,2))
            bridge=lambda recent:self.simulation_timeout_guard.check(
                self.filter,angle,previous_wheel,recent,v1,side_count)
            recovery=lambda goal,recent:self.simulation_timeout_guard.check(
                self.filter,goal,previous_wheel,recent,v1,side_count)
            # Check an extended horizon before the ordinary stop gate has
            # to intervene, even when a genuine front echo exists.
            if duty>30 and localized and side_count:
                ok,_=self.simulation_timeout_guard.check(self.filter,angle,previous_wheel,
                    max(duty,previous_duty),v1,side_count,preview_s=.18)
                if not ok:
                    duty=30.
                    cmd=ControlCommand(duty/100.,angle)
        if degraded:
            ok,detail=bridge(max(30.,previous_duty))
            if not ok:
                return stopped("degraded_"+detail)
        field_bridge=None
        if not self.advisory_only and self.field_map_guard is not None and self.entry_pace.front_timeouts>=2:
            def field_bridge(recent):
                pred=self.model.table.expected(self.filter.p,1)
                compatible=float(self.filter.w[~np.isfinite(pred) | (pred>=.65)].sum())
                side_count=sum(j in self.accepted_echo and 0<=now-self.accepted_echo[j]<=.20 for j in (0,2))
                if compatible<.80 or not side_count:
                    return False,'map_or_side_mismatch'
                return self.field_map_guard.check(self.filter,angle,previous_wheel,recent,v1,side_count)
        if self.advisory_only:
            return advisory_result(cmd,localized)
        if self.field_pace is not None and not localized:
            cmd=STOP_REQUEST
        guarded,reason=self.guard.check(sensors,now,cmd,localized,previous_duty,bridge,recovery,field_bridge,
                                        pause_uncertain=self.field_pace is not None)
        if reason=="localization_pause":
            if self.recovery_since is None:
                self.recovery_since=now
            if now-self.recovery_since>.60:
                return stopped("localization_recovery_expired")
            return ShadowStep("RECOVERY",self.localization_debug.get("degraded_reason",reason),cmd,guarded)
        if localized and guarded.motor_pwm>0:
            self.recovery_since=None
        if field_degraded and guarded.motor_pwm>0 and reason=="shadow_guard_pass":
            reason=self.localization_debug.get("degraded_reason","field_degraded_localization")
        if degraded and guarded.motor_pwm>0 and reason=="shadow_guard_pass":
            reason="simulated_degraded_localization"
        if guarded.motor_pwm<=0:
            self.terminal=reason
        return ShadowStep("TRACKING" if not self.terminal else "STOP",reason,cmd,guarded)
