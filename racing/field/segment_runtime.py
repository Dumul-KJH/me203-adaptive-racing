"""Integrated, non-actuating entry -> local registration -> raceline proposal.

The traffic-light stage must supply green and the external gate state.
No controller is allowed to send its proposal to GPIO here. Initial entry
uses the existing low-speed angled controller/supervisor; the raceline
candidate is independently checked against actual sensor evidence.
"""
from dataclasses import dataclass
import math
import time

import numpy as np
from racing.interfaces import ControlCommand, RangeStatus, STOP_REQUEST, TrackState
from racing.field.segment_entry import EntrySync
from racing.field.angled_race import AngledController, AngledSupervisor
from racing.field.supervisor import SupervisorStop
from racing.simulation.segment_closed_loop import RollingFilter
from racing.simulation.segment_raceline import speed, NAMES


def straight_prior(model,sensors,now):
    """Broad post-C6 straight prior; no guessed entry distance or exact s reset.

    One asynchronous snapshot, evaluated with deliberately broad noise.
    The front observation must carry longitudinal information. This is a
    candidate fit to a nominal map, not a verified physical pose.
    """
    values=[]
    for name in NAMES:
        sample=getattr(sensors,name)
        if not sample.fresh(now,.12) or not .04<sample.distance_m<=1.:
            return None,"missing_or_stale_echo"
        values.append(sample.distance_m)
    l,f,r=values
    if not (.09<=l<=.30 and .09<=r<=.30 and .18<=f<=.80):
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
        err=np.where(np.isfinite(pred),abs(pred-z),np.inf)
        valid&=err<=2.5*sigmas[j]
        score-=.5*(err/sigmas[j])**2
    if not np.any(valid):
        return None,"map_mismatch"
    states=states[valid]; score=score[valid]
    w=np.exp(score-score.max());w/=w.sum()
    mean=w@states; spread=np.sqrt(w@((states-mean)**2))
    if spread[0]>.13 or spread[1]>.045 or spread[2]>.16:
        return None,"pose_ambiguous"
    return (states,w),"candidate"


class ProposalSafety:
    """Independent stop gate. No synthetic front clearance from TIMEOUT.

    Low-speed shadow only: 30% cap and the existing measured 30% front
    stopping budget. No high-speed or physical supervisor certification.
    """
    def __init__(self,params,max_steer):
        self.sp=params
        self.max_steer=max_steer
        self.last_now=None
        self.latched=""
        self.last_front=None
        self.stamps={}
        self.faults=dict.fromkeys(NAMES,0)

    def check(self,sensors,now,cmd,localized):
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
        if not localized:
            return stop("localization_uncertain")
        if not 0<=cmd.motor_pwm<=.30 or abs(cmd.steering_rad)>self.max_steer:
            return stop("command_outside_low_speed_envelope")
        f=sensors.front
        if f.status==RangeStatus.OK and f.fresh(now,.18) and f.distance_m<=1.:
            self.last_front=f
        elif f.status in (RangeStatus.INVALID,RangeStatus.MISSING):
            return stop("front_fault")
        if self.last_front is None or not self.last_front.fresh(now,.18):
            return stop("front_unknown")
        credit=getattr(self.sp,"front_age_credit_s",0.)
        bound=self.last_front.distance_m-self.sp.v_max_mps*max(0.,now-self.last_front.captured_at_s-credit)
        if bound<=self.sp.front_stop_m+.02:
            return stop("front_clearance")
        for name in ("left","right"):
            s=getattr(sensors,name)
            if s.fresh(now,.18) and s.distance_m<.09:
                return stop("near_side_"+name)
        if not any(getattr(sensors,name).fresh(now,.18) and
                   .09<=getattr(sensors,name).distance_m<=.30 for name in ("left","right")):
            return stop("side_unknown")
        return cmd,"shadow_guard_pass"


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
    def __init__(self,model,reference,p,sp,seed=42):
        self.model=model;self.reference=reference
        self.plan=reference.plan(30,25)
        self.p=p
        self.entry=EntrySync()
        self.baseline=AngledSupervisor(AngledController(p),sp)
        self.guard=ProposalSafety(sp,p.vehicle.max_steering_rad)
        self.seed=seed
        self.filter=None
        self.clock=None
        self.last={}
        self.accepted_echo={}
        self.last_registration=None
        self.registration_count=0
        self.compute_ms=[]
        self.speed_nominal=0.
        self.terminal=None

    def step(self,sensors,now,green=False,gate_open=False,gate_closed=False,
             previous_duty=0.,previous_wheel=0.):
        begin=time.perf_counter()
        try:
            return self._step(sensors,now,green,gate_open,gate_closed,
                              previous_duty,previous_wheel)
        finally:
            self.compute_ms.append((time.perf_counter()-begin)*1000.)

    def _step(self,sensors,now,green,gate_open,gate_closed,previous_duty,previous_wheel):
        def stopped(reason):
            self.terminal=reason
            return ShadowStep("STOP",reason,STOP_REQUEST,STOP_REQUEST)
        if self.terminal:
            return stopped(self.terminal)
        if not math.isfinite(previous_wheel) or abs(previous_wheel)>.42:
            return stopped("invalid_mapped_wheel")
        if not math.isfinite(previous_duty) or not 0<=previous_duty<=30.:
            return stopped("mapped_duty_outside_low_speed")
        old=self.clock
        if not math.isfinite(now) or (old is not None and not 0<now-old<=.15):
            return stopped("clock_or_loop_gap")
        self.clock=now
        state=self.entry.feed(sensors,now,green,gate_open)
        if state.state=="FAILED":
            return stopped(state.reason)
        if state.state=="WAIT_GREEN":
            return ShadowStep(state.state,state.reason,STOP_REQUEST,STOP_REQUEST)
        if self.filter is None:
            try:
                base=self.baseline.step(sensors,TrackState(now),now)
            except SupervisorStop as exc:
                return stopped("entry_supervisor:"+exc.reason)
            # An ambiguous early turn must not be mistaken for C1 or the gate.
            if self.baseline.debug.turn_dir and not state.anchor_candidate:
                return stopped("unexpected_entry_turn")
            # Entry uses the existing supervisor, never a raceline override.
            if state.anchor_candidate and gate_closed:
                stamps=tuple(getattr(sensors,n).captured_at_s for n in NAMES)
                if self.last_registration is None or all(a>b for a,b in zip(stamps,self.last_registration)):
                    self.last_registration=stamps
                    prior,reason=straight_prior(self.model,sensors,now)
                    self.registration_count=self.registration_count+1 if prior is not None else 0
                    if prior is not None and self.registration_count>=2:
                        states,w=prior
                        pf=RollingFilter(self.model,self.reference,self.seed)
                        pf.p=states[pf.rng.choice(len(states),size=pf.n,p=w)].copy()
                        pf.p[:,3]=pf.rng.uniform(.70,1.30,pf.n)
                        pf.w.fill(1/pf.n)
                        if self.entry.accept_registration(True,gate_closed):
                            self.filter=pf
                            self.last=dict(zip(NAMES,stamps))
                            self.accepted_echo=dict(zip(range(3),stamps))
                            self.speed_nominal=speed(previous_duty)
                            # Stop on the handoff tick if baseline stopped.
                            if base.motor_pwm<=0:
                                return stopped("baseline_stop_at_handoff")
                            return ShadowStep("TRACKING","registration_candidate",base,base)
                return ShadowStep("SYNC_CANDIDATE","waiting_for_consistent_pose",base,base)
            self.registration_count=0
            return ShadowStep(state.state,state.reason,base,base)
        if not gate_closed:
            return stopped("closed_map_confirmation_lost")
        dt=now-old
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
                self.accepted_echo.pop(j,None)
                if old<=s.captured_at_s<=now:
                    updates.append((s.captured_at_s,j,s))
        for stamp,j,s in sorted(updates,key=lambda x:(x[0],x[1])):
            advance_to(cursor,stamp);cursor=stamp
            before=self.filter.stats["accepted"]
            self.filter.observe(j,s.distance_m if s.status==RangeStatus.OK else None)
            if self.filter.stats["accepted"]>before:
                self.accepted_echo[j]=stamp
        advance_to(cursor,now)
        self.speed_nominal=v1
        report=self.filter.report([])
        if report is None:
            return stopped("localization_lost")
        mean,spread,xy,yaw=report
        recent=sum(0<=now-t<=.20 for t in self.accepted_echo.values())
        localized=(recent>=2 and spread[0]<=.16 and spread[1]<=.045 and spread[2]<=.20)
        angle,v=self.reference.command(xy,yaw,mean[0],v1,self.plan)
        # Invert the provisional low-speed interpolation and use measured
        # symmetric steering cap. Motion commands remain proposals.
        duty=max(25.,min(30.,25.+5.*(v-.2387)/(.317-.2387)))
        angle=max(-self.p.vehicle.max_steering_rad,min(self.p.vehicle.max_steering_rad,angle))
        cmd=ControlCommand(duty/100.,angle)
        guarded,reason=self.guard.check(sensors,now,cmd,localized)
        if guarded.motor_pwm<=0:
            self.terminal=reason
        return ShadowStep("TRACKING" if not self.terminal else "STOP",reason,cmd,guarded)
