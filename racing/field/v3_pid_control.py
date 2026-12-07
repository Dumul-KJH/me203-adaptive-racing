"""Event-driven course memory + PID. No pose, map matching or particle filter.
Nominal target is the configured cap; raw safety and recent-duty budget are independent.
"""
from dataclasses import dataclass, replace
import math
from racing.interfaces import ControlCommand, TrackState, RangeStatus
from racing.field.angled_race import clamp
from racing.field.segment_hybrid_trial import FieldController
from racing.field.segment_runtime import EntryRacelineShadow, EntryPace
from racing.field.segment_hybrid import HybridControl, returned_pair
from racing.field.v2_control import V2Safety, Nominal
from racing.field.supervisor import SupervisorStop

DIRECTIONS=(1,1,1,1,-1,1)
FRONT_TERMINAL_CAP_M=.15
STRAIGHT_FRONT_TERMINAL_CAP_M=.09
SIDE_AVOID_M=.06
SIDE_TERMINAL_M=.03
WALL_UNCERTAIN_CAP_PCT=80.
SIDE_AVOID_CAP_PCT=70.
APPROACH_CAP_PCT=80.
C5_CAP_PCT=45.
APPROACH_HOLD_S=.70
APPROACH_MAX_UNCERTAIN_S=1.20
APPROACH_LOST_CAP_PCT=45.


def race_front_terminal_m(pace,duty,*,straight=False):
    """Scale the entire normal-race stop curve against its 100% budget."""
    cap=STRAIGHT_FRONT_TERMINAL_CAP_M if straight else FRONT_TERMINAL_CAP_M
    return cap*(pace.budget(max(30.,duty))[1]/pace.budget(100.)[1])


class PIDFrontSafety(V2Safety):
    """Experimental race-only proportional terminal threshold, not a braking bound.

    Keep full velocity/age correction and conservative predictive pacing.
    Neither a 9 cm straight nor a 15 cm bend threshold guarantees stopping.
    """
    straight_phase=False

    def _pace_budget(self,duty):
        super()._pace_budget(duty)
        self.sp.front_stop_m=race_front_terminal_m(self.pace,duty,straight=self.straight_phase)

@dataclass(frozen=True)
class PIDTune:
    kp: float=2.
    ki: float=0.
    kd: float=.15
    turn_frac: float=.80
    exit_frac: float=.40
    turn_lead: float=.15
    steer_rate: float=6.
    outer_ref: float=.18
    accel: float=125.
    front_margin: float=.06
    corner_overrides: dict=None

    def __post_init__(self):
        bounds=dict(kp=(0,6),ki=(0,2),kd=(0,.6),turn_frac=(.3,1),exit_frac=(0,1),turn_lead=(0,.35),steer_rate=(1,6),outer_ref=(.135,.23),accel=(25,150),front_margin=(.04,.20))
        for k,(a,b) in bounds.items():
            v=getattr(self,k)
            if not isinstance(v,(int,float)) or not math.isfinite(v) or not a<=v<=b:raise ValueError('invalid PID tuning '+k)
        if self.exit_frac>self.turn_frac:raise ValueError('exit_frac must not exceed turn_frac')
        overrides=self.corner_overrides or {}
        if not isinstance(overrides,dict):raise ValueError('corner_overrides must be an object')
        for k,v in overrides.items():
            if k not in ('C1','C2','C3','C4','C5','C6') or not isinstance(v,dict) or not set(v)<=set(('turn_frac','exit_frac','outer_ref','turn_lead')):raise ValueError('invalid corner override')
            replace(self,corner_overrides=None,**v)

    def at(self,index,direction):
        # Memory is a tuning hint only; an inconsistent observed direction uses common values.
        overrides=(self.corner_overrides or {}).get('C'+str(index+1),{}) if DIRECTIONS[index]==direction else {}
        return replace(self,corner_overrides=None,**overrides) if overrides else self

class Feedback:
    def __init__(self):self.reset()
    def reset(self):self.key=None;self.stamps=None;self.error=0.;self.d=0.;self.i=0.;self.at=None
    def step(self,key,error,stamps,tune,limit):
        if self.key!=key:self.reset();self.key=key
        if self.stamps is None or all(a>b for a,b in zip(stamps,self.stamps)):
            at=max(stamps);dt=0 if self.at is None else at-self.at
            if 0<dt<=.25:
                slope=clamp((error-self.error)/dt,-1.5,1.5)
                self.d+=dt/(.10+dt)*(slope-self.d)
                candidate=clamp(self.i+error*dt,-.12,.12)
                if abs(tune.kp*error+tune.kd*self.d+tune.ki*candidate)<=limit:self.i=candidate
            else:self.d=0.;self.i=0.
            self.error=error;self.stamps=stamps;self.at=at
        return clamp(tune.kp*self.error+tune.ki*self.i+tune.kd*self.d,-limit,limit)

class V3EntryPace(EntryPace):
    """Opt-in launch target 80 or 100; preserve stop gates and real-echo reserve.

    Remove the legacy blanket narrow/open launch ceilings only when the
    measured corridor is coherent. No boost from a timeout or base stop.
    """
    def __init__(self,pace,cap=100):
        super().__init__(80,pace)
        if cap not in (80,100) or cap>pace.straight_pct:
            raise ValueError('verified launch requires entry 80 or 100, not above straight cap')
        self.cap=cap
        self.reason='initial'

    def command(self,base,sensors,now,previous_duty,uncertain,narrow=False,allow_timeout=False,allow_boost=True):
        dt=.032 if self.last is None else now-self.last
        # Reuse the original recent-duty stop check; do not treat a miss as clearance.
        guarded=super().command(base,sensors,now,previous_duty,uncertain,narrow=narrow,allow_timeout=False,allow_boost=False)
        self.reason='baseline_or_no_boost'
        if guarded.motor_pwm<=0 or not allow_boost or not 0<dt<=.15:
            return guarded
        l,f,r=sensors.left,sensors.front,sensors.right
        if not (f.fresh(now,.12) and f.distance_m<=1. and abs(guarded.steering_rad)<=.12):
            self.reason='front_or_steering_unverified';return guarded
        paired=(all(s.fresh(now,.12) and .06<=s.distance_m<=.30 for s in (l,r))
                and abs(l.captured_at_s-r.captured_at_s)<=.10)
        # In the open section require a real right wall; left opening alone
        # is never evidence of front clearance or a reason to accelerate.
        open_right=(not narrow and r.fresh(now,.12) and .105<=r.distance_m<=.30
                    and 0<=now-l.captured_at_s<=.18
                    and (l.status==RangeStatus.TIMEOUT or (l.fresh(now,.18) and .30<l.distance_m<=1.)))
        if not (paired or open_right):
            self.reason='side_geometry_unverified';return guarded
        maximum=int(min(self.cap,self.pace.corner_pct)) if uncertain or f.distance_m<.70 else self.cap
        recent=max(30.,previous_duty,*[d for _,d in self.history])
        target=100*guarded.motor_pwm
        for candidate in range(maximum,30,-5):
            vmax,stop,credit=self.pace.budget(max(recent,candidate))
            if f.distance_m>stop+vmax*max(0.,now-f.captured_at_s-credit)+.30:
                target=max(target,float(candidate));break
        target=min(target,max(100*guarded.motor_pwm,previous_duty+150*dt))
        self.reason='verified_launch' if target>100*guarded.motor_pwm else 'approach_reserve'
        return ControlCommand(target/100.,guarded.steering_rad)


class CoursePID:
    def __init__(self,p,sp,pace,entry_cap,tune=None):
        self.p=p;self.pace=pace;self.tune=tune or PIDTune();self.limit=p.vehicle.max_steering_rad
        self.field=FieldController(p,replace(sp),pace)
        self.shadow=EntryRacelineShadow(None,None,p,replace(sp),entry_cap=min(80,entry_cap),straight_cap=pace.straight_pct,corner_cap=pace.corner_pct,field_pace=pace)
        if entry_cap in (80,100):
            self.shadow.entry_pace=V3EntryPace(pace,entry_cap)
            self.shadow.v3_entry_boost=True
        self.entry=HybridControl(self.field,self.shadow,pace,self.limit,segment_only=True)
        self.detector=self.field.normal.inner
        self.guard=PIDFrontSafety(Nominal(p),replace(sp,side_contact_m=SIDE_TERMINAL_M),pace)
        self.pid=Feedback();self.last=None;self.stamps={};self.history=[];self.corner=0;self.turn=0;self.turn_start=None;self.open_seen=False;self.last_front=None;self.front_slope=0.;self.side_samples={};self.side_slopes={};self.c5_pair_at=None;self.c5_open_at=None;self.approach_dir=0;self.approach_at=None;self.approach_pairs=[];self.debug={}

    def _front_cap(self,f,now,target):
        # A fresh TIMEOUT does not by itself impose a 30% ceiling. Use the
        # previous genuine, still-fresh return with its original timestamp;
        # never manufacture a clear range or renew the sample age.
        self.front_limiter_reason='clear'
        if f.fresh(now,.18):
            if self.last_front is None or f.captured_at_s>self.last_front.captured_at_s:
                old=self.last_front;dt=0 if old is None else f.captured_at_s-old.captured_at_s
                self.front_slope=clamp((f.distance_m-old.distance_m)/dt,-2.,0.) if .04<=dt<=.18 else 0.
                self.last_front=f
        elif (f.status==RangeStatus.TIMEOUT and 0<=now-f.captured_at_s<=.18
                and self.last_front is not None and self.last_front.fresh(now,.18)):
            f=self.last_front
            self.front_limiter_reason='timeout_last_real'
        else:
            self.front_limiter_reason='front_unverified'
            return min(target,30.)
        projected=f.distance_m+self.front_slope*.12
        for duty in [target,*range(int(target)//5*5,24,-5)]:
            vmax,stop,credit=self.pace.budget(max(30.,duty))
            if projected>stop+vmax*max(0.,now-f.captured_at_s-credit)+self.tune.front_margin:
                if duty<target:self.front_limiter_reason='predictive_budget'
                return min(target,float(duty))
        self.front_limiter_reason='predictive_budget'
        return min(target,25.)

    def step(self,z,now,previous_duty=0.,previous_wheel=0.):
        dt=.032 if self.last is None else now-self.last
        if not math.isfinite(now) or not 0<dt<=.15:raise SupervisorStop('V3_LOOP_GAP')
        if not 0<=previous_duty<=self.pace.straight_pct or not math.isfinite(previous_wheel):raise SupervisorStop('V3_APPLIED_INVALID')
        self.last=now
        for n in ('left','front','right'):
            s=getattr(z,n)
            if s.captured_at_s>now or s.captured_at_s<self.stamps.get(n,-math.inf):raise SupervisorStop('V3_ECHO_CLOCK')
            self.stamps[n]=s.captured_at_s
        self.history=[(t,d) for t,d in self.history if now-t<=self.pace.history_s]+[(now,previous_duty)]
        self.guard._pace_recent_pct=max(30.,previous_duty)
        self.guard._observe(z)
        if not self.entry.normal_started:
            cmd,state,reason,_=self.entry.step(z,now,previous_duty,previous_wheel)
            self.debug=dict(state=state,reason=reason,corner_hint=1,target_pwm=cmd.motor_pwm*100,entry_pwm_reason=getattr(self.shadow.entry_pace,"reason","legacy_entry"))
            return cmd
        l,f,r=z.left,z.front,z.right;c=self.detector.c
        for n in ('left','front','right'):
            if now-getattr(z,n).captured_at_s>self.guard.sp.stale_s:raise SupervisorStop('V3_STALE_'+n.upper())
        # Reuse the established sonar event detector, NOT its 25-30% nominal pace.
        # Detach the normal-race detector from the shared entrance parameters.
        # Its low-duty raw floor must not silently override the scaled guard.
        if self.detector.p is self.p:
            self.detector.p=replace(self.p,speed=replace(self.p.speed,front_stop_m=race_front_terminal_m(self.pace,30.)))
            self.detector.c=replace(self.detector.c,near_m=SIDE_AVOID_M,contact_m=SIDE_TERMINAL_M,corner_outer_contact_m=SIDE_TERMINAL_M)
        self.detector._steer=previous_wheel
        self.detector._segment_recent_duty=max(30.,previous_duty,*[d for _,d in self.history])
        base=self.detector.step(z,TrackState(now),now);d=self.detector.debug
        active=self.detector._turn_dir
        paired=returned_pair(z,now)
        near=bool(d.near_wall) or any(a.fresh(now,.18) and a.distance_m<SIDE_AVOID_M for a in (l,r))
        if active and active!=self.turn:
            if active==-1:self.corner=4
            elif self.turn==-1:self.corner=5
            self.turn=active;self.turn_start=now;self.open_seen=False;self.pid.reset()
        if active and d.opening_side==active:self.open_seen=True
        if self.turn and not active and paired and not near and base.motor_pwm>0:
            if self.open_seen and self.turn_start is not None and now-self.turn_start>=.25:
                self.corner=5 if self.turn==-1 else (self.corner+1)%6
            self.turn=0;self.open_seen=False;self.pid.reset()
        lead=self.detector._lead_active
        # Project a genuine widening inner ray over the configured lead horizon.
        # A memory hint alone never starts a turn. Both real side echoes and a
        # real front approach must support the preview; actual turn latch stays
        # with the existing sonar event detector.
        for name,sample in (('left',l),('right',r)):
            old=self.side_samples.get(name)
            if old is None or sample.captured_at_s>old.captured_at_s:
                delta=0. if old is None else sample.captured_at_s-old.captured_at_s
                self.side_slopes[name]=((sample.distance_m-old.distance_m)/delta
                    if old is not None and old.fresh(now,.28) and sample.fresh(now,.18) and .04<=delta<=.18 else 0.)
                self.side_samples[name]=sample
        preview=False
        if not active and not lead and paired and not near and f.fresh(now,.12) and .45<f.distance_m<.90:
            direction=DIRECTIONS[self.corner];name='left' if direction==1 else 'right'
            inner,outer=(l,r) if direction==1 else (r,l);t=self.tune.at(self.corner,direction)
            slope=self.side_slopes.get(name,0.)
            if (t.turn_lead>0 and .20<=inner.distance_m<=.30 and .12<=outer.distance_m<=.25
                    and slope>.15 and inner.distance_m+min(slope,1.5)*t.turn_lead>=.30):
                lead=direction;preview=True
        # C5 follows C4 immediately: a real right-side opening after a paired
        # corridor is a pre-turn cue even when front is far or the inner ray
        # subsequently times out. Memory alone cannot enable steering.
        c5_preview=False
        if self.corner!=4 or active or self.turn:
            self.c5_pair_at=self.c5_open_at=None
        else:
            if paired:
                self.c5_pair_at=now;self.c5_open_at=None
            if (r.fresh(now,.18) and .35<r.distance_m<=1.
                    and self.c5_pair_at is not None and now-self.c5_pair_at<=.35):
                self.c5_open_at=r.captured_at_s
            if r.fresh(now,.18) and r.distance_m<=.35:self.c5_open_at=None
            opening=(self.c5_open_at is not None and 0<=now-self.c5_open_at<=.30
                     and (r.fresh(now,.18) and r.distance_m>.35 or
                          r.status==RangeStatus.TIMEOUT and 0<=now-r.captured_at_s<=.18))
            if (opening and not near and lead in (0,-1) and l.fresh(now,.18)
                    and .09<=l.distance_m<=.30 and f.fresh(now,.18) and f.distance_m>.45):
                lead=-1;preview=True;c5_preview=True
        # A real pre-turn cue changes the speed state immediately. A missed
        # return must not authorize acceleration back to straight speed.
        # Only hold directional steering with current supporting side evidence;
        # near-wall avoidance and a real detector turn always take precedence.
        approach_hold=False
        if active:
            self.approach_dir=0;self.approach_at=None;self.approach_pairs=[]
        elif lead:
            self.approach_dir=lead;self.approach_at=now;self.approach_pairs=[]
        elif self.approach_dir:
            age=now-self.approach_at
            balanced_pair=(paired and f.fresh(now,.12) and f.distance_m>.70
                           and abs(l.distance_m-r.distance_m-c.left_ref_m+c.right_ref_m)<=.035
                           and all(abs(self.side_slopes.get(n,0.))<=.35 for n in ('left','right')))
            if balanced_pair:
                stamps=(l.captured_at_s,r.captured_at_s)
                if not self.approach_pairs or all(a>b for a,b in zip(stamps,self.approach_pairs[-1][1])):
                    self.approach_pairs.append((now,stamps))
                self.approach_pairs=[v for v in self.approach_pairs if now-v[0]<=.40]
            else:self.approach_pairs=[]
            if age>=APPROACH_HOLD_S and len(self.approach_pairs)>=3:
                self.approach_dir=0;self.approach_at=None;self.approach_pairs=[]
            elif age>=APPROACH_MAX_UNCERTAIN_S:
                raise SupervisorStop('V3_APPROACH_UNRESOLVED')
            else:approach_hold=True
        phase='STRAIGHT';angle=base.steering_rad;target=float(self.pace.straight_pct);ff=feedback=0.;error=None
        if base.motor_pwm<=0:
            phase='DETECTOR_STOP';target=0.;self.pid.reset()
            if d.mode in ('ANGLED_FRONT_STOP','ANGLED_SIDE_STOP','ANGLED_BOTH_NEAR','ANGLED_TURN_EVIDENCE_LOST','ANGLED_TURN_UNRESOLVED'):raise SupervisorStop(d.mode)
        elif near:
            phase='NEAR';target=min(target,SIDE_AVOID_CAP_PCT,float(self.pace.corner_pct) if active or lead else target);self.pid.reset()
        elif active:
            t=self.tune.at(self.corner,active);outer=r if active==1 else l;inner=l if active==1 else r
            phase='ARC';target=float(self.pace.corner_pct)
            frac=t.turn_frac
            # Exit shaping only on genuine returning inner wall or clear/receded arc evidence.
            if (inner.fresh(now,.12) and .09<=inner.distance_m<=.30 and outer.fresh(now,.12) and .12<=outer.distance_m<=.30 and f.fresh(now,.12) and f.distance_m>.55 and self.open_seen):
                frac=t.exit_frac;phase='EXIT'
            ff=active*frac*self.limit
            if outer.fresh(now,.18) and SIDE_AVOID_M<=outer.distance_m<=.30:
                error=active*(t.outer_ref-outer.distance_m)
                feedback=self.pid.step(('arc',active),error,(outer.captured_at_s,),t,.12)
                angle=active*clamp(active*(ff+feedback),0.,self.limit)
            else:
                # Both wide or unavailable outer: bounded detector steering at low duty.
                angle=base.steering_rad;target=min(target,WALL_UNCERTAIN_CAP_PCT);self.pid.reset();phase='ARC_UNCERTAIN'
        elif lead or (paired and f.fresh(now,.12) and f.distance_m<.70):
            phase='APPROACH';target=min(float(self.pace.corner_pct),APPROACH_CAP_PCT)
            direction=lead or DIRECTIONS[self.corner]
            t=self.tune.at(self.corner,direction)
            # Memory only biases a sensor-supported preview or detector lead.
            if lead:
                ff=lead*self.limit*(.60 if c5_preview else .35 if preview else .50);angle=lead*max(lead*base.steering_rad,abs(ff))
            self.pid.reset()
        elif paired:
            error=c.offset_gain*(l.distance_m-r.distance_m-c.left_ref_m+c.right_ref_m)
            # At high duty reduce straight proportional gain, not corner steering.
            scaled=replace(self.tune,corner_overrides=None,kp=self.tune.kp*(1.-.30*clamp((previous_duty-50.)/50.,0.,1.)))
            feedback=self.pid.step('pair',error,(l.captured_at_s,r.captured_at_s),scaled,self.limit)
            angle=feedback
        else:
            phase='WALL_UNCERTAIN';target=min(float(self.pace.straight_pct),WALL_UNCERTAIN_CAP_PCT);self.pid.reset()
        if approach_hold and target>0 and not near:
            phase='APPROACH_HOLD';target=min(target,float(self.pace.corner_pct),APPROACH_LOST_CAP_PCT)
            direction=self.approach_dir
            inner,outer=(l,r) if direction==1 else (r,l)
            outer_name='right' if direction==1 else 'left'
            # Do not blindly hold steering into an inner wall. If genuine
            # outer closure supports the cue, preserve mild toward-turn FF;
            # otherwise allow pair feedback or neutral steering, never a
            # stale one-wall counter-turn at straight speed.
            if (outer.fresh(now,.18) and .06<=outer.distance_m<=.16
                    and self.side_slopes.get(outer_name,0.)<-.15
                    and not (inner.fresh(now,.18) and inner.distance_m<.12)):
                angle=direction*max(direction*angle,.35*self.limit)
            elif not paired:
                angle=0.
            elif not (inner.fresh(now,.18) and inner.distance_m<.12):
                angle=direction*max(0.,direction*angle)
        if c5_preview or active==-1:target=min(target,C5_CAP_PCT)
        if all(a.fresh(now,.18) and a.distance_m<SIDE_AVOID_M for a in (l,r)):raise SupervisorStop('ANGLED_BOTH_NEAR')
        if l.fresh(now,.18) and l.distance_m<SIDE_AVOID_M:target=min(target,SIDE_AVOID_CAP_PCT);angle=min(angle,-.7*self.limit)
        if r.fresh(now,.18) and r.distance_m<SIDE_AVOID_M:target=min(target,SIDE_AVOID_CAP_PCT);angle=max(angle,.7*self.limit)
        # A 70% ceiling is not a guarantee of clearance: preserve a low
        # speed override when the observed closing trend predicts contact
        # within the existing sensing-delay budget.
        side_closing=False
        for name,sample in (('left',l),('right',r)):
            if sample.fresh(now,.18) and sample.distance_m<SIDE_AVOID_M:
                closing=min(0.,self.side_slopes.get(name,0.))
                if sample.distance_m+closing*(.14+now-sample.captured_at_s)<=SIDE_TERMINAL_M:
                    target=min(target,25.);side_closing=True
        allowed=self._front_cap(f,now,target) if target>0 else 0.
        duty=min(allowed,previous_duty+self.tune.accel*min(dt,.10)) if allowed>0 else 0.
        angle=clamp(clamp(angle,previous_wheel-self.tune.steer_rate*dt,previous_wheel+self.tune.steer_rate*dt),-self.limit,self.limit)
        recent=max(30.,duty,previous_duty,*[d for _,d in self.history])
        # Only a positively classified straight uses the reduced terminal cap.
        # Approach, turn, exit, near-wall and uncertain phases keep 15 cm.
        self.guard.straight_phase=(phase=='STRAIGHT' and paired and not near and not active and not lead)
        cmd=self.guard.apply(ControlCommand(duty/100.,angle),z,now,recent)
        self.debug=dict(state=phase,corner_hint=self.corner+1,expected_direction=DIRECTIONS[self.corner],observed_direction=active,detector_mode=d.mode,lead=lead,preview=preview,c5_preview=c5_preview,approach_hold=approach_hold,approach_hold_dir=self.approach_dir,ff_rad=ff,pid_rad=feedback,error_m=error,target_pwm=target,front_cap_pct=allowed,front_limiter_reason=('detector_stop' if target<=0 else self.front_limiter_reason),side_closing_limited=side_closing,accel_limited=duty<allowed,straight_terminal=self.guard.straight_phase,applied_request_pct=duty,front_bound_m=self.guard.debug.front_bound_m,stop_threshold_m=self.guard.sp.front_stop_m,safety_reason=self.guard.debug.stop_reason)
        return cmd
