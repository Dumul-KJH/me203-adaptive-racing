"""V2 field nominal controller. M3 pose-first, soft prior, no global map/PF.
Entry, sonar fallback, raw safety and PWM/wheel mapping remain independent.
"""
import math,time
from collections import deque
from dataclasses import replace
import numpy as np
from scipy.spatial import cKDTree
from racing.interfaces import ControlCommand,STOP_REQUEST,TrackState,RangeStatus
from racing.fusion.controller import StepDebug
from racing.field.angled_race import AngledCalibration,AngledSupervisor,AngledController,nominal_outer_clearance
from racing.field.angled_pace import PacedSupervisor,V23PacePlan
from racing.field.corner_flow import CornerFlow
from racing.field.segment_hybrid_trial import FieldController
from racing.field.segment_runtime import EntryRacelineShadow
from racing.field.segment_hybrid import HybridControl
from racing.field.supervisor import SupervisorStop
from racing.simulation.local_m3_estimator import LocalEstimator, initial_cells
from racing.simulation.local_corner_paths import curve
from racing.simulation.local_clearance_compare import pp

PROFILES={'V2-FIRST':(30,60,50),'V2-FAST':(50,80,60),'V2-MAX':(50,100,80),'V2-DEBUG':(30,30,30)}

class Nominal:
    def __init__(self,p):self.p=p;self.c=AngledCalibration();self.reset()
    def reset(self):self.command=STOP_REQUEST;self.debug=StepDebug();self._evidence=0
    def step(self,z,track,now):return self.command

class V2Safety(PacedSupervisor):
    """Reuse D1 raw safety and budget; bypass only its nominal pacing policy."""
    def apply(self,cmd,z,now,recent):
        self._pace_recent_pct=recent;self._pace_budget(recent)
        self.inner.command=cmd;d=StepDebug();d.mode='V2_NOMINAL'
        d.left_ok=z.left.fresh(now,.18);d.right_ok=z.right.fresh(now,.18);d.front_ok=z.front.fresh(now,.18)
        # The nominal does not fabricate an ultrasonic opening assertion.
        # Local geometry consistency is checked before this call; raw gates below always run.
        self.inner.debug=d
        return AngledSupervisor.step(self,z,TrackState(now),now)

class LeftExitTaper:
    """Bounded nominal steering relief; not an exit detector or safety gate.

    Only ordinary retained left bends, distinct real outer/front evidence,
    and a previously seen genuine wide inner echo. A timeout is never range.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.key=None;self.wide_at=-math.inf;self.outer=None;self.slope=None
        self.stamps=None;self.count=0;self.armed_at=None

    def apply(self,cmd,z,now,started,cal,front_ok,enabled=True):
        if not enabled or started is None or cmd.motor_pwm<=0 or cmd.steering_rad<=0:
            self.reset();return cmd,0.
        if self.key!=started:
            self.reset();self.key=started
        l,f,r=z.left,z.front,z.right
        if l.fresh(now,.18) and .35<=l.distance_m<=1.:
            self.wide_at=max(self.wide_at,l.captured_at_s)
        if self.outer is None or r.captured_at_s>self.outer.captured_at_s:
            old=self.outer;self.outer=r
            dt=0. if old is None else r.captured_at_s-old.captured_at_s
            self.slope=(min(0.,(r.distance_m-old.distance_m)/dt)
                        if old is not None and old.status==r.status==RangeStatus.OK
                        and .04<=dt<=.15 else None)
        inner_ok=(l.fresh(now,.18) and l.distance_m>=.10 or
                  l.status==RangeStatus.TIMEOUT and 0<=now-l.captured_at_s<=.18)
        eligible=(now-started>=.35 and now-self.wide_at<=.65 and inner_ok
                  and f.fresh(now,.12) and f.distance_m>.70 and front_ok
                  and r.fresh(now,.12) and .18<=r.distance_m<=.30 and self.slope is not None
                  and abs(f.captured_at_s-r.captured_at_s)<=.10)
        if eligible:
            predicted=r.distance_m+self.slope*(.14+now-r.captured_at_s)
            gap=nominal_outer_clearance(predicted,cal) if predicted>=.155 else None
            eligible=gap is not None and gap>.085
        if not eligible:
            self.stamps=None;self.count=0;self.armed_at=None
            return cmd,0.
        stamps=(f.captured_at_s,r.captured_at_s)
        if self.stamps is None or all(a>b for a,b in zip(stamps,self.stamps)):
            self.stamps=stamps;self.count+=1
        if self.count<2:return cmd,0.
        if self.armed_at is None:self.armed_at=now
        # Smoothly reduce, never reverse or strengthen left steering. Do not
        # increase duty or declare exit; actual return and safety remain in D1.
        ramp=min(1.,(now-self.armed_at+.032)/.22)
        reserve=min(1.,max(0.,(predicted-.155)/.055))
        relief=.40*ramp*reserve
        angle=math.atan(math.tan(cmd.steering_rad)*(1.-relief))
        return ControlCommand(cmd.motor_pwm,angle),relief


class CornerSpeedAssist:
    """FAST-only bounded boost on corroborated retained turns.

    Reuse D2's geometry and curvature proposal; leave all original steering,
    raw gates, explicit approach/preview/recovery limits and S turns intact.
    No boost on missing echoes or a returning close inside wall.
    """
    reasons = frozenset(('corner_uncertain','corner_entry_limit','segment_c6_exit_align'))

    def __init__(self):
        self.flow=CornerFlow();self.veto='disabled'

    def apply(self,cmd,z,now,sup,recent,enabled):
        if not enabled or sup.pace.straight_pct<80:
            self.flow=CornerFlow();self.veto='disabled';return cmd,''
        b=sup.inner.debug
        if (cmd.motor_pwm<=0 or b.near_wall or b.mode!='ANGLED_CORNER'
                or b.turn_dir!=1 or sup.inner._lead_active
                or now<sup._preview_until or sup.debug.stop_reason
                or now<sup._front_recovery_until or now<sup._side_recovery_until
                or sup._side_recheck is not None or sup._front_recheck is not None):
            self.flow=CornerFlow();self.veto='state_or_safety';return cmd,''
        l,f,r=z.left,z.front,z.right
        if not (all(q.fresh(now,.12) for q in (l,f,r))
                and .125<=l.distance_m<=1. and .13<=r.distance_m<=.30
                and f.distance_m>.70 and abs(l.captured_at_s-r.captured_at_s)<=.10
                and abs(f.captured_at_s-r.captured_at_s)<=.10):
            self.flow=CornerFlow();self.veto='raw_echo_geometry';return cmd,''
        candidate=self.flow.target(sup,cmd,z,now)
        if candidate is None:
            self.veto=','.join(self.flow.detail.get('vetoes',[]));return cmd,''
        if sup.debug.pace_reason not in self.reasons:
            self.veto='legacy_pace';return cmd,''
        if f.distance_m+min(0.,sup._segment_front_slope)*(.18+now-f.captured_at_s)<.65:
            self.veto='front_projection';return cmd,''
        # Initial field trial: at most 50%, even on FAST/MAX. Never boost
        # a close/closing inner ray. D2 checks its own short-horizon trends.
        target=min(50.,candidate[0],sup.pace.corner_pct,
                   35.+15.*min(1.,max(0.,(self.flow.detail['outer_pred_m']-.12)/.06)))
        if target<=100.*cmd.motor_pwm or not sup._eligible_front(f,now,max(target,recent),.15):
            self.veto='target_or_budget';return cmd,''
        self.veto='';return ControlCommand(target/100.,cmd.steering_rad),candidate[1]


def max_approach_cap(pace,corner_index,z,now,previous_wheel,nominal_wheel,
                     left_open,special,opening_event,approach_closing):
    """Speed-only route hint plus real-echo gate; never authorizes motion."""
    cap=pace.straight_pct
    if not isinstance(pace,V23PacePlan) or cap<=80:
        return cap,''
    # Both MAX failures were preceded by a high-duty approach on hint C3.
    # The front remained wide until the ray changed walls. Limit BEFORE
    # the opening. Hint need not be an exact physical corner label.
    if corner_index==2:
        return min(cap,70.),'max_c3_approach_cap'
    l,f,r=z.left,z.front,z.right
    if not (all(q.fresh(now,.12) for q in (l,f,r))
            and .13<=l.distance_m<=.25 and .13<=r.distance_m<=.25
            and abs(l.distance_m-r.distance_m)<=.07
            and abs(l.captured_at_s-r.captured_at_s)<=.10
            and abs(previous_wheel)<=.12 and abs(nominal_wheel)<=.12
            and f.distance_m>.80 and not left_open and not special
            and not opening_event and not approach_closing):
        return min(cap,80.),'max_unconfirmed_straight_cap'
    return cap,''


class V2Control:
    def __init__(self,p,sp,pace,entry_cap):
        self.p=p;self.pace=pace;self.sp=replace(sp,side_contact_m=max(.05,sp.side_contact_m))
        self.field=FieldController(p,replace(sp),pace)
        self.shadow=EntryRacelineShadow(None,None,p,replace(sp),entry_cap=entry_cap,straight_cap=pace.straight_pct,corner_cap=pace.corner_pct,field_pace=pace)
        self.entry=HybridControl(self.field,self.shadow,pace,p.vehicle.max_steering_rad,segment_only=True)
        self.fallback=self.field.normal
        self.exit_taper=LeftExitTaper()
        self.speed_assist=CornerSpeedAssist()
        self.guard=V2Safety(Nominal(p),replace(self.sp),pace)
        self.q=curve();self.tree=cKDTree(self.q[:2].T);self.arc=np.r_[0,np.cumsum(np.hypot(np.diff(self.q[0]),np.diff(self.q[1])))]
        initial_cells()  # Precompute the template before motor output.
        self.est_echo_stamp=-math.inf;self.fit_lost_since=None;self.opening_used=-math.inf
        self.left_sample=None;self.centered_at=-math.inf;self.preview_until=-math.inf
        self.opening_seen=False;self.turn_progress=False;self.last_exit_at=-math.inf
        self.est=None;self.history=[];self.front_history=[];self.last=None;self.last_stamps={};self.pair_count=0;self.right_count=0
        self.pair_stamp=None;self.right_stamp=None;self.special=False;self.corner_started=None;self.cooldown=0.;self.local_last=False;self.completed_local=False;self.corner_index=0;self.pending_sonar_turn=0;self.left_return_count=0;self.left_return_stamps=None;self.debug={}
    def _seed(self,now,duty,wheel,opening=False):
        e=LocalEstimator(.5,'prior',1)
        if opening:
            # Actual opening is a new local registration cue. Cover the
            # approach-to-turn-in interval, not a forced single pose.
            e.cells[:,0]=np.interp(e.cells[:,0],[-.70,-.625,-.55,-.475,-.40],[-.40,-.30,-.20,-.10,0.])
        # M3 origin is relative monotonic time. Seed previous capture window
        # with bounded motion from actual mapped outputs, not assumed rest.
        e.cells[:,8]=np.interp(duty,[0,25,30,80,100],[0,.26,.317,1.1,1.45])*e.cells[:,5]
        e.cells[:,7]=wheel;ds=-.12*e.cells[:,8];dh=ds*np.tan(wheel)/.18
        e.cells[:,0]+=ds*np.cos(e.cells[:,2]+dh/2);e.cells[:,1]+=ds*np.sin(e.cells[:,2]+dh/2);e.cells[:,2]+=dh
        e.now=now-.12;e.snapshots=deque([(e.now,e.cells.copy())]);e.propagate(now,duty,wheel)
        self.est=e;self.corner_started=now;self.est_echo_stamp=-math.inf;self.fit_lost_since=None
    def _fallback(self,z,now,duty,wheel):
        f=self.fallback
        if self.local_last:
            first_left=f.inner._first_left_complete or self.completed_local
            right_completed=f.inner._last_right_completed_at
            f.reset();f.inner._first_left_complete=first_left;f.inner._last_right_completed_at=right_completed
            f.inner._steer=wheel;f._pace_at=now-.032
        f._history=list(self.history);f._applied_pct=duty;f.inner._steer=wheel
        self.local_last=False
        # A logical turn loss (including C6) remains a stop when no local fit
        # supports motion. It is not caught and turned into a blind turn.
        command=f.step(z,TrackState(now),now)
        self.debug.update(sonar_mode=str(f.debug.mode),sonar_pace_reason=str(getattr(f.debug,'pace_reason','')))
        turn=f.inner._turn_dir
        self.debug['sonar_turn_dir']=int(turn)
        if turn:
            # A short opposite avoidance latch is not evidence of a new S turn.
            # Only count a right turn as topology after distinct opening cues.
            if turn==1 or self.special:
                self.pending_sonar_turn=turn;self.turn_progress=True
        elif self.pending_sonar_turn and self.pair_count>=3 and not f.debug.near_wall:
            self.corner_index=5 if self.pending_sonar_turn<0 else (self.corner_index+1)%6
            self.pending_sonar_turn=0
            # A real sonar-confirmed return supersedes an inconsistent pose.
            self.est=None;self.fit_lost_since=None;self.cooldown=now+.25
            self.front_history=[];self.preview_until=-math.inf
            self.opening_seen=False;self.turn_progress=False;self.last_exit_at=now
            self.debug['sonar_exit_confirmed']=True
        return command
    def step(self,z,now,previous_duty=0.,previous_wheel=0.):
        begin=time.perf_counter();dt=.032 if self.last is None else now-self.last
        if not math.isfinite(now) or not 0<dt<=.15:raise SupervisorStop('V2_LOOP_GAP')
        if not 0<=previous_duty<=self.pace.straight_pct or not math.isfinite(previous_wheel):raise SupervisorStop('V2_APPLIED_COMMAND_INVALID')
        self.last=now
        for n in ('left','front','right'):
            s=getattr(z,n)
            if s.captured_at_s>now or s.captured_at_s<self.last_stamps.get(n,-math.inf):raise SupervisorStop('V2_ECHO_CLOCK')
            self.last_stamps[n]=s.captured_at_s
        self.debug=dict(corner_detected=False,local_active=False,pose=None,confidence=0.,fallback_reason='',target_pwm=0.,target_steering=0.)
        self.history=[(t,d) for t,d in self.history if now-t<=.5]+[(now,previous_duty)]
        self.guard._pace_recent_pct=max(30.,previous_duty)
        self.guard._observe(z) # preserve genuine front history across entry handoff
        if not self.entry.normal_started:
            cmd,state,reason,_=self.entry.step(z,now,previous_duty,previous_wheel)
            self.debug.update(state=state,fallback_reason=reason,target_pwm=100*cmd.motor_pwm,target_steering=cmd.steering_rad,compute_ms=(time.perf_counter()-begin)*1000)
            return cmd
        l,f,r=z.left,z.front,z.right
        # Reuse D2's existing bounded inner-wall taper in the sonar branch;
        # pacing and all raw contact/near/timeout gates stay unchanged.
        if not self.fallback.inner.c.corner_flow:
            self.fallback.inner.c=replace(self.fallback.inner.c,corner_flow=True)
        for name in ('left','front','right'):
            if now-getattr(z,name).captured_at_s>self.sp.stale_s:raise SupervisorStop('V2_STALE_'+name.upper())
        paired=all(a.fresh(now,.18) and .09<=a.distance_m<=.30 for a in (l,r)) and abs(l.captured_at_s-r.captured_at_s)<=.10
        stamps=(l.captured_at_s,r.captured_at_s)
        if self.pair_stamp is None or all(a>b for a,b in zip(stamps,self.pair_stamp)):
            self.pair_count=self.pair_count+1 if paired else 0;self.pair_stamp=stamps
        if not paired:self.pair_count=0
        # Track a recent genuinely centred corridor and a DISTINCT new inside
        # echo. A timeout alone cannot authorize anticipatory steering.
        if (paired and .12<=l.distance_m<=.25 and .12<=r.distance_m<=.25
                and abs(l.distance_m-r.distance_m)<.07):self.centered_at=now
        opening_event=False
        if self.left_sample is None or l.captured_at_s>self.left_sample.captured_at_s:
            old=self.left_sample;self.left_sample=l
            opening_event=(old is not None and old.status==RangeStatus.OK and .12<=old.distance_m<=.25
                           and .04<=l.captured_at_s-old.captured_at_s<=.15
                           and l.fresh(now,.12) and .23<=l.distance_m<=1.
                           and l.distance_m-old.distance_m>=.05 and now-self.centered_at<=.30
                           and r.fresh(now,.12) and .135<=r.distance_m<=.24
                           and f.fresh(now,.12) and f.distance_m>.55
                           and now-self.last_exit_at>.45 and not self.turn_progress)
        right_open=r.fresh(now,.18) and r.distance_m>.35 and l.fresh(now,.18) and .12<=l.distance_m<.30
        if self.right_stamp is None or r.captured_at_s>self.right_stamp:
            self.right_count=self.right_count+1 if right_open else 0;self.right_stamp=r.captured_at_s
        if self.right_count>=2:
            self.special=True;self.corner_index=4;self.est=None;self.preview_until=-math.inf
        if self.special and self.pair_count>=3:
            self.special=False;self.corner_index=5;self.cooldown=now+.20;self.pending_sonar_turn=0
            self.opening_seen=False;self.turn_progress=False;self.last_exit_at=now
        if f.fresh(now,.18) and (not self.front_history or f.captured_at_s>self.front_history[-1][0]):self.front_history.append((f.captured_at_s,f.distance_m))
        self.front_history=[a for a in self.front_history if now-a[0]<=.35]
        closing=False;approach_closing=False
        if len(self.front_history)>=3:
            a,b=self.front_history[0],self.front_history[-1]
            closing=b[0]>a[0] and (b[1]-a[1])/(b[0]-a[0])<-.15
            recent=self.front_history[-3:]
            approach_closing=closing and a[1]-b[1]>=.10 and all(v[1]<u[1]-.01 for u,v in zip(recent,recent[1:]))
        left_open=(0<=now-l.captured_at_s<=.18 and (l.status==RangeStatus.TIMEOUT or l.fresh(now,.18) and l.distance_m>.35))
        # After an observed right opening, fresh opposite opening + closing
        # front can identify the next left approach even without three centred
        # pairs (C6/entrance junction). Never extend a blind-turn timer.
        return_stamps=(l.captured_at_s,r.captured_at_s,f.captured_at_s)
        next_left=(self.special and left_open and r.fresh(now,.18) and .09<r.distance_m<.25
                   and f.fresh(now,.18) and .35<f.distance_m<.95 and closing)
        if next_left and (self.left_return_stamps is None or all(a>b for a,b in zip(return_stamps,self.left_return_stamps))):
            self.left_return_count+=1;self.left_return_stamps=return_stamps
        elif not next_left:self.left_return_count=0;self.left_return_stamps=None
        if self.left_return_count>=2:
            self.special=False;self.corner_index=5;self.cooldown=now;self.pending_sonar_turn=0
            self.opening_seen=False;self.turn_progress=False
        cue=(self.corner_index not in (3,4) and not self.special and now>=self.cooldown and f.fresh(now,.18) and .35<f.distance_m<.95 and (approach_closing or left_open) and r.fresh(now,.18) and .09<r.distance_m<.30)
        normal_left=self.corner_index not in (3,4) and not self.special
        # Ignore a front-only false start once a new centred pair and a
        # prolonged inconsistent fit confirm we have not entered a turn.
        if (self.est is not None and self.fit_lost_since is not None
                and now-self.fit_lost_since>=.25 and paired and self.pair_count>=3
                and not self.turn_progress and not self.opening_seen and not left_open and not opening_event):
            self.est=None;self.fit_lost_since=None;self.cooldown=now+.10
            self.debug['approach_fit_reset']=True
        if left_open and normal_left and self.centered_at>=now-.45:self.opening_seen=True
        # Re-acquire once on a new measured opening after a failed approach
        # fit; never reset a good fit or re-seed during a retained turn.
        if (normal_left and opening_event and now>=self.cooldown
                and not self.fallback.inner._turn_dir and abs(previous_wheel)<.25):
            self.preview_until=now+.18
            if l.distance_m>.35:self.opening_seen=True
            if (self.est is None or (self.fit_lost_since is not None and now-self.fit_lost_since>=.18)) and now-self.opening_used>.65:
                self._seed(now,previous_duty,previous_wheel,opening=True)
                self.opening_used=now;self.debug['opening_reseed']=True
        if self.est is None and cue and now>=self.cooldown and not self.turn_progress:
            self._seed(now,previous_duty,previous_wheel,opening=bool(left_open))
        reason='straight_or_S_sonar';local=None
        if self.est is not None:
            e=self.est;e.propagate(now,previous_duty,previous_wheel)
            # The physical loop reads exactly one sensor per tick. Consume
            # only the newest distinct capture, including at initial seed;
            # no burst of three expensive ray fits on the first moving tick.
            j,a=max(enumerate((l,f,r)),key=lambda item:item[1].captured_at_s)
            if a.captured_at_s>self.est_echo_stamp:
                self.est_echo_stamp=a.captured_at_s
                e.update(j,a.captured_at_s,a.status.value,a.distance_m)
            pose=e.representative();mass=float(e.weights[e.cells[:,9]==1].sum())
            fraction=float(e.active.sum())/len(e.cells)
            confidence=max(0.,min(1.,(1.-fraction)*mass))
            self.debug.update(corner_detected=True,pose=pose[:3].tolist(),confidence=confidence,direction_mass=mass,support=int(e.active.sum()))
            valid=(e.observed>=4 and now-e.latest_valid<=.18 and not e.veto and mass>=.65 and fraction<.85 and np.isfinite(pose).all() and -.85<pose[0]<.85 and -.20<pose[1]<1.4 and -.25<pose[2]<1.95)
            self.fit_lost_since=None if valid else (now if self.fit_lost_since is None else self.fit_lost_since)
            self.debug.update(fit_valid=bool(valid),est_veto=str(e.veto),est_observed=int(e.observed))
            # Do not promote a propagated mean from a lost ensemble to an
            # exit; the sonar fallback can independently confirm the turn.
            if valid and (self.opening_seen or self.turn_progress) and pose[2]>1.15 and pose[1]>.35 and self.pair_count>=3:
                self.est=None;self.completed_local=True;self.corner_index=(self.corner_index+1)%6;self.pending_sonar_turn=0;self.cooldown=now+.25;reason='local_corner_exit';self.front_history=[]
                self.opening_seen=False;self.turn_progress=False;self.last_exit_at=now;self.preview_until=-math.inf
            elif valid:
                angle=pp(pose,self.q,self.tree,self.arc)
                duty=float(self.pace.corner_pct)
                # Same high-duty front budget gates acceleration on real returns.
                # No generic 50% floor and no timeout-as-clearance boost.
                if not f.fresh(now,.18):duty=min(duty,30.,previous_duty)
                local=ControlCommand(max(0.,duty)/100.,angle);reason='local_pose_first'
            else:reason='local_fit_uncertain'
            if self.est is not None and now-self.corner_started>8.:
                self.est=None;local=None;reason='local_corner_expired';self.cooldown=now+.25
        if local is None:cmd=self._fallback(z,now,previous_duty,previous_wheel)
        else:cmd=local;self.local_last=True
        # Bounded preview only on a recently measured widening. It cannot
        # restart a stopped command, bypass any safety veto, or assert a
        # completed turn. The outer wall and real front return must remain
        # usable. The normal steering rate limit still applies below.
        if (local is None and normal_left and now<self.preview_until and cmd.motor_pwm>0
                and self.fallback.inner._turn_dir==0 and not self.fallback.debug.near_wall
                and not self.turn_progress and l.fresh(now,.12) and l.distance_m>=.23
                and r.fresh(now,.12) and .135<=r.distance_m<=.24
                and f.fresh(now,.12) and f.distance_m>max(.55,self.pace.budget(max(previous_duty,40.))[1]+.15)):
            cmd=ControlCommand(min(cmd.motor_pwm,.40),max(cmd.steering_rad,.15))
            self.debug['opening_preview']=True
        # Ordinary left arc: reduce steering BEFORE the returning inner echo.
        # Do not touch S handoff, local path commands or a near-wall override.
        active=self.fallback.inner
        recent=max(30.,previous_duty,100.*cmd.motor_pwm,*[d for _,d in self.history])
        cmd,relief=self.exit_taper.apply(cmd,z,now,active._turn_started,active.c,
            self.fallback._eligible_front(f,now,recent,.15),
            enabled=(local is None and normal_left and active._turn_dir==1
                     and self.fallback.debug.mode=='ANGLED_CORNER' and not self.fallback.debug.near_wall))
        if relief:self.debug['exit_taper_relief']=relief
        # Only change the nominal speed; the same slew and raw safety gate
        # below still see the proposed speed plus actual recent duty history.
        cmd,boost=self.speed_assist.apply(cmd,z,now,self.fallback,recent,
            enabled=(local is None and normal_left and not self.debug.get('opening_preview')))
        if boost:self.debug.update(speed_assist_reason=boost,speed_assist_target_pct=100.*cmd.motor_pwm)
        elif self.pace.straight_pct>=80 and self.debug.get('sonar_pace_reason') in self.speed_assist.reasons:
            self.debug['speed_assist_veto']=self.speed_assist.veto
        # Preserve D1 near-side avoidance before raw contact/fault/clearance gates.
        if all(a.fresh(now,.18) and a.distance_m<.09 for a in (l,r)):raise SupervisorStop('ANGLED_BOTH_NEAR')
        if l.fresh(now,.18) and l.distance_m<.09:cmd=ControlCommand(min(cmd.motor_pwm,.25),min(cmd.steering_rad,-.7*self.p.vehicle.max_steering_rad))
        if r.fresh(now,.18) and r.distance_m<.09:cmd=ControlCommand(min(cmd.motor_pwm,.25),max(cmd.steering_rad,.7*self.p.vehicle.max_steering_rad))
        cap,why=max_approach_cap(self.pace,self.corner_index,z,now,previous_wheel,
            cmd.steering_rad,left_open,self.special,opening_event,approach_closing)
        if 100.*cmd.motor_pwm>cap:
            cmd=ControlCommand(cap/100.,cmd.steering_rad)
            self.debug.update(max_approach_cap_pct=cap,max_approach_reason=why)
        angle=float(np.clip(cmd.steering_rad,previous_wheel-6*dt,previous_wheel+6*dt))
        angle=float(np.clip(angle,-self.p.vehicle.max_steering_rad,self.p.vehicle.max_steering_rad))
        accel=100.
        # On already-confirmed, genuinely centred straights, use more of the
        # original D1 150%/s acceleration envelope. Never boost a turn or a
        # front timeout, nor override an existing low nominal pace.
        if (self.pace.straight_pct>=80 and local is None
                and self.debug.get('sonar_pace_reason')=='straight_boost'
                and self.debug.get('sonar_mode')=='ANGLED_PAIR'
                and not self.debug.get('opening_preview') and not self.special
                and abs(angle)<=.10 and abs(previous_wheel)<=.10
                and all(q.fresh(now,.12) for q in (l,f,r))
                and .145<=l.distance_m<=.23 and .145<=r.distance_m<=.23
                and abs(l.distance_m-r.distance_m)<=.05
                and abs(l.captured_at_s-r.captured_at_s)<=.10
                and f.distance_m+min(0.,self.fallback._segment_front_slope)*(.18+now-f.captured_at_s)>.75
                and self.fallback._eligible_front(f,now,max(recent,100.*cmd.motor_pwm),.15)):
            accel=125.;self.debug['straight_accel_pct_s']=accel
        duty=min(cmd.motor_pwm*100.,previous_duty+accel*min(dt,.10)) if cmd.motor_pwm>0 else 0.
        proposed=ControlCommand(duty/100.,angle)
        recent=max(30.,duty,previous_duty,*[d for _,d in self.history])
        cmd=self.guard.apply(proposed,z,now,recent)
        self.debug.update(corner_hint=self.corner_index+1,state='V2_LOCAL' if local is not None else 'V2_SONAR',local_active=local is not None,fallback_reason='' if local is not None else reason,target_pwm=duty,target_steering=angle,safety_reason=self.guard.debug.stop_reason,front_bound_m=self.guard.debug.front_bound_m,stop_threshold_m=self.guard.sp.front_stop_m,compute_ms=(time.perf_counter()-begin)*1000)
        return cmd
