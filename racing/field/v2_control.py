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
from racing.field.angled_race import AngledCalibration,AngledSupervisor,AngledController
from racing.field.angled_pace import PacedSupervisor
from racing.field.segment_hybrid_trial import FieldController
from racing.field.segment_runtime import EntryRacelineShadow
from racing.field.segment_hybrid import HybridControl
from racing.field.supervisor import SupervisorStop
from racing.simulation.local_m3_estimator import LocalEstimator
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

class V2Control:
    def __init__(self,p,sp,pace,entry_cap):
        self.p=p;self.pace=pace;self.sp=replace(sp,side_contact_m=max(.05,sp.side_contact_m))
        self.field=FieldController(p,replace(sp),pace)
        self.shadow=EntryRacelineShadow(None,None,p,replace(sp),entry_cap=entry_cap,straight_cap=pace.straight_pct,corner_cap=pace.corner_pct,field_pace=pace)
        self.entry=HybridControl(self.field,self.shadow,pace,p.vehicle.max_steering_rad,segment_only=True)
        self.fallback=self.field.normal
        self.guard=V2Safety(Nominal(p),replace(self.sp),pace)
        self.q=curve();self.tree=cKDTree(self.q[:2].T);self.arc=np.r_[0,np.cumsum(np.hypot(np.diff(self.q[0]),np.diff(self.q[1])))]
        self.est=None;self.history=[];self.front_history=[];self.last=None;self.last_stamps={};self.pair_count=0;self.right_count=0
        self.pair_stamp=None;self.right_stamp=None;self.special=False;self.corner_started=None;self.cooldown=0.;self.local_last=False;self.completed_local=False;self.corner_index=0;self.pending_sonar_turn=0;self.left_return_count=0;self.left_return_stamps=None;self.debug={}
    def _seed(self,now,duty,wheel):
        e=LocalEstimator(.5,'prior',1)
        # M3 origin is relative monotonic time. Seed previous capture window
        # with bounded motion from actual mapped outputs, not assumed rest.
        e.cells[:,8]=np.interp(duty,[0,25,30,80,100],[0,.26,.317,1.1,1.45])*e.cells[:,5]
        e.cells[:,7]=wheel;ds=-.12*e.cells[:,8];dh=ds*np.tan(wheel)/.18
        e.cells[:,0]+=ds*np.cos(e.cells[:,2]+dh/2);e.cells[:,1]+=ds*np.sin(e.cells[:,2]+dh/2);e.cells[:,2]+=dh
        e.now=now-.12;e.snapshots=deque([(e.now,e.cells.copy())]);e.propagate(now,duty,wheel)
        self.est=e;self.corner_started=now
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
        turn=f.inner._turn_dir
        if turn:self.pending_sonar_turn=turn
        elif self.pending_sonar_turn and self.pair_count>=3 and not f.debug.near_wall:
            self.corner_index=5 if self.pending_sonar_turn<0 else (self.corner_index+1)%6
            self.pending_sonar_turn=0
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
        for name in ('left','front','right'):
            if now-getattr(z,name).captured_at_s>self.sp.stale_s:raise SupervisorStop('V2_STALE_'+name.upper())
        paired=all(a.fresh(now,.18) and .09<=a.distance_m<=.30 for a in (l,r)) and abs(l.captured_at_s-r.captured_at_s)<=.10
        stamps=(l.captured_at_s,r.captured_at_s)
        if self.pair_stamp is None or all(a>b for a,b in zip(stamps,self.pair_stamp)):
            self.pair_count=self.pair_count+1 if paired else 0;self.pair_stamp=stamps
        right_open=r.fresh(now,.18) and r.distance_m>.35 and l.fresh(now,.18) and .09<l.distance_m<.30
        if self.right_stamp is None or r.captured_at_s>self.right_stamp:
            self.right_count=self.right_count+1 if right_open else 0;self.right_stamp=r.captured_at_s
        if self.right_count>=2:
            self.special=True;self.corner_index=4;self.est=None
        if self.special and self.pair_count>=3:self.special=False;self.corner_index=5;self.cooldown=now+.20;self.pending_sonar_turn=0
        if f.fresh(now,.18) and (not self.front_history or f.captured_at_s>self.front_history[-1][0]):self.front_history.append((f.captured_at_s,f.distance_m))
        self.front_history=[a for a in self.front_history if now-a[0]<=.35]
        closing=False
        if len(self.front_history)>=3:
            a,b=self.front_history[0],self.front_history[-1]
            closing=b[0]>a[0] and (b[1]-a[1])/(b[0]-a[0])<-.15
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
        cue=(self.corner_index not in (3,4) and not self.special and now>=self.cooldown and f.fresh(now,.18) and .35<f.distance_m<.95 and (closing or left_open) and r.fresh(now,.18) and .09<r.distance_m<.30)
        if self.est is None and cue:self._seed(now,previous_duty,previous_wheel)
        reason='straight_or_S_sonar';local=None
        if self.est is not None:
            e=self.est;e.propagate(now,previous_duty,previous_wheel)
            for n in sorted(('left','front','right'),key=lambda n:getattr(z,n).captured_at_s):
                a=getattr(z,n);e.update(('left','front','right').index(n),a.captured_at_s,a.status.value,a.distance_m)
            pose=e.representative();mass=float(e.weights[e.cells[:,9]==1].sum())
            fraction=float(e.active.sum())/len(e.cells)
            confidence=max(0.,min(1.,(1.-fraction)*mass))
            self.debug.update(corner_detected=True,pose=pose[:3].tolist(),confidence=confidence,direction_mass=mass,support=int(e.active.sum()))
            valid=(e.observed>=4 and now-e.latest_valid<=.18 and not e.veto and mass>=.65 and fraction<.85 and np.isfinite(pose).all() and -.85<pose[0]<.85 and -.20<pose[1]<1.4 and -.25<pose[2]<1.95)
            if pose[2]>1.15 and pose[1]>.35 and self.pair_count>=3:
                self.est=None;self.completed_local=True;self.corner_index=(self.corner_index+1)%6;self.pending_sonar_turn=0;self.cooldown=now+.25;reason='local_corner_exit';self.front_history=[]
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
        else:cmd=local;self.local_last=True;self.pending_sonar_turn=0
        # Preserve D1 near-side avoidance before raw contact/fault/clearance gates.
        if all(a.fresh(now,.18) and a.distance_m<.09 for a in (l,r)):raise SupervisorStop('ANGLED_BOTH_NEAR')
        if l.fresh(now,.18) and l.distance_m<.09:cmd=ControlCommand(min(cmd.motor_pwm,.25),min(cmd.steering_rad,-.7*self.p.vehicle.max_steering_rad))
        if r.fresh(now,.18) and r.distance_m<.09:cmd=ControlCommand(min(cmd.motor_pwm,.25),max(cmd.steering_rad,.7*self.p.vehicle.max_steering_rad))
        angle=float(np.clip(cmd.steering_rad,previous_wheel-6*dt,previous_wheel+6*dt))
        angle=float(np.clip(angle,-self.p.vehicle.max_steering_rad,self.p.vehicle.max_steering_rad))
        duty=min(cmd.motor_pwm*100.,previous_duty+100.*min(dt,.10)) if cmd.motor_pwm>0 else 0.
        proposed=ControlCommand(duty/100.,angle)
        recent=max(30.,duty,previous_duty,*[d for _,d in self.history])
        cmd=self.guard.apply(proposed,z,now,recent)
        self.debug.update(corner_hint=self.corner_index+1,state='V2_LOCAL' if local is not None else 'V2_SONAR',local_active=local is not None,fallback_reason='' if local is not None else reason,target_pwm=duty,target_steering=angle,safety_reason=self.guard.debug.stop_reason,front_bound_m=self.guard.debug.front_bound_m,stop_threshold_m=self.guard.sp.front_stop_m,compute_ms=(time.perf_counter()-begin)*1000)
        return cmd
