"""Local hybrid experiment. Baseline owns motion; map proposes bounded changes.
No GPIO access here. No remote changes. Never turn a baseline zero into motion.
"""
from dataclasses import replace
import math

NAMES=('left','front','right')


def pick_command(base, proposal, debug, localization, *, max_steer=.384):
    """Pure arbitration; no acceleration beyond independent baseline."""
    if base.motor_pwm <= 0:
        return base, 'baseline_stop_or_recheck'
    if (proposal is None or proposal.state != 'TRACKING'
            or proposal.reason not in ('shadow_guard_pass','map_advisory')
            or not localization.get('localized',False)):
        return base, 'sonar_feedback'
    if (getattr(debug,'stop_reason','') or getattr(debug,'latched','')
            or getattr(debug,'near_wall',0) or getattr(debug,'early_turn_dir',0)
            or getattr(debug,'b_mode','ANGLED_PAIR') not in ('ANGLED_PAIR','ANGLED_CORNER')
            or 'recovery' in getattr(debug,'pace_reason','').lower()
            or 'recheck' in getattr(debug,'pace_reason','').lower()):
        return base, 'sonar_feedback_priority'
    candidate=proposal.guarded
    if (not 0<candidate.motor_pwm<=1 or not math.isfinite(candidate.steering_rad)
            or abs(candidate.steering_rad)>max_steer):
        return base, 'sonar_feedback_invalid_map'
    diff=candidate.steering_rad-base.steering_rad
    turn=getattr(debug,'turn_dir',0)
    if abs(diff)>.10 or (turn and turn*candidate.steering_rad<=0):
        return base,'sonar_feedback_disagreement'
    # Small map correction only where independent local guidance agrees.
    angle=max(-max_steer,min(max_steer,base.steering_rad+.35*diff))
    return replace(base,motor_pwm=min(base.motor_pwm,candidate.motor_pwm),steering_rad=angle),'hybrid_raceline'


def limit_hybrid_pace(cmd,previous_duty,dt,now,localization,last_cap,last_cap_at,
                      accel_pct_s=100.):
    """Map speed advisory is independent of steering arbitration.
    Retain recent deceleration advice over a brief map dropout; never
    increase a baseline command or override zero drive.
    """
    cap=localization.get('map_speed_cap_pct') if localization.get('localized') else None
    if cap is not None and math.isfinite(cap) and 25.<=cap<=100.:
        last_cap=float(cap)
        last_cap_at=now
    valid=last_cap is not None and last_cap_at is not None and 0<=now-last_cap_at<=.35
    target=cmd.motor_pwm*100.
    if target>0.:
        if valid:
            target=min(target,last_cap)
        # No instant acceleration on the change from map to sonar control.
        target=min(target,max(25.,previous_duty+accel_pct_s*max(0.,min(dt,.10))))
    return replace(cmd,motor_pwm=target/100.),last_cap,last_cap_at


def limit_without_map(cmd,z,now,debug,localized,straight_cap):
    """A lost map cannot predict a short straight's end. Cap only the
    unsupported boost; never increase a command or alter steering.
    Keep all sensor supervisor vetoes and the existing corner pace.
    """
    if localized or cmd.motor_pwm<=0:
        return cmd
    cap=min(60.,straight_cap)
    if not returned_pair(z,now):
        cap=min(cap,35.)
    elif min(z.left.distance_m,z.right.distance_m)<.125:
        cap=min(cap,40.)
    if not z.front.fresh(now,.18):
        cap=min(cap,30.)
    return replace(cmd,motor_pwm=min(cmd.motor_pwm,cap/100.))


def returned_pair(z,now):
    return (all(q.fresh(now,.18) and .09<=q.distance_m<=.30 for q in (z.left,z.right))
            and abs(z.left.captured_at_s-z.right.captured_at_s)<=.10
            and .24<=z.left.distance_m+z.right.distance_m<=.48)


class HybridControl:
    def __init__(self, field, shadow, pace, max_steer, segment_only=False):
        self.field=field
        self.shadow=shadow
        self.segment_only=segment_only
        self.shadow.hybrid_entry_stabilize=True
        self.normal=field.normal
        self.pace=pace
        self.max_steer=max_steer
        self.normal_started=False
        self.shadow_disabled=False
        self.history=[]
        self.last_now=None
        self.last_proposal=None
        self.last_map_reason='not_started'
        self.last_mode='ENTRY'
        self.last_map_cap=None
        self.last_map_cap_at=None
        self.last_base_duty=None
        self.last_map_ms=0.
        self.last_sonar_ms=0.
        self.front_wait=None
        self.front_wait_count=0

    def _start_normal(self,now,previous_duty,previous_wheel):
        n=self.normal
        # Preserve measured actual-command envelope, not shadow proposals.
        n.sp.side_contact_m=max(.05,n.sp.side_contact_m)
        n._history=list(self.history)
        n._applied_pct=previous_duty
        n._pace_at=now-.032
        n.inner._steer=previous_wheel
        if hasattr(n.inner,'c'):
            from racing.field.angled_pace import SegmentFastPacePlan
            n.inner.c=replace(n.inner.c,first_left_only=True,segment_s_exit=self.segment_only,
                              segment_fast_approach=self.segment_only and isinstance(self.pace,SegmentFastPacePlan),
                              segment_arc_relief=getattr(self.pace,"arc_relief",.12),
                              corner_flow=bool(getattr(self.pace,"corner_flow",0)),
                              straight_right_offset_m=.015 if self.segment_only and isinstance(self.pace,SegmentFastPacePlan) else 0.)
        entry=self.shadow.entry_pace
        old=entry.last_front
        if old is not None and old.fresh(now,.22):
            n._last_ok['front']=old
            n._bound=(old.distance_m,old.captured_at_s,'ok')
            n.inner._last_front_ok=old
        self.normal_started=True
        if self.segment_only:
            self.shadow_disabled=True
            self.last_map_reason='segment_only_no_map'

    def step(self,z,now,previous_duty,previous_wheel):
        from racing.interfaces import TrackState, STOP_REQUEST
        from time import perf_counter
        from racing.field.supervisor import SupervisorStop
        dt=.032 if self.last_now is None else now-self.last_now
        self.last_now=now
        self.history=[(t,d) for t,d in self.history if now-t<=self.pace.history_s]
        self.history.append((now,previous_duty))
        # Reuse the proven entrance topology gate, NOT a single pair.
        # field_corner_ready is set only after EntrySync has observed three
        # distinct post-opening paired returns. Before that gate, the exact
        # narrow/right-wall entry controller retains exclusive authority.
        # This gate is independent of eventual PF registration.
        if (not self.normal_started and self.shadow.field_entry_open
                and self.shadow.field_corner_ready and returned_pair(z,now)):
            self._start_normal(now,previous_duty,previous_wheel)
        proposal=None
        self.last_map_ms=0.
        self.last_sonar_ms=0.
        if not self.shadow_disabled:
            self.shadow.advisory_only=self.normal_started
            map_start=perf_counter()
            try:
                proposal=self.shadow.step(z,now,previous_duty,previous_wheel)
            except Exception as exc:
                if not self.normal_started:
                    raise
                self.shadow_disabled=True
                self.last_map_reason='map_exception:'+repr(exc)
            self.last_map_ms=(perf_counter()-map_start)*1000.
            if proposal is not None:
                self.last_map_reason=proposal.reason
                if proposal.state=='STOP':
                    # Only the independent baseline owns physical motion after
                    # handoff. Retrying *advisory* localization is not retrying
                    # an actuator safety latch.
                    if (self.normal_started and proposal.reason in ('localization_uncertain','localization_recovery_expired')
                            and self.shadow.filter is not None and not self.shadow.filter.lost
                            and self.shadow.guard.latched in ('','localization_uncertain')):
                        self.shadow.terminal=None
                        self.shadow.recovery_since=None
                        if self.shadow.guard.latched=='localization_uncertain':
                            self.shadow.guard.latched=''
                    else:
                        self.shadow_disabled=True
        self.last_proposal=proposal
        if not self.normal_started:
            if proposal is None or proposal.state=='STOP':
                raise SupervisorStop('hybrid_entry:'+self.last_map_reason)
            return proposal.guarded,proposal.state,proposal.reason,proposal
        n=self.normal
        # Always run the live local controller, even after PF failure.
        n._history=list(self.history)
        n._applied_pct=previous_duty
        n.inner._steer=previous_wheel
        sonar_start=perf_counter()
        try:
            base=n.step(z,TrackState(now),now)
        except SupervisorStop as exc:
            # H-fast-03 run 5: actual .529m front echo followed by
            # repeated TIMEOUT while braking from >70% duty. Stop first,
            # then only permit restart on new real clearance; never call
            # a timeout a safe distance.
            last=n._last_ok.get('front')
            eligible=(exc.reason=='FRONT_CLEARANCE'
                      and z.front.status.value=='timeout'
                      and last is not None and last.distance_m>.52
                      and returned_pair(z,now)
                      and abs(z.left.distance_m-.1655)<=.045
                      and abs(z.right.distance_m-.1726)<=.045
                      and not getattr(n,'_latched',''))
            if not eligible:
                raise
            if self.front_wait is None:
                if self.front_wait_count>=2:
                    raise
                self.front_wait_count+=1
                self.front_wait=dict(start=now,last_stamp=z.front.captured_at_s,clear=0,clear_times=[])
            base=STOP_REQUEST
        if self.front_wait is not None:
            wait=self.front_wait
            if now-wait['start']>1.20:
                raise SupervisorStop('hybrid_front_recheck_expired')
            if (not returned_pair(z,now) or z.front.status.value in ('invalid','missing')
                    or (z.front.fresh(now,.18) and z.front.distance_m<=.52)):
                raise SupervisorStop('hybrid_front_recheck_unsafe')
            if z.front.captured_at_s>wait['last_stamp']:
                wait['last_stamp']=z.front.captured_at_s
                valid=(z.front.fresh(now,.18) and z.front.distance_m>.55
                       and n._eligible_front(z.front,now,30.,.12))
                # Timeout is not a positive observation. Keep distinct
                # genuine far returns for a short window, not necessarily
                # consecutive, and require the CURRENT real echo to pass.
                if valid:
                    wait['clear_times'].append(z.front.captured_at_s)
                elif z.front.status.value!='timeout':
                    wait['clear_times'].clear()
            wait['clear_times']=[at for at in wait['clear_times'] if 0<=now-at<=.45]
            wait['clear']=len(wait['clear_times'])
            latest_clear=(z.front.fresh(now,.12) and z.front.distance_m>.55
                          and n._eligible_front(z.front,now,30.,.12))
            if (now-wait['start']>=.50 and wait['clear']>=2 and latest_clear
                    and base.motor_pwm>0):
                self.front_wait=None
                base=replace(base,motor_pwm=min(.25,base.motor_pwm))
            else:
                base=STOP_REQUEST
        self.last_sonar_ms=(perf_counter()-sonar_start)*1000.
        self.last_base_duty=base.motor_pwm*100.
        # Preserve actual raw contact/close-front veto from either controller.
        if proposal is not None and proposal.state=='STOP' and (
                proposal.reason.startswith(('side_contact_','sensor_fault_','front_clearance','front_fault','clock_or_loop_gap','echo_clock'))
                or proposal.reason in ('entry_supervisor:FRONT_CLEARANCE','entry_supervisor:ANGLED_FRONT_STOP',
                                       'entry_supervisor:SIDE_CONTACT_LEFT','entry_supervisor:SIDE_CONTACT_RIGHT',
                                       'entry_supervisor:ANGLED_SIDE_STOP','entry_supervisor:ANGLED_BOTH_NEAR')
                or proposal.reason.startswith('entry_supervisor:SENSOR_FAULT')):
            raise SupervisorStop('hybrid_safety:'+proposal.reason)
        cmd,reason=pick_command(base,proposal,n.debug,self.shadow.localization_debug,max_steer=self.max_steer)
        cmd,self.last_map_cap,self.last_map_cap_at=limit_hybrid_pace(
            cmd,previous_duty,dt,now,self.shadow.localization_debug if proposal is not None else {},
            self.last_map_cap,self.last_map_cap_at,
            accel_pct_s=(self.pace.accel_pct_s if self.segment_only and
                         getattr(self.pace,"age_prediction",0) else 100.))
        from racing.field.angled_pace import SegmentFastPacePlan
        if self.shadow_disabled and not (self.segment_only and isinstance(self.pace,SegmentFastPacePlan)):
            cmd=limit_without_map(cmd,z,now,n.debug,False,getattr(self.pace,'straight_pct',80.))
        self.last_mode=reason
        return cmd,'HYBRID_RACE' if reason=='hybrid_raceline' else 'SONAR_RACE',reason,proposal
