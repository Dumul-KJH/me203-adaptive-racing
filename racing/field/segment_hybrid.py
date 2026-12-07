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
            or proposal.reason != 'shadow_guard_pass'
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


def returned_pair(z,now):
    return (all(q.fresh(now,.18) and .09<=q.distance_m<=.30 for q in (z.left,z.right))
            and abs(z.left.captured_at_s-z.right.captured_at_s)<=.10
            and .24<=z.left.distance_m+z.right.distance_m<=.48)


class HybridControl:
    def __init__(self, field, shadow, pace, max_steer):
        self.field=field
        self.shadow=shadow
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

    def _start_normal(self,now,previous_duty,previous_wheel):
        n=self.normal
        # Preserve measured actual-command envelope, not shadow proposals.
        n.sp.side_contact_m=max(.05,n.sp.side_contact_m)
        n._history=list(self.history)
        n._applied_pct=previous_duty
        n._pace_at=now-.032
        n.inner._steer=previous_wheel
        entry=self.shadow.entry_pace
        old=entry.last_front
        if old is not None and old.fresh(now,.22):
            n._last_ok['front']=old
            n._bound=(old.distance_m,old.captured_at_s,'ok')
            n.inner._last_front_ok=old
        self.normal_started=True

    def step(self,z,now,previous_duty,previous_wheel):
        from racing.interfaces import TrackState, STOP_REQUEST
        from racing.field.supervisor import SupervisorStop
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
        if not self.shadow_disabled:
            try:
                proposal=self.shadow.step(z,now,previous_duty,previous_wheel)
            except Exception as exc:
                if not self.normal_started:
                    raise
                self.shadow_disabled=True
                self.last_map_reason='map_exception:'+repr(exc)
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
        base=n.step(z,TrackState(now),now)
        # Preserve actual raw contact/close-front veto from either controller.
        if proposal is not None and proposal.state=='STOP' and (
                proposal.reason.startswith(('side_contact_','sensor_fault_','front_clearance','front_fault','clock_or_loop_gap','echo_clock'))
                or proposal.reason in ('entry_supervisor:FRONT_CLEARANCE','entry_supervisor:ANGLED_FRONT_STOP',
                                       'entry_supervisor:SIDE_CONTACT_LEFT','entry_supervisor:SIDE_CONTACT_RIGHT',
                                       'entry_supervisor:ANGLED_SIDE_STOP','entry_supervisor:ANGLED_BOTH_NEAR')
                or proposal.reason.startswith('entry_supervisor:SENSOR_FAULT')):
            raise SupervisorStop('hybrid_safety:'+proposal.reason)
        cmd,reason=pick_command(base,proposal,n.debug,self.shadow.localization_debug,max_steer=self.max_steer)
        self.last_mode=reason
        return cmd,'HYBRID_RACE' if reason=='hybrid_raceline' else 'SONAR_RACE',reason,proposal
