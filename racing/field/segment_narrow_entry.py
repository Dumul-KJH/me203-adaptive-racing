"""First entrance only: close parallel walls without normal-track near-wall stop.

1 cm nominal body clearance corresponds to about 2.3 cm raw range with
the measured 65 mm sensor lateral offset, 75 mm body half-width and 60 deg
mount. This approximation assumes a straight aligned pose, not a certified
body clearance. Never treat a sub-minimum or INVALID echo as safe.
"""
from racing.field.angled_race import AngledController, clamp
from racing.fusion.controller import StepDebug
from racing.interfaces import ControlCommand, RangeStatus

NARROW_RAW_MIN=.024


class NarrowEntryController(AngledController):
    def reset(self):
        super().reset()
        self._right_reference=None
        self.open_confirmed=False

    def step(self,sensors,track,now_s):
        self.debug=StepDebug()
        d=self.debug
        c=self.c
        dt=.032 if self._last_now is None else now_s-self._last_now
        self._last_now=now_s
        if not 0<dt<=.15:
            return self._stop("ANGLED_LOOP")
        l,r,f=sensors.left,sensors.right,sensors.front
        d.front_ok=f.fresh(now_s,.18)
        if d.front_ok and f.distance_m<=self.p.speed.front_stop_m:
            return self._stop("ANGLED_FRONT_STOP")
        if any(s.fresh(now_s,.18) and s.distance_m<NARROW_RAW_MIN for s in (l,r)):
            return self._stop("ANGLED_SIDE_STOP")
        d.left_ok=l.fresh(now_s,.18) and NARROW_RAW_MIN<=l.distance_m<=.30
        d.right_ok=r.fresh(now_s,.18) and NARROW_RAW_MIN<=r.distance_m<=.30
        if abs(l.captured_at_s-r.captured_at_s)>.10:
            return self._stop("ENTRY_NARROW_UNKNOWN")
        if d.left_ok and d.right_ok:
            error=c.offset_gain*(l.distance_m-r.distance_m-c.left_ref_m+c.right_ref_m)
            # Track local corridor width rather than ordinary track wall reference.
            self._right_reference=(l.distance_m+r.distance_m+c.right_ref_m-c.left_ref_m)/2
            goal=self._pd("ENTRY_NARROW_PAIR",error,(l.captured_at_s,r.captured_at_s))
            d.mode="ENTRY_NARROW_PAIR"
        elif (d.right_ok and self._right_reference is not None and 0<=now_s-l.captured_at_s<=.18 and
                (l.status==RangeStatus.TIMEOUT or
                 (l.status==RangeStatus.OK and .30<l.distance_m<=1.))):
            # Accept the entire wide-return interval above the paired-wall
            # threshold; .30-.35 is neither a fault nor a topology proof.
            # Before the opening is confirmed, maintain the locally observed
            # right-wall reference, not the wider normal-track reference.
            error=2*c.offset_gain*(self._right_reference-r.distance_m)
            goal=self._pd("ENTRY_NARROW_EXIT",error,(r.captured_at_s,))
            d.mode="ENTRY_NARROW_EXIT"
        elif (self.open_confirmed and d.left_ok and .09<=l.distance_m<=.30
                and 0<=now_s-r.captured_at_s<=.18 and
                (r.status==RangeStatus.TIMEOUT or
                 (r.status==RangeStatus.OK and .30<r.distance_m<=1.))):
            # After the first opening, a genuine left wall can guide the
            # vehicle if the right beam returns a wide echo. No fake range.
            error=2*c.offset_gain*(l.distance_m-c.left_ref_m)
            goal=self._pd("ENTRY_RETURN_LEFT",error,(l.captured_at_s,))
            d.mode="ENTRY_RETURN_LEFT"
        else:
            return self._stop("ENTRY_NARROW_UNKNOWN")
        limit=min(.12,self.p.vehicle.max_steering_rad)
        goal=clamp(goal,-limit,limit)
        self._steer=clamp(goal,self._steer-self.t.rate_rad_s*dt,self._steer+self.t.rate_rad_s*dt)
        d.offset_m=error
        d.ultrasonic_steer=self._steer
        d.target_pwm=(self.t.floor_pct if d.mode=='ENTRY_RETURN_LEFT' else self.t.cap_pct)/100.
        return ControlCommand(d.target_pwm,self._steer)
