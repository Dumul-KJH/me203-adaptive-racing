"""D2 local corner flow. Pure proposals; raw supervisor remains authoritative.
The lateral acceleration budget is provisional, not a measured tyre limit.
"""
import math
from racing.interfaces import RangeStatus


def unit(x):
    return max(0.,min(1.,x))


def steering_goal(goal,turn,inside,outer,previous,now,elapsed,gap):
    """Preempt an approaching inner wall, after entry and with outer reserve.
    Blend in curvature space; cannot reverse or strengthen the requested turn.
    """
    if (not turn or turn*goal<=0 or elapsed<.20 or gap is None or gap<=.085
            or not inside.fresh(now,.12) or not outer.fresh(now,.12)
            or not .09<inside.distance_m<.30 or outer.distance_m<.155):
        return goal
    slope=0.
    if previous is not None and previous.status==RangeStatus.OK:
        dt=inside.captured_at_s-previous.captured_at_s
        if .04<=dt<=.15:slope=min(0.,(inside.distance_m-previous.distance_m)/dt)
    predicted=inside.distance_m+slope*(.14+max(0.,now-inside.captured_at_s))
    pressure=unit((.18-predicted)/.08)*unit((outer.distance_m-.155)/.045)
    phase=unit((elapsed-.20)/.25)
    return math.atan(math.tan(goal)*(1.-.25*pressure*phase))


class CornerFlow:
    def __init__(self):
        self.key=None;self.samples={};self.slopes={};self.stamps=None;self.count=0
        self.detail={}

    def target(self,sup,base,z,now):
        from racing.field.angled_race import nominal_outer_clearance
        b=sup.inner.debug;c=sup.inner.c;p=sup.pace;turn=b.turn_dir
        failures=[]
        if base.motor_pwm<=0:failures.append('base_stop')
        if b.near_wall:failures.append('near_wall')
        if b.mode!='ANGLED_CORNER' or not turn:failures.append('not_retained_corner')
        if sup.inner._turn_started is None:failures.append('no_turn_start')
        if failures:
            self.__init__();self.detail={'vetoes':failures};return None
        key=(turn,sup.inner._turn_started)
        if key!=self.key:self.__init__();self.key=key
        outer=z.right if turn==1 else z.left;inside=z.left if turn==1 else z.right;f=z.front
        for name,q in (('outer',outer),('inner',inside),('front',f)):
            old=self.samples.get(name)
            if old is None or q.captured_at_s>old.captured_at_s:
                dt=0 if old is None else q.captured_at_s-old.captured_at_s
                self.slopes[name]=(min(0.,(q.distance_m-old.distance_m)/dt)
                    if old is not None and old.status==q.status==RangeStatus.OK and .04<=dt<=.15 else None)
                self.samples[name]=q
        if not outer.fresh(now,.12) or not .09<outer.distance_m<=c.wall_max_m:failures.append('outer_unusable')
        if not f.fresh(now,.12) or not .55<f.distance_m<=c.range_m:failures.append('front_unusable')
        inner_ok=(inside.fresh(now,.12) and .105<inside.distance_m<=c.range_m)
        opening=(inside.status==RangeStatus.TIMEOUT and 0<=now-inside.captured_at_s<=.12 and b.opening_side==turn)
        if not (inner_ok or opening):failures.append('inner_unusable')
        if turn*base.steering_rad<=0:failures.append('opposite_or_zero_steering')
        if self.slopes.get('outer') is None:failures.append('outer_trend_unconfirmed')
        if failures:
            self.count=0;self.stamps=None;self.detail={'vetoes':failures};return None
        predicted=outer.distance_m+self.slopes['outer']*(.14+max(0.,now-outer.captured_at_s))
        gap=nominal_outer_clearance(max(.001,predicted),c)
        if predicted<.12 or gap is None or gap<=.085:failures.append('outer_trajectory')
        if inner_ok and inside.distance_m<=.30:
            slope=self.slopes.get('inner')
            if slope is None:failures.append('inner_trend_unconfirmed')
            elif inside.distance_m+slope*(.14+now-inside.captured_at_s)<.105:failures.append('inner_trajectory')
        if not sup._eligible_front(f,now,max(50.,sup._pace_recent_pct),.15):failures.append('recent_speed_front_budget')
        if failures:
            self.count=0;self.stamps=None;self.detail={'vetoes':failures};return None
        stamps=(outer.captured_at_s,f.captured_at_s)
        if self.stamps is None or all(a>b for a,b in zip(stamps,self.stamps)):
            self.count+=1;self.stamps=stamps
        if self.count<2:
            self.detail={'vetoes':['distinct_evidence']};return None
        elapsed=now-sup.inner._turn_started
        phase='exit' if sup.inner._exit_count or getattr(sup.inner,'_segment_c6_relaxed',False) else ('entry' if elapsed<.45 else 'arc')
        quality=min(unit((predicted-.12)/.08),unit((f.distance_m-.55)/.20),unit(elapsed/.45))
        if opening:quality=min(quality,.75) # timeout supports topology, never positive range
        quality=min(quality,unit((.18-max(now-outer.captured_at_s,now-f.captured_at_s))/.06))
        target=30.+(p.corner_pct-30.)*quality
        # Curvature comes from the mapped/commanded steering, not an encoder.
        curvature=abs(math.tan(base.steering_rad)/sup.inner.p.vehicle.wheelbase_m)
        vmax=math.sqrt(1.5/max(curvature,.01))
        curve_cap=30.
        for duty in range(30,int(p.corner_pct)+1):
            if p._interp(duty,p.speed30_mps,p.speed80_est_mps,p.speed100_est_mps)<=vmax:curve_cap=float(duty)
        target=min(target,curve_cap,50. if phase=='exit' else p.corner_pct)
        # Find the highest continuous target supported by the unchanged budget.
        while target>30 and not sup._eligible_front(f,now,max(target,sup._pace_recent_pct),.15):target-=1.
        self.detail={'vetoes':[],'phase':phase,'quality':quality,'outer_pred_m':predicted,
                     'curvature_inv_m':curvature,'curve_cap_pct':curve_cap,'target_pct':target}
        return target,'d2_corner_'+phase,False
