"""Opt-in staged pacing on the successful 30% angled-sonar baseline.

User-reported PWM-0 coast corrections: 0.37, 2, 2.5 mm at 30/80/100%.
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
)
from racing.interfaces import ControlCommand, RangeStatus
from racing.field.supervisor import SupervisedDebug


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
    coast80_user_m: float = .002
    coast100_user_m: float = .0025

    def __post_init__(self):
        if not (all(math.isfinite(v) and v > 0 for v in vars(self).values())
                and 30 <= self.straight_pct <= 100
                and 25 <= self.corner_pct <= min(40,self.straight_pct)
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

    def __post_init__(self):
        super().__post_init__()
        if not (type(self.straight_confirm) is int and 2 <= self.straight_confirm <= 4
                and .035 <= self.side_error_m <= .045
                and .10 <= self.straight_steer_rad <= .14
                and .65 <= self.straight_hold_front_m <= self.straight_entry_front_m <= 1.
                and .105 <= self.corner_boost_start_m < self.corner_boost_full_m <= .20
                and .55 <= self.corner_boost_front_m <= 1.
                and 0 < self.arc_relax_fraction <= .08
                and 0 < self.accel_pct_s <= 150.):
            raise ValueError("fast pace parameters outside trial envelope")


@dataclass
class PaceDebug(SupervisedDebug):
    pace_reason: str = ""
    pace_straight_count: int = 0
    pace_target_pct: float = 0.
    pace_applied_pct: float = 0.
    pace_recent_pct: float = 30.
    pace_front_hold: bool = False


def corrected_copy(data):
    """Return a run-local copy; preserve and record the previous raw number."""
    out=copy.deepcopy(data)
    rows=[r for r in out["motor"]["speed_table"] if r["duty_pct"]==30]
    if len(rows)!=1 or rows[0].get("coast_stop_m") not in (.037,.0037,.00037):
        raise ValueError("expected known 30% coast record; inspect measurement manually")
    old=rows[0]["coast_stop_m"]
    rows[0]["coast_stop_m"]=.00037
    out.setdefault("sources",{})["motor.speed_table.30.coast_stop_m"]=(
        f"User correction 2026-12-06: 0.37 mm; original input {old} m; resolution unverified")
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

    def _fast_target(self,base,sensors,now):
        p,c=self.pace,self.inner.c
        b=self.inner.debug
        l,f,r=sensors.left,sensors.front,sensors.right
        base_pct=base.motor_pwm*100.
        if base_pct<=0:
            self._straight_count=0
            self._straight_stamps=None
            return base_pct,"base_stop",False
        paired=(b.mode=="ANGLED_PAIR" and not b.turn_dir and not b.opening_side
                and not b.near_wall and l.fresh(now,c.max_age_s)
                and r.fresh(now,c.max_age_s)
                and abs(l.distance_m-c.left_ref_m)<=p.side_error_m
                and abs(r.distance_m-c.right_ref_m)<=p.side_error_m
                and abs(base.steering_rad)<=p.straight_steer_rad)
        entered=self._straight_count>=p.straight_confirm
        front_min=p.straight_hold_front_m if entered else p.straight_entry_front_m
        if paired and f.fresh(now,c.max_age_s) and f.distance_m>front_min and self._eligible_front(f,now,p.straight_pct,.12):
            stamps=(l.captured_at_s,r.captured_at_s,f.captured_at_s)
            if self._straight_stamps is None or all(a>b for a,b in zip(stamps,self._straight_stamps)):
                self._straight_count+=1
                self._straight_stamps=stamps
            if self._straight_count>=p.straight_confirm:
                return p.straight_pct,"straight_boost",False
            return base_pct,"straight_confirming",False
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
        dt=0. if self._pace_at is None else max(0.,now_s-self._pace_at)
        self._pace_at=now_s
        self._history=[(at,d) for at,d in self._history if now_s-at<=p.history_s]
        # Never use just the newly requested lower duty as current speed.
        recent=max([30.,self._applied_pct]+[d for _,d in self._history])
        self._pace_recent_pct=recent
        self._pace_budget(recent)
        base=super().step(sensors,track,now_s)
        if isinstance(p,FastPacePlan):
            target,reason,held=self._fast_target(base,sensors,now_s)
            requested=target
            base_pct=base.motor_pwm*100.
            if target>base_pct:
                target=min(target,max(base_pct,self._applied_pct)+p.accel_pct_s*min(dt,.10))
            self._applied_pct=target
            self._history.append((now_s,target))
            self.debug=PaceDebug(**vars(self.debug),pace_reason=reason,
                                 pace_straight_count=self._straight_count,
                                 pace_target_pct=requested,pace_applied_pct=target,
                                 pace_recent_pct=recent,pace_front_hold=held)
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
    ap.add_argument("--corner",type=int,choices=(25,30,35,40),default=25)
    ap.add_argument("--fast",action="store_true",help="opt-in fast acceleration and clearance-scaled corner pace")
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
    if args.drive and (args.straight>30 or args.corner>25) and not args.accept_estimated:
        ap.error("high pace requires --accept-estimated; verify speed/coast before escalation")
    data=corrected_copy(json.loads(args.measurements.read_text()))
    row=next(r for r in data["motor"]["speed_table"] if r["duty_pct"]==30)
    plan_type=FastPacePlan if args.fast else PacePlan
    pace=plan_type(straight_pct=args.straight,corner_pct=args.corner,
                  speed30_mps=float(row["speed_mps"]),
                  cycle_s=float(data["ultrasonic"]["cycle_period_s"]),
                  read_p95_s=float(data["ultrasonic"]["read_ms_p95"])/1000.)
    tuning=AngledTuning()
    resolve_m1(data,tuning)
    print("PACED: provisional motion model, no camera. Original file unchanged.")
    print("Coast user correction: 30=0.37 mm, 80=2 mm, 100=2.5 mm.")
    print(f"Straight cap {pace.straight_pct:g}%, corner cap {pace.corner_pct:g}%; fast={args.fast}, acceleration={pace.accel_pct_s:g} pct/s.")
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
