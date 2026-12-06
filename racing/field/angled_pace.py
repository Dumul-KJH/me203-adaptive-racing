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

    def step(self,sensors,track,now_s):
        p=self.pace
        c=self.inner.c
        dt=0. if self._pace_at is None else max(0.,now_s-self._pace_at)
        self._pace_at=now_s
        self._history=[(at,d) for at,d in self._history if now_s-at<=p.history_s]
        # Never use just the newly requested lower duty as current speed.
        recent=max([30.,self._applied_pct]+[d for _,d in self._history])
        self._pace_budget(recent)
        base=super().step(sensors,track,now_s)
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
    pace=PacePlan(straight_pct=args.straight,corner_pct=args.corner,
                  speed30_mps=float(row["speed_mps"]),
                  cycle_s=float(data["ultrasonic"]["cycle_period_s"]),
                  read_p95_s=float(data["ultrasonic"]["read_ms_p95"])/1000.)
    tuning=AngledTuning()
    resolve_m1(data,tuning)
    print("PACED: provisional motion model, no camera. Original file unchanged.")
    print("Coast user correction: 30=0.37 mm, 80=2 mm, 100=2.5 mm.")
    print(f"Straight cap {pace.straight_pct:g}%, corner cap {pace.corner_pct:g}%.")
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
    print("Start at 40/25. Increase only after repeatable clean laps and motion verification.")
    if input("Reposition at chosen start; type GO to move: ").strip()!="GO":
        return 1
    _,end=run_once(data,tuning,args.battery,args.seconds,False,args.label+"-drive",pace=pace)
    return 0 if end in ("max_run_s","ctrl-c") else 2


if __name__=="__main__":
    raise SystemExit(main())
