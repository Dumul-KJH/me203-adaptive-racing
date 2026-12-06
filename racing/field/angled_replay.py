"""Replay only the connector-repaired 2026-12-06 static calibration logs.

No GPIO imports or hardware opening. Preserves per-sensor acquisition times.
A raw value beyond the real race reader's 1 m cap is replayed as TIMEOUT.
This checks stationary input behavior, not moving-car performance.
"""
import argparse
import csv
import json
import statistics
from collections import Counter
from pathlib import Path

from racing.field.angled_race import AngledController,AngledSupervisor,AngledTuning,resolve_m1
from racing.field.supervisor import SupervisorStop
from racing.interfaces import RangeSample,RangeStatus,SensorData,TrackState


RUNS = (
    ("20261206_203047_angled-center",0),
    ("20261206_203111_angled-left5",-1),
    ("20261206_203139_angled-right5",1),
)


def replay(path,p,sp,tuning,expected):
    with path.open(newline="") as f:
        rows=list(csv.DictReader(f))
    if len(rows)<100:
        raise ValueError("insufficient rows: "+str(path))
    inner=AngledController(p,tuning=tuning)
    controller=AngledSupervisor(inner,sp)
    start=float(rows[0]["captured_at_s"])
    samples={name:RangeSample(start,RangeStatus.MISSING) for name in ("left","front","right")}
    active=[]
    modes=Counter()
    clipped=0
    end="complete"
    for row in rows:
        name=row["sensor"]
        at=float(row["captured_at_s"])
        now=float(row["read_end_s"])
        status=RangeStatus(row["status"])
        distance=float(row["distance_m"]) if status==RangeStatus.OK else None
        if distance is not None and distance>1.:
            status,distance=RangeStatus.TIMEOUT,None
            clipped+=1
        samples[name]=RangeSample(at,status,distance)
        s=SensorData(samples["left"],samples["front"],samples["right"])
        try:
            cmd=controller.step(s,TrackState(now),now)
        except SupervisorStop as exc:
            end="supervisor: "+exc.reason
            break
        if now-start>=.5:
            active.append((cmd.motor_pwm,cmd.steering_rad))
            modes[controller.debug.mode]+=1
    n=len(active)
    positive=sum(pwm>0 for pwm,_ in active)/max(1,n)
    median=statistics.median([steer for _,steer in active]) if n else None
    direction=(sum(expected*steer>0 for _,steer in active)/max(1,n)) if expected else None
    passed=(end=="complete" and n>=100 and positive>=.95 and
            modes["ANGLED_PAIR"]/max(1,n)>=.8 and
            (max(abs(steer) for _,steer in active)<=.15 if expected==0 else direction>=.95))
    return dict(pass_=passed,end=end,samples=len(rows),steady_steps=n,
                positive_command_rate=round(positive,4),median_steering_rad=median,
                direction_rate=direction,range_clipped=clipped,modes=dict(modes))


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,default=Path("logs/field"))
    ap.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    args=ap.parse_args(argv)
    data=json.loads(args.measurements.read_text())
    t=AngledTuning()
    p,_,sp,_=resolve_m1(data,t)
    passed=True
    for label,expected in RUNS:
        result=replay(args.root/label/"ultrasonic.csv",p,sp,t,expected)
        print(label,json.dumps(result),flush=True)
        passed=passed and result["pass_"]
    print("STATIC REPLAY","PASS" if passed else "FAIL")
    return 0 if passed else 2


if __name__=="__main__":
    raise SystemExit(main())
