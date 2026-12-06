"""Motor-free stationary sonar registration for the physical exam start.

The nominal map is a closed corridor; the actual open-left start is NOT
represented. Capture it as evidence, never assert registration from it.
No motor, servo, camera, or drive command is created by this module.
"""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import statistics
import time

from racing.interfaces import RangeStatus

NAMES=("left","front","right")


def collect(sonar,clock,count=18):
    if not 6<=count<=60:
        raise ValueError("samples per channel must be 6..60")
    rows=[]; last={}
    for _ in range(count):
        for name in NAMES:
            sample=sonar.read(name)
            now=clock()
            stamp=sample.captured_at_s
            if not math.isfinite(stamp) or stamp<=last.get(name,-math.inf) or stamp>now:
                raise ValueError("invalid sonar chronology: "+name)
            last[name]=stamp
            rows.append(dict(channel=name,captured_at_s=stamp,received_at_s=now,
                             status=sample.status.value,distance_m=sample.distance_m))
    return rows


def summarize(rows,station):
    if station not in ("exam-open","paired-anchor"):
        raise ValueError("unknown station")
    report={}
    for name in NAMES:
        group=[r for r in rows if r["channel"]==name]
        values=[r["distance_m"] for r in group if r["status"]=="ok"
                and r["distance_m"] is not None and .02<=r["distance_m"]<=1.]
        med=statistics.median(values) if values else None
        report[name]=dict(total=len(group),valid=len(values),
                          median_m=med,
                          mad_m=statistics.median(abs(v-med) for v in values) if values else None,
                          min_m=min(values) if values else None,
                          max_m=max(values) if values else None,
                          timeouts=sum(r["status"]=="timeout" for r in group))
    def wall(name):
        a=report[name]
        return (a["total"]>=6 and a["valid"]/a["total"]>=.8
                and .09<=a["median_m"]<=.30 and a["mad_m"]<=.015)
    close=any(a["min_m"] is not None and a["min_m"]<(.15 if name=="front" else .05)
              for name,a in report.items())
    if close:
        status="close_return_reposition"
    elif station=="exam-open":
        # No evidence from a timeout alone that an open corridor is safe.
        status="open_start_capture_only" if wall("right") else "right_wall_unstable"
    elif wall("left") and wall("right"):
        status="paired_echoes_stable"
    else:
        status="paired_echoes_unstable"
    return dict(station=station,status=status,channels=report,
                map_registered=False,actuation_enabled=False,
                start_authorized=False)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--station",choices=("exam-open","paired-anchor"),required=True)
    ap.add_argument("--output",type=Path,required=True)
    ap.add_argument("--samples",type=int,default=18)
    ap.add_argument("--anchor-s-m",type=float,help="operator-measured rear-axle progress from the C6 exit tangent, not guessed")
    ap.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    ap.add_argument("--pc-fake",action="store_true")
    args=ap.parse_args(argv)
    if not 6<=args.samples<=60:
        ap.error("samples per channel must be 6..60")
    if args.anchor_s_m is not None and (args.station!="paired-anchor" or
            not math.isfinite(args.anchor_s_m) or not 0<=args.anchor_s_m<=.780):
        ap.error("anchor progress only for registered top straight, 0..0.780 m")
    if args.output.exists():
        ap.error("output already exists")
    from racing.field.hardware import open_hardware
    kwargs={}
    if not args.pc_fake:
        from racing.field.angled_race import resolve_m1, AngledTuning, AngledCalibration
        from racing.field.angled_pace import corrected_copy
        data=corrected_copy(json.loads(args.measurements.read_text()))
        _,hw,_,_=resolve_m1(data,AngledTuning())
        kwargs["hw"]=hw
        calibration=asdict(AngledCalibration())
    else:
        calibration=None
    print("Motor-free capture. Keep car stationary and aligned with course; disconnect motor power.",flush=True)
    hw=open_hardware(args.pc_fake,dry=True,sensors=NAMES,camera=False,
                     motor=False,max_range_m=1.,**kwargs)
    try:
        rows=collect(hw.sonar,hw.clock,args.samples)
    finally:
        hw.close()
    report=summarize(rows,args.station)
    result=dict(schema=1,created_unix_s=time.time(),pc_fake=args.pc_fake,
                operator_anchor_s_m=args.anchor_s_m,calibration=calibration,
                report=report,rows=rows)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("x") as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2,allow_nan=False))
    print("saved:",args.output,flush=True)
    return 0


if __name__=="__main__":
    raise SystemExit(main())
