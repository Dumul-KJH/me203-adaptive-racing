"""Motor-free first-entry evidence collection, with operator-confirmed release.

This probe never opens a motor, servo or camera. It records the complete
arrival-time sequence, including TIMEOUT/INVALID, and stops at a paired
wall candidate. No metric map registration or automatic drive permission.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time

from racing.interfaces import RangeSample, RangeStatus, SensorData
from racing.field.segment_entry import EntrySync
from racing.field.segment_start import NAMES


def probe(sonar,clock,max_seconds=8.,ready_seconds=.65,echo=print):
    state=EntrySync(max_entry_s=max_seconds)
    samples={n:RangeSample(clock(),RangeStatus.MISSING) for n in NAMES}
    rows=[]; begin=clock(); released=False; i=0
    while clock()-begin<ready_seconds+max_seconds+.25:
        name=NAMES[i%3];i+=1
        samples[name]=sonar.read(name)
        now=clock()
        green=not released and now-begin>=ready_seconds and state.ready_pairs>=2
        released=released or green
        sensors=SensorData(*(samples[n] for n in NAMES))
        out=state.feed(sensors,now,green=green,gate_open=released)
        rows.append(dict(now_s=now,green=green,state=asdict(out),
                         samples={n:dict(captured_at_s=s.captured_at_s,status=s.status.value,
                                          distance_m=s.distance_m) for n,s in samples.items()}))
        if green:
            echo("RELEASE: gently push forward by hand; motor must remain disconnected.")
        if out.state in ("FAILED","SYNC_CANDIDATE"):
            break
        if not released and now-begin>2.:
            break
    return dict(schema=1,final_state=state.state,reason=state.reason,
                rows=rows,actuation_enabled=False,map_registered=False)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    ap.add_argument("--output",type=Path,required=True)
    ap.add_argument("--pc-fake",action="store_true")
    args=ap.parse_args(argv)
    if args.output.exists():
        ap.error("output exists")
    from racing.field.hardware import open_hardware
    kwargs={}
    if not args.pc_fake:
        from racing.field.angled_race import resolve_m1,AngledTuning
        from racing.field.angled_pace import corrected_copy
        _,hw,_,_=resolve_m1(corrected_copy(json.loads(args.measurements.read_text())),AngledTuning())
        kwargs["hw"]=hw
        print("Disconnect motor power. Keep the car stationary at the traffic-light start.")
        if input("Confirm entrance gate is open and path clear; type OPEN: ").strip()!="OPEN":
            return 1
    hw=open_hardware(args.pc_fake,dry=True,sensors=NAMES,motor=False,
                     camera=False,max_range_m=1.,**kwargs)
    try:
        result=probe(hw.sonar,hw.clock)
    finally:
        hw.close()
    result["pc_fake"]=args.pc_fake
    result["created_unix_s"]=time.time()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("x") as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print(result["final_state"],result["reason"],"saved:",args.output,flush=True)
    return 0 if result["final_state"]=="SYNC_CANDIDATE" else 2


if __name__=="__main__":
    raise SystemExit(main())
