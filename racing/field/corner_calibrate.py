"""Sensor-only manual corner approach calibration. Never opens a Car.

Mark stationary positions with Enter while moving the unpowered car by hand.
Record continuously between marks so transient directional cues are preserved.
The central ridge row is an image-space proxy, not a measured corner vertex.
"""
import argparse
from dataclasses import asdict
import csv
import hashlib
import json
import math
from pathlib import Path
from queue import Empty, Queue
from statistics import median
from threading import Thread

from racing.interfaces import RangeSample, RangeStatus, SensorData
from racing.field import profiles
from racing.field.experiment import camera_perception, Lock, DEFAULT_BASE
from racing.field.hardware import open_hardware
from racing.field.hooks import RecordingSonar, sensor_columns
from racing.field.recorder import RunRecorder, new_run_dir
from racing.field.race_session import CameraLogger


NAMES=("left","front","right")


def alignment(left,right,side_offset_m,width_min_m,width_max_m,target_cm,tolerance_cm):
    """Approximate lateral offset only in a straight, parallel corridor."""
    if left is None or right is None:
        return None,"UNKNOWN"
    width=left+right+2*side_offset_m
    if not width_min_m<=width<=width_max_m:
        return None,"NON_CORRIDOR"
    offset=(left-right)*50.
    error=offset-target_cm
    if abs(error)<=tolerance_cm:
        return offset,"OK"
    return offset,"MOVE LEFT" if error>0 else "MOVE RIGHT"


def live_position(samples,now,fusion,target_cm,tolerance_cm):
    values={n:samples[n].distance_m if samples[n].fresh(now,.15) else None for n in NAMES}
    offset,hint=alignment(values["left"],values["right"],
                         fusion.ultrasonic.side_sensor_offset_m,
                         fusion.track.width_min_m,fusion.track.width_max_m,
                         target_cm,tolerance_cm)
    def cm(value):
        return "--" if value is None else f"{100*value:.1f}"
    off="--" if offset is None else f"{offset:+.1f}"
    return (f"L={cm(values['left'])} F={cm(values['front'])} R={cm(values['right'])} cm"
            f" | offset={off} cm (right +) | target={target_cm:+.1f} | {hint}")


def summarize(rows, baseline, expected):
    usable=[r for r in rows if r["usable"]]
    valid=[r for r in usable if r["row"]>0]
    ys=[r["row"] for r in valid]
    both=[r["row"] for r in valid if r["bilateral"] and not r["direction"]]
    matching=[r for r in valid if r["direction"]==expected]
    result=dict(frames=len(rows),usable=len(usable),ridge_frames=len(valid),
                matching=len(matching),bilateral_frames=len(both),
                row_median=median(ys) if ys else None,
                row_min=min(ys) if ys else None,row_max=max(ys) if ys else None,
                bilateral_row_median=median(both) if len(both)>=3 else None,
                matching_row_median=median(r["row"] for r in matching) if matching else None)
    result["row_delta"]=result["row_median"]-baseline if baseline is not None and ys else None
    for n in NAMES:
        # One vote per distinct fresh echo, not per repeated camera frame.
        ranges={r[n+"_captured_at_s"]:float(r[n+"_m"]) for r in rows
                if r[n+"_status"]=="ok" and r[n+"_m"]!=""
                and 0<=r["now_s"]-float(r[n+"_captured_at_s"])<=.15}
        result[n+"_median_cm"]=100*median(ranges.values()) if ranges else None
        result[n+"_samples"]=len(ranges)
    l,r=result["left_median_cm"],result["right_median_cm"]
    result["offset_est_cm"]=(l-r)/2. if l is not None and r is not None else None
    return result


def parse_known_pose(mark):
    """Operator-measured rear-axle x/y in cm, heading left-positive in deg."""
    fields=mark.split()
    if len(fields)!=3:
        raise ValueError("enter x_cm y_cm heading_deg")
    x,y,h=map(float,fields)
    if not all(math.isfinite(v) for v in (x,y,h)) or not (
            -320<=x<=100 and -35<=y<=220 and -30<=h<=120):
        raise ValueError("pose outside C2 local audit bounds")
    return dict(x_m=x/100.,y_m=y/100.,yaw_rad=math.radians(h))


def read_marks(queue):
    while True:
        try:
            mark=input().strip()
        except EOFError:
            queue.put("q")
            return
        queue.put(mark)
        if mark.lower()=="q":
            return


def collect(hw,worker,rec,run,args):
    if hw.car is not None:
        raise RuntimeError("sensor-only hardware required")
    clock=hw.clock
    samples={n:RangeSample(clock(),RangeStatus.MISSING) for n in NAMES}
    marks=Queue()
    Thread(target=read_marks,args=(marks,),daemon=True).start()
    fields=["now_s","captured_at_s","station","usable","row","direction",
            "bilateral","left_span","right_span","confidence"]+[n+"_"+s for n in NAMES
            for s in ("status","m","captured_at_s")]
    baseline=None
    station=-1
    active=None
    results=[]
    last_stamp=None
    start=clock()
    i=0
    last_display=-float("inf")
    expected=-1 if args.corner==5 else 1
    if args.known_poses:
        print("C2 known-pose mode: x_cm y_cm heading_deg (rear axle, +x incoming, +y left).")
        print("Place and measure the car, type all three numbers, hold until MOVE. q=finish.",flush=True)
    else:
        print("Place car on straight before corner; Enter=mark stationary position; q=finish.")
        print("First mark is baseline (0 cm). Then move forward by %.1f cm per mark."%args.step_cm,flush=True)
    with (run/"camera_samples.csv").open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        writer.writeheader()
        while clock()-start<args.seconds:
            if worker.error:
                raise RuntimeError(worker.error)
            name=NAMES[i%3]
            samples[name]=hw.sonar.read(name)
            i+=1
            sensors=SensorData(*(samples[n] for n in NAMES))
            worker.sonar_snapshot=sensors
            now=clock()
            if now-last_display>=.35:
                status=live_position(samples,now,worker.fusion,args.offset_cm,args.tolerance_cm)
                print("\r"+status.ljust(110),end="",flush=True)
                last_display=now
            try:
                mark=marks.get_nowait()
            except Empty:
                mark=None
            if mark is not None:
                print(flush=True)
                if mark.lower()=="q":
                    break
                if active is not None:
                    print("Still sampling; wait for MOVE before the next mark.",flush=True)
                elif args.known_poses:
                    try:
                        pose=parse_known_pose(mark)
                    except ValueError as exc:
                        print("Invalid pose:",exc,flush=True)
                    else:
                        station+=1
                        active=dict(index=station,at=now+.25,rows=[],pose=pose)
                        rec.event("station_start",dict(index=station,now_s=now,
                                  sample_start_s=active["at"],pose=pose))
                        print("HOLD still until MOVE.",flush=True)
                elif mark:
                    print("Use Enter or q.",flush=True)
                else:
                    station+=1
                    active=dict(index=station,at=now,rows=[])
                    rec.event("station_start",dict(index=station,advance_cm=station*args.step_cm,now_s=now))
            latest=worker.latest
            if latest is not None:
                track=latest[0]
                if track.captured_at_s!=last_stamp:
                    last_stamp=track.captured_at_s
                    cue=getattr(track,"image_cue",None)
                    usable=(track.fresh(max(now,clock()),worker.fusion.camera.max_age_s)
                            and track.confidence>=worker.fusion.camera.min_confidence)
                    row=dict(now_s=now,captured_at_s=last_stamp,
                             station=active["index"] if active else "",
                             usable=int(usable),row=cue.center_row if cue else 0.,
                             direction=cue.direction if cue else 0,
                             bilateral=int(cue.bilateral) if cue else 0,
                             left_span=cue.left_span if cue else 0,
                             right_span=cue.right_span if cue else 0,
                             confidence=track.confidence,**sensor_columns(sensors))
                    writer.writerow(row)
                    if active is not None and last_stamp>=active["at"]:
                        active["rows"].append(row)
            if active is not None and now-active["at"]>=args.hold:
                result=summarize(active["rows"],baseline,expected)
                if station==0:
                    baseline=result["bilateral_row_median"]
                    if baseline is None:
                        print("WARNING: no stable bilateral baseline; repeat this run from a clear straight.",flush=True)
                    else:
                        result["row_delta"]=result["row_median"]-baseline
                result.update(index=station,baseline_row=baseline)
                if args.known_poses:
                    result.update(pose=active["pose"],sample_start_s=active["at"],
                                  sample_end_s=now,
                                  sample_quality=(result["usable"]>=5 and
                                      all(result[n+"_samples"]>=3 for n in ("left","right"))))
                else:
                    result["advance_cm"]=station*args.step_cm
                results.append(result)
                rec.event("station_result",result)
                (run/"stations.json").write_text(json.dumps(results,indent=2,allow_nan=False)+"\n")
                stream.flush()
                print("\n"+json.dumps(result,ensure_ascii=False),flush=True)
                if args.known_poses:
                    print("MOVE: place at next measured pose; type x_cm y_cm heading_deg, or q.",flush=True)
                else:
                    print("MOVE %.1f cm, stop, then press Enter. At the corner limit type q."%args.step_cm,flush=True)
                active=None
    if active is not None:
        rec.event("station_incomplete",dict(index=active["index"],frames=len(active["rows"])))
    return results


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--corner",type=int,choices=range(1,7),default=2)
    ap.add_argument("--known-poses",action="store_true",help="C2 operator-measured absolute rear-axle poses; no actuator")
    ap.add_argument("--condition",required=True,help="lighting/track/setup label")
    ap.add_argument("--step-cm",type=float,default=5.)
    ap.add_argument("--hold",type=float,default=1.)
    ap.add_argument("--offset-cm",type=float,default=4.,help="target right-positive offset for display only")
    ap.add_argument("--tolerance-cm",type=float,default=1.,help="alignment display tolerance")
    ap.add_argument("--seconds",type=float,default=120.)
    ap.add_argument("--measurements",type=Path,default=Path("config/field_target_tight.json"))
    ap.add_argument("--out-base",type=Path,default=Path("logs/field/corner_calibration"))
    args=ap.parse_args(argv)
    if not (1<=args.step_cm<=20 and .6<=args.hold<=3 and 5<=args.seconds<=300):
        ap.error("step-cm 1..20, hold .6..3 s, seconds 5..300")
    if not (-10<=args.offset_cm<=10 and .2<=args.tolerance_cm<=3):
        ap.error("offset-cm -10..10, tolerance-cm .2..3")
    if args.known_poses and args.corner!=2:
        ap.error("known-poses currently supports C2 only")
    raw=args.measurements.read_bytes()
    data=json.loads(raw)
    res=profiles.resolve(data,"target-100")
    if res.fusion.problems() or res.hw.problems(require_front=True):
        ap.error("invalid sensor/perception parameters")
    perception=camera_perception(data,fixed_pitch=True,sonar_fusion=True)
    lock=Lock(DEFAULT_BASE)
    problem=lock.acquire()
    if problem:ap.error(problem)
    hw=rec=worker=None
    end=dict(reason="not_started",actuator_opened=False)
    try:
        hw=open_hardware(False,dry=True,motor=False,camera=False,sensors=NAMES,
                         hw=res.hw,max_range_m=res.fusion.ultrasonic.max_range_m)
        if hw.car is not None:raise RuntimeError("unexpected actuator")
        run=new_run_dir(args.out_base,f"C{args.corner}")
        rec=RunRecorder(run,clock=hw.clock,video=True,video_every=2,video_fps=15.,
                        metadata=dict(tool="corner_calibrate",dry=True,actuator_opened=False,
                                      corner=args.corner,condition=args.condition,
                                      known_poses=args.known_poses,
                                      pose_convention="C2 incoming tangent origin; x forward, y left, yaw left positive; rear axle",
                                      step_cm=args.step_cm,hold_s=args.hold,
                                      target_offset_cm=args.offset_cm,tolerance_cm=args.tolerance_cm,
                                      frame_orientation="raw PiCam; pipeline rotates 180 deg",
                                      measurements_sha256=hashlib.sha256(raw).hexdigest(),
                                      fusion_params=asdict(res.fusion),perception_params=asdict(perception)))
        hw.sonar=RecordingSonar(hw.sonar,rec)
        def factory():
            from racing.course.line_tracing_low_mount import PiCam
            return PiCam()
        worker=CameraLogger(factory,rec,hw.clock)
        worker.perception,worker.fusion=perception,res.fusion
        worker.sonar_fusion=True
        worker.image_corner=True
        rec.set_phase("CORNER_CALIBRATION")
        worker.start()
        if not worker.ready.wait(timeout=5.) or worker.error:
            raise RuntimeError("camera worker not ready")
        end.update(reason="completed",stations=collect(hw,worker,rec,run,args))
    except KeyboardInterrupt:
        end["reason"]="ctrl-c"
    except Exception as exc:
        end["reason"]=f"error: {type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            if worker is not None:end["camera"]=worker.stop()
        finally:
            try:
                if hw is not None:hw.close()
            finally:
                try:
                    if rec is not None:
                        rec.close({"end":end})
                        print("log:",run)
                finally:lock.release()
    return 0 if end["reason"]=="completed" and end.get("stations") and end["camera"]["thread_finished"] and not end["camera"]["error"] else 2


if __name__=="__main__":
    raise SystemExit(main())
