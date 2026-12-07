"""Independent real-car trial from the traffic-light waiting pose.

No camera, light detection, gate detector or map-only clearance on hardware.
Baseline uses narrow first entry then existing V8. Optional raceline shadow
never controls motors; explicit experimental raceline profiles end on
any safety veto. Run on an empty track, with a human ready to cut power.
"""
import argparse
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import time

from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, STOP_REQUEST, TrackState
from racing.field.angled_race import AngledCalibration, AngledController, AngledSupervisor, AngledTuning, resolve_m1
from racing.field.angled_pace import FastPacePlan, SegmentFastPacePlan, PacedSupervisor, corrected_copy
from racing.field.segment_entry import EntrySync
from racing.field.segment_narrow_entry import NarrowEntryController, NARROW_RAW_MIN
from racing.field.supervisor import SupervisorStop
from racing.field.hardware import open_hardware
from racing.field.hooks import RecordingCarProxy, RecordingSonar, sensor_columns, servo_duty_fn
from racing.field.race_session import CommandAdapter
from racing.field.recorder import RunRecorder, new_run_dir
from racing.field.segment_hybrid import HybridControl

NAMES=("left","front","right")


class FieldController:
    def __init__(self,p,sp,pace,entry_only=False):
        self.entry=EntrySync()
        self.narrow=AngledSupervisor(NarrowEntryController(p),replace(sp,side_contact_m=NARROW_RAW_MIN))
        c=replace(AngledCalibration(),general_arc_relax_fraction=pace.arc_relax_fraction,
                  early_turn_enabled=True,early_turn_v2_enabled=bool(pace.early_turn_v2_enabled))
        self.normal=PacedSupervisor(AngledController(p,calibration=c),replace(sp),pace)
        self.entered=False
        self.entry_only=entry_only
        self.front_stop=sp.front_stop_m

    def step(self,sensors,now):
        if not self.entered:
            e=self.entry.feed(sensors,now)
            if e.state=="FAILED":
                raise SupervisorStop(e.reason)
            if e.state=="START_READY":
                return STOP_REQUEST,e.state,e.reason
            if e.state=="ENTRY_PAIR":
                # No synthetic clearance in the narrow entrance.
                f=sensors.front
                if not f.fresh(now,.18):
                    return STOP_REQUEST,e.state,"entry_front_unknown"
                if f.distance_m<=self.front_stop:
                    raise SupervisorStop("entry_front_clearance")
                cmd=self.narrow.step(sensors,TrackState(now),now)
                return cmd,e.state,self.narrow.debug.mode
            self.entered=True
            if self.entry_only:
                raise SupervisorStop("entry_open_confirmed")
        cmd=self.normal.step(sensors,TrackState(now),now)
        return cmd,"BASELINE_RACE",self.normal.debug.mode


def run(hw,rec,p,hwparams,sp,smap,pace,seconds,mode,shadow=None):
    car=RecordingCarProxy(hw.car,rec,servo_duty_fn(hw.fake)) if hw.car is not None else None
    sonar=RecordingSonar(hw.sonar,rec)
    # Avoid full-lock substitution for mapped raceline wheel angle.
    adapter=CommandAdapter(smap,hwparams,rec,mode not in ("raceline","segment"))
    base=FieldController(p,sp,pace,mode=="entry")
    hybrid=HybridControl(base,shadow,pace,p.vehicle.max_steering_rad,segment_only=mode=="segment") if mode in ("raceline","segment") else None
    now=hw.clock(); samples={n:RangeSample(now,RangeStatus.MISSING) for n in NAMES}
    previous_duty=previous_wheel=0.; last_tick=None; step=0; begin=now
    end="time_limit"; transitions=[]; last_state=None; shadow_failed=False
    rec.set_phase("RACE")
    z=SensorData(*(samples[n] for n in NAMES))
    try:
        while hw.clock()-begin<seconds:
            name=NAMES[step%3]
            samples[name]=sonar.read(name);now=hw.clock()
            z=SensorData(*(samples[n] for n in NAMES))
            if last_tick is not None and not 0<now-last_tick<=.15:
                raise SupervisorStop("field_loop_gap")
            last_tick=now
            compute=time.perf_counter()
            proposal=None
            if hybrid is not None:
                cmd,state,reason,proposal=hybrid.step(z,now,previous_duty,previous_wheel)
                shadow_failed=hybrid.shadow_disabled
            else:
                if shadow is not None and not shadow_failed:
                    try:
                        proposal=shadow.step(z,now,previous_duty,previous_wheel)
                    except Exception as exc:
                        shadow_failed=True
                        rec.event("shadow_exception",repr(exc))
                    if proposal is not None and proposal.state=="STOP":
                        shadow_failed=True
                cmd,state,reason=base.step(z,now)
            if not 0<=cmd.motor_pwm<=hwparams.max_duty/100.+1e-9:
                raise SupervisorStop("command_cap")
            elapsed=(time.perf_counter()-compute)*1000.
            if elapsed>50. or hw.clock()-now>.05:
                if car is not None:car.drive(0)
                rec.event("compute_overrun",dict(elapsed_ms=elapsed,wall_ms=(hw.clock()-now)*1000.,
                    map_ms=None if hybrid is None else hybrid.last_map_ms,
                    sonar_ms=None if hybrid is None else hybrid.last_sonar_ms,
                    proposed_duty=cmd.motor_pwm*100.,previous_duty=previous_duty,
                    **sensor_columns(z)))
                raise SupervisorStop("control_compute_overrun")
            steer,duty=adapter(cmd,p.vehicle.max_steering_rad)
            wheel,how=smap.wheel_angle(steer)
            if wheel is None or not math.isfinite(wheel):
                raise SupervisorStop("wheel_mapping_unknown")
            if car is not None:
                if duty<=0:car.drive(0)
                car.steer(steer)
                if duty>0:car.drive(duty)
            previous_duty=duty if car is not None and not car.dry else 0.
            previous_wheel=wheel if car is not None and not car.dry else 0.
            detail=dict(state=state,reason=reason,applied_duty=previous_duty,
                        mapped_wheel_rad=previous_wheel,shadow_state=None,shadow_reason=None)
            if hybrid is not None:
                detail.update(hybrid_source=reason,hybrid_map_reason=hybrid.last_map_reason,
                              hybrid_normal_started=hybrid.normal_started,
                              hybrid_map_disabled=hybrid.shadow_disabled,
                              hybrid_entry_corner_ready=shadow.field_corner_ready,
                              hybrid_entry_pair_count=shadow.entry.pair_count,
                              hybrid_sonar_mode=getattr(hybrid.normal.debug,"b_mode",None),
                              hybrid_sonar_turn_dir=getattr(hybrid.normal.debug,"turn_dir",0),
                              hybrid_sonar_pace_reason=getattr(hybrid.normal.debug,"pace_reason",None),
                              hybrid_base_duty=hybrid.last_base_duty,
                              corner_limits=getattr(hybrid.normal.debug,"corner_limits",""),
                              recenter_reason=getattr(hybrid.normal.debug,"recenter_reason",""),
                              corner_flow_detail=getattr(hybrid.normal.debug,"corner_flow_detail",""),
                              hybrid_map_cap=hybrid.last_map_cap,
                              hybrid_map_ms=hybrid.last_map_ms,
                              hybrid_sonar_ms=hybrid.last_sonar_ms,
                              segment_c6=getattr(hybrid.normal.inner,"_segment_c6",False),
                              segment_c6_relaxed=getattr(hybrid.normal.inner,"_segment_c6_relaxed",False))
            if proposal is not None:
                detail.update(shadow_state=proposal.state,shadow_reason=proposal.reason,
                              shadow_pwm=proposal.proposal.motor_pwm,shadow_steering=proposal.proposal.steering_rad,
                              shadow_guarded_pwm=proposal.guarded.motor_pwm,
                              localization_debug=getattr(shadow,"localization_debug",{}))
                if shadow.filter is not None:
                    report=shadow.filter.report([])
                    if report is not None:
                        detail.update(posterior_mean=report[0].tolist(),posterior_std=report[1].tolist())
            rec.log("control",controller=mode,step=step,now_s=now,mode=state,stop_reason=reason if duty<=0 else "",
                    motor_pwm=cmd.motor_pwm,steering_rad=cmd.steering_rad,compute_ms=elapsed,
                    detail=json.dumps(detail,allow_nan=False),**sensor_columns(z))
            if state!=last_state:
                transitions.append(state);last_state=state
                print("STATE",state,reason,flush=True)
            step+=1
    except SupervisorStop as exc:
        if car is not None:
            car.drive(0)
        end=exc.reason
        if hybrid is not None:
            rec.event("hybrid_terminal",dict(reason=end,previous_duty=previous_duty,
                previous_wheel=previous_wheel,entry_corner_ready=shadow.field_corner_ready,
                entry_pair_count=shadow.entry.pair_count,normal_started=hybrid.normal_started,
                sonar_mode=getattr(hybrid.normal.debug,"b_mode",None),
                sonar_turn_dir=getattr(hybrid.normal.debug,"turn_dir",0),
                map_reason=hybrid.last_map_reason,**sensor_columns(z)))
    except KeyboardInterrupt:
        end="ctrl-c"
    finally:
        if car is not None:car.drive(0)
    rec.event("field_end",dict(reason=end,transitions=transitions,steps=step))
    return dict(end_reason=end,transitions=transitions,steps=step,shadow_stopped=shadow_failed)


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode",choices=("entry","baseline","raceline","segment"),default="entry")
    ap.add_argument("--drive",action="store_true")
    ap.add_argument("--pc-fake",action="store_true")
    ap.add_argument("--shadow",action="store_true",help="log new estimator without applying its commands")
    ap.add_argument("--straight",type=int,choices=(30,40,50,60,70,80,90,100),default=30)
    ap.add_argument("--corner",type=int,choices=(25,30,35,40,45,50,55,60,70,80),default=25)
    ap.add_argument("--entry-cap",type=int,choices=(30,50,60,80),default=30)
    ap.add_argument("--seconds",type=float,default=12.)
    ap.add_argument("--accept-estimated",action="store_true")
    ap.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    ap.add_argument("--label",default="entry-test")
    ap.add_argument("--d2",action="store_true",help="experimental continuous corner flow")
    ap.add_argument("--d1",action="store_true",help="experimental age-aware approach and unified acceleration")
    ap.add_argument("--arc-relief",type=float,default=.12,help="ordinary bend relief .06..18, C6 unchanged")
    ap.add_argument("--approach-horizon",type=float,default=.18,help="front prediction horizon .12..30 seconds")
    ap.add_argument("--accel",type=float,default=150.,help="PWM percentage points per second, 1..150")
    args=ap.parse_args(argv)
    if args.d2:args.d1=True
    if (not .06<=args.arc_relief<=.18 or not .12<=args.approach_horizon<=.30
            or not 1<=args.accel<=150):
        ap.error("invalid D1 tuning envelope")
    if (args.d1 or args.arc_relief!=.12 or args.approach_horizon!=.18 or args.accel!=150) and args.mode!="segment":
        ap.error("D1 tuning requires segment mode")
    if not 1<=args.seconds<=120 or args.corner>args.straight:
        ap.error("invalid time or duty profile")
    high_segment=args.mode=="segment" and (args.d1 or args.straight>80 or args.corner>50)
    if args.mode!="segment" and (args.straight>80 or args.corner>50):
        ap.error("high caps require segment mode")
    if high_segment and not args.accept_estimated:
        ap.error("high segment caps require --accept-estimated")
    if args.mode=="entry" and (args.straight!=30 or args.corner!=25):
        ap.error("entry-only trials require 30/25")
    if args.entry_cap>args.straight or (args.mode not in ("raceline","segment") and args.entry_cap!=30):
        ap.error("entry cap must fit raceline profile")
    if args.mode=="raceline" and args.straight>30 and not args.accept_estimated:
        ap.error("experimental high-speed raceline requires --accept-estimated")
    if args.pc_fake and args.drive:ap.error("fake is dry only")
    if args.drive and args.straight>30 and not args.accept_estimated:
        ap.error("high speed requires --accept-estimated")
    data=corrected_copy(json.loads(args.measurements.read_text()))
    p,hwparams,sp,smap=resolve_m1(data,AngledTuning())
    row=next(r for r in data["motor"]["speed_table"] if r["duty_pct"]==30)
    plan_type=SegmentFastPacePlan if high_segment else FastPacePlan
    pace=plan_type(straight_pct=args.straight,corner_pct=args.corner,
        speed30_mps=float(row["speed_mps"]),cycle_s=float(data["ultrasonic"]["cycle_period_s"]),
        read_p95_s=float(data["ultrasonic"]["read_ms_p95"])/1000.,
        early_turn_enabled=1,early_turn_v2_enabled=0,
        exit_flow_enabled=0,adaptive_exit_enabled=0)
    if high_segment:
        pace=replace(pace,age_prediction=int(args.d1),corner_flow=int(args.d2),arc_relief=args.arc_relief,
                     approach_horizon_s=args.approach_horizon,accel_pct_s=args.accel)
    elif args.arc_relief!=.12 or args.approach_horizon!=.18 or args.accel!=150:
        ap.error("tuning requires --d1 or high segment caps")
    hwparams=replace(hwparams,max_duty=args.straight)
    shadow=None
    if args.mode=="segment":
        from racing.field.segment_runtime import EntryRacelineShadow
        shadow=EntryRacelineShadow(None,None,p,replace(sp),entry_cap=args.entry_cap,
                                  straight_cap=args.straight,corner_cap=args.corner,field_pace=pace)
        print("Segment sonar mode: no map or particle filter",flush=True)
    elif args.shadow or args.mode=="raceline":
        from racing.field.segment_runtime import EntryRacelineShadow
        from racing.simulation.segment_closed_loop import LocalMap, Reference
        from racing.simulation.measured_track import Dimensions
        from racing.simulation.segment_raceline import generate
        from racing.simulation.segment_timeout_guard import MapTimeoutGuard
        print("Preparing map before start (local hybrid)...",flush=True)
        dimensions=Dimensions(width=.42)
        model=LocalMap(dimensions)
        shadow=EntryRacelineShadow(model,Reference(generate(margin=.075)),p,replace(sp),
                                  entry_cap=args.entry_cap,straight_cap=args.straight,corner_cap=args.corner,
                                  field_pace=pace if args.mode=='raceline' else None,
                                  field_map_guard=MapTimeoutGuard(model,dimensions) if args.mode=='raceline' else None)
    print("Mode:",args.mode,"drive:",args.drive,"cap:",args.straight,args.corner,"entry:",args.entry_cap,flush=True)
    if args.drive:
        print("Empty track, entrance open, car stationary, operator ready at Ctrl+C / power switch.")
        if input("Type GO to start: ").strip()!="GO":return 1
    folder=new_run_dir(Path("logs/field"),"segment-"+args.label)
    hw=rec=None; result=dict(end_reason="exception")
    try:
        hw=open_hardware(args.pc_fake,dry=not args.drive,sensors=NAMES,camera=False,
                         motor=args.drive,max_range_m=1.,hw=hwparams)
        if hw.fake:hw.world.front_m=.95
        rec=RunRecorder(folder,metadata=dict(tool="segment_hybrid_local_trial",mode=args.mode,
                        dry=not args.drive,shadow=bool(shadow),pace=asdict(pace),
                        map_timeout_actuation=False,field_correlated_timeout=args.mode=='raceline',entry_cap=args.entry_cap,measurements=data),clock=hw.clock,video=False)
        print("LOG:",folder,flush=True)
        result=run(hw,rec,p,hwparams,sp,smap,pace,args.seconds,args.mode,shadow)
    finally:
        try:
            if hw is not None:hw.close()
        finally:
            if rec is not None:rec.close(result)
    print("END:",json.dumps(result),"LOG:",folder,flush=True)
    return 0 if result["end_reason"] in ("time_limit","ctrl-c","entry_open_confirmed") else 2


if __name__=="__main__":
    raise SystemExit(main())
