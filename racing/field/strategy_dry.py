"""Stationary real-sensor shadow test. Never opens a motor or servo.

Uses the same camera worker, range reader, measured profile and independent
supervisor as field practice. All controller outputs are proposals only.
No command-derived movement is credited. A stationary test cannot validate
S-bend recognition, motion, or lap completion.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState
from racing.field import profiles
from racing.field.experiment import camera_perception, Lock, DEFAULT_BASE
from racing.field.hardware import open_hardware
from racing.field.hooks import RecordingSonar, sensor_columns, track_columns
from racing.field.recorder import RunRecorder, new_run_dir
from racing.field.race_session import CameraLogger, CameraGuidance
from racing.field.supervisor import SupervisedController, SupervisorStop
from racing.simulation.integrated_racing import IntegratedFusion, StrategyConfig
from racing.simulation.integrated_benchmark import CameraRequired


class DryEvaluator:
    def __init__(self, fusion, safety, cfg=StrategyConfig()):
        self.inner=IntegratedFusion(fusion,cfg)
        self.strategy=SupervisedController(self.inner,safety)
        self.baseline=SupervisedController(CameraRequired(fusion),safety)
        self.terminals={}
        self.steps=0
        self.compute_ms=[]
        self.intervals=[]
        self.last_at=None
        self.usable=0
        self.mode_counts=Counter()
        self.different=0
        self.dropped=0

    def summary(self):
        def p95(values):
            if not values:return None
            return sorted(values)[math.ceil(.95*len(values))-1]
        return dict(steps=self.steps, camera_usable_rate=self.usable/max(1,self.steps),
                    compute_ms_p95=p95(self.compute_ms), loop_ms_p95=p95(self.intervals),
                    steering_difference_ticks=self.different, rows_dropped=self.dropped,
                    modes=dict(self.mode_counts), terminals=dict(self.terminals))

    def step(self,sensors,track,now):
        self.steps+=1
        if self.last_at is not None:self.intervals.append((now-self.last_at)*1000)
        self.last_at=now
        if track.fresh(now,self.inner.p.camera.max_age_s) and track.confidence>=self.inner.p.camera.min_confidence:self.usable+=1
        self.inner.observe_raw(sensors,now)
        result={}
        for name,controller in (("baseline",self.baseline),("integrated",self.strategy)):
            if name in self.terminals:
                result[name]=dict(terminal=self.terminals[name],motor_pwm=0.,steering_rad=None)
                continue
            try:
                proposal=controller.step(sensors,track,now)
            except SupervisorStop as exc:
                self.terminals[name]=exc.reason
                result[name]=dict(terminal=exc.reason,motor_pwm=0.,steering_rad=None)
            else:
                result[name]=dict(motor_pwm=proposal.motor_pwm,steering_rad=proposal.steering_rad,
                                  mode=controller.debug.mode)
        self.mode_counts[result["integrated"].get("mode","SHADOW_TERMINAL")]+=1
        a,b=result["baseline"]["steering_rad"],result["integrated"]["steering_rad"]
        self.different+=int(a is not None and b is not None and abs(a-b)>.05)
        # Never feed proposed PWM back as motion in a stationary run.
        self.inner.record_applied(now,0.,0.)
        return dict(step=self.steps,now_s=now,**result,strategy=self.inner.report(),
                    actual_motor_duty_pct=0.,actuator_opened=False,stationary_only=True)


def collect(hw,rec,evaluator,guidance,seconds):
    if hw.car is not None:
        raise ValueError("sensor-only hardware required")
    clock=hw.clock
    names=("left","front","right")
    samples={n:RangeSample(clock(),RangeStatus.MISSING) for n in names}
    start=clock()
    i=0
    while clock()-start<seconds:
        name=names[i%3]
        samples[name]=hw.sonar.read(name)
        sensors=SensorData(*(samples[n] for n in names))
        track=guidance(clock(),sensors)
        now=clock()
        result=evaluator.step(sensors,track,now)
        compute_ms=(clock()-now)*1000
        evaluator.compute_ms.append(compute_ms)
        r=result["integrated"]
        logged=rec.log("control",controller="strategy_shadow",step=i+1,now_s=repr(now),
                mode=r.get("mode","SHADOW_TERMINAL"),stop_reason=r.get("terminal",""),
                motor_pwm=repr(r["motor_pwm"]),steering_rad="" if r["steering_rad"] is None else repr(r["steering_rad"]),
                compute_ms=round(compute_ms,4),detail=json.dumps(result,allow_nan=False),**sensor_columns(sensors),**track_columns(track))
        if logged is False:evaluator.dropped+=1
        i+=1
    return i


def dry_pass(end):
    # A sensor/compute health gate, never permission to move.
    d=end.get("diagnostics",{})
    return (end.get("reason")=="completed" and d.get("steps",0)>=10
            and d.get("camera_usable_rate",0)>=.9 and d.get("compute_ms_p95") is not None
            and d.get("compute_ms_p95")<=50 and d.get("loop_ms_p95") is not None
            and d.get("loop_ms_p95")<=250 and d.get("rows_dropped") == 0
            and d.get("steering_difference_ticks")==0 and not end.get("terminals")
            and end.get("camera",{}).get("thread_finished") and not end.get("camera",{}).get("error"))


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--measurements",type=Path,default=Path("config/field_measurements.json"))
    ap.add_argument("--config",type=Path)
    ap.add_argument("--seconds",type=float,default=10.)
    ap.add_argument("--out-base",type=Path,default=Path("logs/field"))
    args=ap.parse_args(argv)
    if not 0<args.seconds<=30:ap.error("seconds in (0,30]")
    raw=args.measurements.read_bytes()
    data=json.loads(raw)
    cfg=StrategyConfig(**json.loads(args.config.read_text())) if args.config else StrategyConfig()
    res=profiles.resolve(data,"slow-08")
    if res.blockers or res.supervisor is None:
        ap.error("existing slow-08 profile is not ready; no measurements will be changed: "+"; ".join(res.blockers))
    if res.duty_cap is None or res.duty_cap>30:
        ap.error("only the existing <=30% low-speed profile is supported")
    res.fusion.steering.lookahead_m=.55
    res.fusion.corner.side_near_m=.10
    perception=camera_perception(data,fixed_pitch=True)
    lock=Lock(DEFAULT_BASE)
    problem=lock.acquire()
    if problem:ap.error(problem)
    hw=rec=worker=None
    end={"reason":"not_started","actuator_opened":False}
    try:
        # No Car constructor, motor pins, servo pins, or drive calls.
        hw=open_hardware(False,dry=True,motor=False,camera=False,
                         sensors=("left","front","right"),hw=res.hw,
                         max_range_m=res.fusion.ultrasonic.max_range_m)
        if hw.car is not None:raise RuntimeError("unexpected actuator")
        run=new_run_dir(args.out_base,"strategy-shadow")
        rec=RunRecorder(run,clock=hw.clock,video=True,video_every=2,video_fps=15.,
                        metadata=dict(tool="strategy_dry",dry=True,stationary_only=True,
                                      actuator_opened=False,measurements_sha256=hashlib.sha256(raw).hexdigest(),
                                      fusion_params=asdict(res.fusion),supervisor_params=asdict(res.supervisor),
                                      strategy_config=asdict(cfg),perception_params=asdict(perception)))
        hw.sonar=RecordingSonar(hw.sonar,rec)
        def factory():
            from racing.course.line_tracing_low_mount import PiCam
            return PiCam()
        worker=CameraLogger(factory,rec,hw.clock)
        worker.perception,worker.fusion=perception,res.fusion
        guidance=CameraGuidance(worker,res.fusion.camera,True)
        evaluator=DryEvaluator(res.fusion,res.supervisor,cfg)
        rec.set_phase("STRATEGY_SHADOW")
        worker.start()
        if not worker.ready.wait(timeout=5.) or worker.error:
            raise RuntimeError("camera worker not ready")
        end.update(reason="completed",steps=collect(hw,rec,evaluator,guidance,args.seconds),
                   terminals=evaluator.terminals,guidance=guidance.summary(),diagnostics=evaluator.summary())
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
                        end["sensor_gate_pass"]=bool(dry_pass(end))
                        end["live_strategy_authorized"]=False
                        rec.close({"end":end})
                        print("log:",run)
                        print(json.dumps(end,allow_nan=False))
                finally:lock.release()
    return 0 if dry_pass(end) else 2


if __name__=="__main__":
    raise SystemExit(main())
