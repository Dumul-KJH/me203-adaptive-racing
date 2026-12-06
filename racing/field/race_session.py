"""One recorded practice race with B's race() loop, the supervisor and the measured steering map.

B's run_course.race() is used unchanged: it reads one ultrasonic per step,
calls controller.step(), maps the command with ``to_car_command`` and drives
``Car``. Here, only for the duration of the run:
    * the controller is SupervisedController(FusionController(profile params)),
      wrapped by the field recorder (control.csv incl. B's and the supervisor's debug),
    * ``run_course.to_car_command`` is replaced by CommandAdapter: the per-side
      steering map and the profile's duty cap (logged in command.csv),
    * the camera (if wanted) is recorded by ONE background thread into the run's
      video; optional camera guidance uses the same single background owner.
"""
import os
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from racing.field.hooks import RecordingSonar, patched, recording_controller_class
from racing.field.supervisor import SupervisedController, SupervisorStop


class CommandAdapter:
    """ControlCommand -> (Car.steer, duty %) like run_course.to_car_command, per side, logged."""

    def __init__(self, steering_map, hw, recorder, full_lock_at_max: bool = True, mapped_observer=None):
        self.map, self.hw, self.rec, self.full_lock = steering_map, hw, recorder, full_lock_at_max
        self.calls = 0
        self.mapped_observer = mapped_observer

    def __call__(self, cmd, max_steering_rad, hw=None):
        hw = hw or self.hw
        car_steer, info = self.map.to_car_steer(cmd.steering_rad, max_steering_rad, self.full_lock)
        servo = self.map.servo
        if cmd.motor_pwm <= 0:
            requested = duty = 0.0
        else:
            requested = cmd.motor_pwm * hw.duty_per_command
            duty = min(max(requested, hw.min_moving_duty), hw.max_duty)
        wheel, provenance = self.map.wheel_angle(car_steer)
        self.calls += 1
        self.rec.log("command", motor_pwm=repr(float(cmd.motor_pwm)), steering_rad=repr(float(cmd.steering_rad)),
                     car_steer=round(car_steer, 4), side=info["side"], steer_saturated=int(info["saturated"]),
                     full_lock=int(info["full_lock"]),
                     servo_requested_deg=round(servo.requested(car_steer), 2),
                     servo_applied_deg=round(servo.applied(car_steer), 2),
                     servo_clipped=int(servo.clipped(car_steer)),
                     wheel_expected_rad="" if wheel is None else round(wheel, 4), wheel_provenance=provenance,
                     duty_requested=round(requested, 2), duty_applied=round(duty, 2),
                     duty_floor_raised=int(0 < requested < hw.min_moving_duty),
                     duty_capped=int(requested > hw.max_duty))
        if self.mapped_observer is not None:
            self.mapped_observer(self.rec.clock(), duty, wheel)
        return car_steer, duty


class CameraLogger:
    """Single background camera owner; optionally publishes perception snapshots."""

    def __init__(self, open_camera: Callable, recorder, clock: Callable[[], float] = time.monotonic):
        self.open_camera, self.rec, self.clock = open_camera, recorder, clock
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.frames = 0
        self.error: Optional[str] = None
        self.perception = None
        self.fusion = None
        self.sonar_fusion = False
        self.image_corner = False
        self.sonar_snapshot = None  # immutable SensorData; main loop publishes
        self.latest = None  # immutable (TrackState, debug fields) snapshot
        self.ready = threading.Event()

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="camera-logger", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        cam = None
        try:
            cam = self.open_camera()
            self.rec.event("camera_open", {"class": type(cam).__name__})
            if self.perception is not None:
                from racing.fusion.run_course import RacingCamera, _prepare_for
                from racing.fusion.perception import WallPerception
                from racing.fusion.params import BoundaryParams
                perception_cls = WallPerception
                if self.sonar_fusion:
                    from racing.field.camera_fusion import GuardedWallPerception
                    perception_cls = GuardedWallPerception
                pipeline = RacingCamera(lambda: frame, _prepare_for(self.perception),
                                        perception_cls(self.perception, self.fusion), BoundaryParams(),
                                        clock=lambda: captured)
                # Field-only experimental boundary; leave B's official runner unchanged.
                from racing.field.camera_boundary import extract_boundary
                pipeline._extract = extract_boundary
                image_cue=None
                if self.image_corner:
                    from racing.field.image_corner import ImageCornerTracker, with_image_cue
                    tracker=ImageCornerTracker()
                    def image_extract(image, params):
                        nonlocal image_cue
                        cols=extract_boundary(image,params)
                        image_cue=tracker.update(cols,image.shape[1],image.shape[0],captured)
                        return cols
                    pipeline._extract=image_extract
                self.rec.event("camera_boundary", {"mode": "coherent_edge_v1", "experimental": True})
            while not self._stop.is_set():
                start = self.clock()
                frame = cam.read()
                captured = self.clock()
                if frame is None:
                    continue
                self.frames += 1
                self.rec.frame(frame, self.frames, start, captured)
                if self.perception is not None:
                    snapshot = None
                    if self.sonar_fusion:
                        from racing.field.camera_fusion import calibration_snapshot
                        snapshot = calibration_snapshot(self.sonar_snapshot,captured)
                    track = pipeline(captured, snapshot)
                    if self.image_corner and image_cue is not None:
                        track=with_image_cue(track,image_cue,pipeline.perception.debug.mode)
                        self.rec.event("image_corner",dict(
                            captured_at_s=captured,direction=image_cue.direction,
                            bilateral=image_cue.bilateral,left_span=image_cue.left_span,
                            right_span=image_cue.right_span,center_row=image_cue.center_row))
                    if self.sonar_fusion and self.frames % 5 == 0:
                        d = pipeline.perception.debug
                        self.rec.event("camera_sonar_fusion",dict(
                            captured_at_s=captured,mode=d.mode,pitch_source=d.pitch_source,
                            pitch_rad=d.pitch_rad,roll_rad=d.roll_rad,height_m=d.height_m,
                            calibrated=d.calibrated,camera_front_m=d.front_range_m,
                            sonar_front_m=None if snapshot is None else snapshot.front.distance_m,
                            sonar_left_m=None if snapshot is None else snapshot.left.distance_m,
                            sonar_right_m=None if snapshot is None else snapshot.right.distance_m))
                    self.latest = (track, tuple(pipeline.log_fields()))
                    self.ready.set()
        except Exception as error:                     # guidance consumer detects worker failure
            self.error = f"{type(error).__name__}: {error}"
            self.rec.event("camera_error", self.error)
        finally:
            self.ready.set()
            if cam is not None:
                try:
                    cam.close()
                except Exception as error:
                    self.error = self.error or f"close: {error}"
                    self.rec.event("camera_error", self.error)

    def stop(self) -> dict:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        out = {"frames": self.frames, "error": self.error,
               "thread_finished": self._thread is None or not self._thread.is_alive()}
        self.rec.event("camera_stop", out)
        return out


class CameraGuidance:
    """Nonblocking latest perception result; loss of camera guidance stops live practice."""

    def __init__(self, worker, params, dry):
        self.worker, self.params, self.dry = worker, params, dry
        self.steps = self.usable = 0
        self.fields = ("",) * 6

    def __call__(self, now, sensors):
        from racing.interfaces import TrackState
        self.steps += 1
        if getattr(self.worker,"sonar_fusion",False):
            self.worker.sonar_snapshot = sensors
        latest = self.worker.latest
        if latest is not None and not self.worker.error:
            track, self.fields = latest
            if (track.fresh(max(now, self.worker.clock()), self.params.max_age_s)
                    and track.confidence >= self.params.min_confidence):
                self.usable += 1
                return track
        if not self.dry:
            raise SupervisorStop("CAMERA_GUIDANCE_LOST")
        return TrackState(now)

    def log_fields(self):
        return self.fields

    def summary(self):
        return {"steps": self.steps, "usable": self.usable,
                "usable_rate": self.usable / max(1, self.steps)}


def run_race(hardware, resolved, rec, run_dir: Path, dry: bool, max_run_s: float,
             camera_factory: Optional[Callable] = None, echo=print, full_lock_at_max: bool = True,
             perception=None, strategy_shadow=False, first_corner_trial=False) -> dict:
    """Run B's race() once with the supervisor; returns how it ended. Motor 0 on every exit."""
    from racing.fusion import run_course as rc
    from racing.fusion.controller import FusionController
    clock = hardware.clock
    shadow = None
    trial = None
    if first_corner_trial:
        if (dry or strategy_shadow or perception is None or hardware.fake
                or resolved.profile.name != "slow-08" or resolved.hw.max_duty > 30
                or not 0 < max_run_s <= 8):
            raise ValueError("C1 trial requires real camera, slow-08 <=30%, <=8s, no shadow")
        from racing.field.first_corner_trial import FirstCornerTrial
        trial = FirstCornerTrial(resolved.fusion, rec)
    if strategy_shadow:
        if perception is None or resolved.profile.name != "slow-08" or resolved.hw.max_duty > 30:
            raise ValueError("strategy shadow requires camera guidance and measured slow-08 <=30%")
        from racing.field.strategy_shadow import StrategyShadow
        shadow = StrategyShadow(resolved.fusion, resolved.supervisor, rec, dry)
    controller_cls = recording_controller_class(SupervisedController, rec, "supervised", clock)
    version = os.environ.get("ME203_SIDE_TURN")
    hybrid = version in ("3", "4", "5")
    if resolved.profile.name.startswith("target-") and version != "5":
        raise ValueError("target profile requires ME203_SIDE_TURN=5")
    if hybrid and (perception is None or trial is not None or shadow is not None):
        raise ValueError("V3/V4/target requires camera control without trial or shadow")
    if version == "4" and resolved.hw.max_duty > 30:
        raise ValueError("V4 is a low-speed C6 trial; requires measured cap <=30%")
    if perception is not None and not dry and not hybrid:
        class RequiredCameraController(controller_cls):
            def step(self, sensors, track, now_s):
                command = super().step(sensors, track, now_s)
                if not self.inner.debug.camera_ok:
                    raise SupervisorStop("CAMERA_GUIDANCE_UNUSABLE")
                return command
        controller_cls = RequiredCameraController
    if shadow is not None:
        class ObservedController(controller_cls):
            def reset(self):
                super().reset()
                shadow.reset()

            def step(self, sensors, track, now_s):
                baseline = super().step(sensors, track, now_s)
                shadow.compare(sensors, track, now_s, baseline)
                return baseline
        controller_cls = ObservedController
    if trial is not None:
        class RawTrialController(controller_cls):
            def step(self, sensors, track, now_s):
                trial.observe_raw(sensors, now_s)
                command = super().step(sensors, track, now_s)
                if trial.intervened and command.motor_pwm <= 0:
                    trial.stop("supervised_stop_" + (self.debug.stop_reason or self.debug.mode))
                return command
        controller_cls = RawTrialController
    if hybrid:
        if version == "5":
            from racing.field.target_race import TargetRace
            if os.environ.get("ME203_TARGET_TUNE_FILE"):
                from racing.field.target_tune import TunedTargetRace, load_tuning
                from dataclasses import asdict
                tuning = load_tuning(os.environ["ME203_TARGET_TUNE_FILE"])
                if tuning.priority_control:
                    from racing.field.priority_race import PriorityRace
                    inner=PriorityRace(resolved.fusion,resolved.hw.max_duty,tuning,resolved.speed_table)
                else:
                    inner = TunedTargetRace(resolved.fusion, resolved.speed_table, resolved.hw.max_duty, tuning)
                rec.event("target_tuning", asdict(tuning))
                echo("Target tuning: " + str(asdict(tuning)))
            else:
                inner = TargetRace(resolved.fusion, resolved.speed_table, resolved.hw.max_duty)
        elif version == "4":
            from racing.field.side_turn_v4 import SideTurnV4
            inner = SideTurnV4(resolved.fusion, resolved.hw.max_duty / resolved.hw.duty_per_command)
        else:
            from racing.field.side_turn_v3 import SideTurnV3
            inner = SideTurnV3(resolved.fusion, resolved.hw.max_duty / resolved.hw.duty_per_command)
        rec.event("side_turn_experiment", {"enabled": True, "version": version})
    elif os.environ.get("ME203_SIDE_TURN") in ("1", "2"):
        if perception is not None or trial is not None or shadow is not None:
            raise ValueError("side-turn field test requires ultrasonic-only mode")
        version = os.environ["ME203_SIDE_TURN"]
        if version == "2":
            from racing.field.side_turn_v2 import SideTurnV2
            inner = SideTurnV2(resolved.fusion)
        else:
            from racing.field.side_turn import SideTurnFusion
            inner = SideTurnFusion(resolved.fusion)
        rec.event("side_turn_experiment", {"enabled": True, "version": version})
    else:
        inner = trial if trial is not None else FusionController(resolved.fusion)
    if getattr(inner,"course_prior",None) is not None:
        rec.event("course_prior_start",{"corner":inner.course_prior.corner,
                                        "expected":inner.course_prior.expected})
        class CourseObservedController(controller_cls):
            def reset(self):
                super().reset()
                self._course_report=None
                self._camera_corner_report=None

            def step(self,sensors,track,now_s):
                command=super().step(sensors,track,now_s)
                # Dry mode never advances the course on simulated commands.
                if not dry:
                    self.inner.observe_course(sensors,now_s,command,self.debug)
                p=self.inner.course_prior
                report=(*p.state(),self.inner.course_cue_rejected)
                if report!=self._course_report:
                    rec.event("course_prior",dict(now_s=now_s,corner=p.corner,
                              expected=p.expected,active=p.active,reason=p.reason,
                              rejected=self.inner.course_cue_rejected))
                    self._course_report=report
                if getattr(self.inner.tune,"camera_corner_control",False):
                    applied=self.inner.camera_corner_applied and command.motor_pwm>0
                    stage=self.inner._camera_corner_control.stage
                    state=(applied,self.debug.mode,stage)
                    if applied or self.inner.race_line_target or state!=self._camera_corner_report:
                        cue=getattr(track,"image_cue",None)
                        rec.event("camera_corner_control",dict(
                            now_s=now_s,corner=p.corner,expected=p.expected,
                            cue=None if cue is None else cue.direction,
                            selected=applied,mode=self.debug.mode,stage=stage,
                            outside_target_m=self.inner.race_line_target,
                            camera_requested_rad=self.inner.camera_corner_requested,
                            steering_rad=command.steering_rad,motor_pwm=command.motor_pwm))
                    self._camera_corner_report=state
                return command
        controller_cls=CourseObservedController
    if getattr(getattr(inner,"tune",None),"priority_control",False):
        class PriorityObservedController(controller_cls):
            def step(self,sensors,track,now_s):
                command=super().step(sensors,track,now_s)
                self.inner.observe_supervised(command,self.debug,now_s,dry)
                rec.event("priority_control",dict(now_s=now_s,corner=self.inner.corner,
                    phase=self.inner.phase,source=self.inner.source,
                    cue=self.inner.cue_direction,armed_direction=self.inner.armed_direction,
                    front_m=self.inner.front_m,side_left_m=self.inner.left_m,
                    side_right_m=self.inner.right_m,target_offset_m=self.inner.target_offset,
                    requested_rad=self.inner.requested,opening_seen=self.inner.opening_seen,
                    exit_evidence=self.inner.exit_evidence,exit_count=self.inner.exit_count,
                    turn_yaw_est_rad=self.inner.turn_yaw,straight_frames=self.inner.straight_frames,
                    turn_drive_s=self.inner.turn_drive_s,turn_drive_target_s=self.inner.tune.turn_drive_s,
                    turn_progress_peak_rad=self.inner.turn_progress_peak,
                    turn_row_peak_px=self.inner.turn_row_peak,
                    ridge_exit_frames=self.inner.ridge_exit_frames,
                    perception_mode=getattr(track,"perception_mode",""),
                    path_steer_rad=self.inner.path_steer_rad,
                    path_entry_count=self.inner.path_entry_count,
                    approach_weight=self.inner.approach_weight,
                    approach_target_rad=self.inner.approach_target,
                    early_bend_count=self.inner.early_bend_count,
                    early_bend_target_rad=self.inner.early_bend_target,
                    s_continuity_rejected=self.inner.s_continuity_rejected,
                    unified_source=self.inner.unified_source,
                    unified_points=self.inner.unified_plan.points if self.inner.unified_plan else (),
                    unified_steering_rad=self.inner.unified_plan.steering if self.inner.unified_plan else None,
                    unified_near_curvature=self.inner.unified_plan.near_curvature if self.inner.unified_plan else None,
                    unified_far_curvature=self.inner.unified_plan.far_curvature if self.inner.unified_plan else None,
                    unified_error_m=self.inner.unified_plan.error_m if self.inner.unified_plan else None,
                    unified_override=(abs(command.steering_rad-self.inner.unified_plan.steering)>1e-8
                                      if self.inner.unified_plan else False),
                    path_strong_bend=self.inner.path_strong_bend,
                    s_left_seen=self.inner.s_left_seen,s_right_seen=self.inner.s_right_seen,
                    s_left_frames=self.inner.s_left_frames,s_right_frames=self.inner.s_right_frames,
                    s_probe_at=self.inner.s_probe_at,
                    s_probe_frames=self.inner.s_probe_frames,s_probe_pairs=self.inner.s_probe_pairs,
                    s_loss_direction=self.inner.s_loss_direction,s_loss_frames=self.inner.s_loss_frames,
                    s_loss_bound_m=self.inner.s_loss_bound,
                    s_path_direction=self.inner.s_path_direction,
                    s_path_reverse_frames=self.inner.s_path_reverse_frames,
                    s_plan_stamp=self.inner.s_plan_stamp if self.inner.s_plan is not None else None,
                    s_plan_points=self.inner.s_plan.points if self.inner.s_plan is not None else (),
                    s_plan_near_curvature=self.inner.s_plan.near_curvature if self.inner.s_plan is not None else None,
                    s_plan_far_curvature=self.inner.s_plan.far_curvature if self.inner.s_plan is not None else None,
                    s_plan_error_m=self.inner.s_plan.error_m if self.inner.s_plan is not None else None,
                    turn_feedforward_rad=self.inner.turn_feedforward,
                    turn_feedback_rad=self.inner.turn_feedback,
                    camera_row_px=self.inner.camera_row,
                    camera_row_count=self.inner.row_count,
                    camera_gate_failure=self.inner.gate_failure,
                    wall_guard_left=self.inner.guard_left.active,
                    wall_guard_right=self.inner.guard_right.active,
                    wall_contact_left=self.inner.guard_left.contact,
                    wall_contact_right=self.inner.guard_right.contact,
                    mode=self.debug.mode,motor_pwm=command.motor_pwm,
                    steering_rad=command.steering_rad))
                return command
        controller_cls=PriorityObservedController
    controller = controller_cls(inner, resolved.supervisor)
    adapter = CommandAdapter(resolved.steering_map, resolved.hw, rec, full_lock_at_max,
                             mapped_observer=inner.mapped if version == "5" and not dry else
                             trial.mapped if trial is not None else
                             shadow.mapped if shadow is not None else None)
    sonar = hardware.sonar if isinstance(hardware.sonar, RecordingSonar) else RecordingSonar(hardware.sonar, rec)
    camera = CameraLogger(camera_factory, rec, clock) if camera_factory is not None else None
    if perception is not None and camera is None:
        raise ValueError("camera guidance requires a camera factory")
    guidance = None
    if perception is not None:
        camera.perception, camera.fusion = perception, resolved.fusion
        camera.sonar_fusion = bool(getattr(getattr(inner,"tune",None),"camera_sonar_fusion",False))
        camera.image_corner = bool(getattr(getattr(inner,"tune",None),"image_corner",False))
        guidance = CameraGuidance(camera, resolved.fusion.camera, dry or hybrid)
    end = {"end_reason": "max_run_s", "dry": dry}
    rec.set_phase("RACE")
    rec.event("race_start", {"dry": dry, "max_run_s": max_run_s, "profile": resolved.profile.name})
    try:
        if camera is not None:
            camera.start()
        if guidance is not None:
            hardware.car.drive(0)
            camera.ready.wait(timeout=5.0)
            echo("Camera assist enabled (V2 fallback on loss)." if hybrid else
                 "Camera guidance enabled (background perception; live loss stops the run).")
        with patched(rc, to_car_command=adapter):
            rc.race(hardware.car, dry, sonar, controller, resolved.hw, max_run_s, clock=clock, camera=guidance,
                    log_path=Path(run_dir) / "b" / "race.csv", echo=echo, recorder=None)
    except SupervisorStop as stop:
        end["end_reason"] = "supervisor: " + stop.reason
        echo(f"Supervisor stopped the run: {stop.reason}")
    except KeyboardInterrupt:
        end["end_reason"] = "ctrl-c"
        echo("\nCtrl+C: motor 0")
    except Exception as error:
        end["end_reason"] = f"exception: {type(error).__name__}: {error}"
        rec.event("exception", end["end_reason"])
        raise
    finally:
        try:
            hardware.car.drive(0)
        finally:
            if camera is not None:
                end["camera"] = camera.stop()
            if guidance is not None:
                end["camera_guidance"] = guidance.summary()
                echo("Camera guidance: " + str(end["camera_guidance"]))
            end["supervisor_counts"] = dict(controller.counts)
            end["commands"] = adapter.calls
            if shadow is not None:
                end["strategy_shadow"] = shadow.summary()
            if trial is not None:
                end["first_corner_trial"] = trial.summary()
            rec.event("race_end", end)
    return end
