"""Recording wrappers around the existing hardware and controller classes.

Nothing here re-implements a driver. Each wrapper subclasses or wraps B's
class, calls it unchanged and records what went in and what came out:

    line.Car            -> actuator.csv (servo angle / duty actually applied),
                           events.csv car_open (servo centre / range in use)
    line.PiCam          -> frames.csv + video (both line stage and racing)
    line.detect_line / detect_light -> line.csv
    line.FinishAlignment -> finish.csv (side walls, centring) + events.csv (states)
    line.SideSonar      -> ultrasonic.csv (phase LINE) + events.csv side_sonar_close
    run_course._make_sonar (UltrasonicReader) -> ultrasonic.csv
    run_course.FusionController  -> control.csv (inputs, TrackState, command, mode)
    run_course.race              -> phase LINE -> RACE events

``instrument()`` swaps the module attributes only inside a ``with`` block and
always restores them, so the original modules behave exactly as before.
"""
import contextlib
import json
import math

from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState

SENSORS = ("left", "front", "right")


def _num(value, digits=4):
    if value is None:
        return ""
    if isinstance(value, float) and not math.isfinite(value):
        return ""
    return round(float(value), digits)


def _points(points):
    return json.dumps([[float(x), float(y)] for x, y in points]) if points else ""


def sensor_columns(sensors: SensorData) -> dict:
    row = {}
    for name in SENSORS:
        s = getattr(sensors, name)
        row[f"{name}_status"] = s.status.value
        row[f"{name}_m"] = "" if s.distance_m is None else repr(float(s.distance_m))  # exact, for replay
        row[f"{name}_captured_at_s"] = repr(float(s.captured_at_s))
    return row


def track_columns(track: TrackState) -> dict:
    def exact(value):
        return "" if value is None else repr(float(value))
    return {"track_valid": int(track.valid), "track_captured_at_s": repr(float(track.captured_at_s)),
            "track_confidence": exact(track.confidence),
            "track_lateral_error_m": exact(track.lateral_error_m),
            "track_heading_error_rad": exact(track.heading_error_rad),
            "track_curvature_inv_m": exact(track.curvature_inv_m),
            "track_corner_distance_m": exact(track.corner_distance_m),
            "track_centerline": _points(track.centerline),
            "track_left_boundary": _points(track.left_boundary),
            "track_right_boundary": _points(track.right_boundary)}


def _opt(text):
    return None if text in ("", None) else float(text)


def sensors_from_row(row: dict) -> SensorData:
    samples = []
    for name in SENSORS:
        status = RangeStatus(row[f"{name}_status"])
        distance = _opt(row[f"{name}_m"]) if status == RangeStatus.OK else None
        samples.append(RangeSample(float(row[f"{name}_captured_at_s"]), status, distance))
    return SensorData(*samples)


def track_from_row(row: dict) -> TrackState:
    def pts(key):
        text = row.get(key, "")
        return tuple(tuple(p) for p in json.loads(text)) if text else ()
    if row.get("track_valid") in ("1", 1, "True"):
        return TrackState(float(row["track_captured_at_s"]), True, left_boundary=pts("track_left_boundary"),
                          right_boundary=pts("track_right_boundary"), centerline=pts("track_centerline"),
                          lateral_error_m=_opt(row.get("track_lateral_error_m")),
                          heading_error_rad=_opt(row.get("track_heading_error_rad")),
                          curvature_inv_m=_opt(row.get("track_curvature_inv_m")),
                          corner_distance_m=_opt(row.get("track_corner_distance_m")),
                          confidence=float(row.get("track_confidence") or 0.0))
    return TrackState(float(row.get("track_captured_at_s") or 0.0))


class RecordingSonar:
    """Wraps UltrasonicReader.read(); the reader itself is unchanged."""

    def __init__(self, sonar, recorder):
        self._sonar, self._rec = sonar, recorder
        self._seq = 0

    @property
    def names(self):
        return self._sonar.names

    def read(self, name: str) -> RangeSample:
        start = self._rec.clock()
        sample = self._sonar.read(name)
        end = self._rec.clock()
        self._seq += 1
        self._rec.log("ultrasonic", t=end, seq=self._seq, sensor=name, status=sample.status.value,
                      distance_m=_num(sample.distance_m), captured_at_s=repr(float(sample.captured_at_s)),
                      read_start_s=repr(start), read_end_s=repr(end), read_ms=_num((end - start) * 1e3, 3))
        return sample

    def __getattr__(self, item):
        return getattr(self._sonar, item)


class RecordingCarProxy:
    """Wraps a Car instance (real line_tracing_low_mount.Car or a fake) and logs its outputs."""

    def __init__(self, car, recorder, servo_duty=None):
        self._car, self._rec, self._servo_duty = car, recorder, servo_duty

    def steer(self, steer):
        angle = self._car.steer(steer)
        self._rec.log("actuator", call="steer", requested=_num(steer), servo_angle_deg=_num(angle, 2),
                      servo_duty_pct=_num(self._servo_duty(angle), 3) if self._servo_duty else "",
                      dry=int(getattr(self._car, "dry", False)))
        return angle

    def drive(self, speed):
        self._car.drive(speed)
        applied = getattr(self._car, "speed", speed)
        self._rec.log("actuator", call="drive", requested=_num(speed), motor_duty_pct=_num(abs(applied), 2),
                      direction=("" if not applied else ("forward" if applied > 0 else "reverse")),
                      dry=int(getattr(self._car, "dry", False)))

    def __getattr__(self, item):
        return getattr(self._car, item)


def servo_duty_fn(pc_fake: bool):
    """Servo PWM duty (%) for an angle, using the constants of line_tracing_low_mount (Pi only)."""
    if pc_fake:
        return None
    from racing.course import line_tracing_low_mount as line
    return lambda angle: line.SERVO_MIN_DUTY + angle * (line.SERVO_MAX_DUTY - line.SERVO_MIN_DUTY) / 180.0


def recording_car_class(base, recorder, line_module):
    """Subclass of line_tracing_low_mount.Car that logs the applied outputs."""
    servo_min, servo_max = line_module.SERVO_MIN_DUTY, line_module.SERVO_MAX_DUTY

    class RecordingCar(base):
        def __init__(self, *args, **kwargs):
            # Same arguments as the wrapped Car (12/03: Car(dry, center, steer_range)).
            super().__init__(*args, **kwargs)
            recorder.event("car_open", {"dry": getattr(self, "dry", None),
                                        "servo_center_deg": getattr(self, "center", None),
                                        "steer_range_deg": getattr(self, "steer_range", None),
                                        "steer_dir": getattr(line_module, "STEER_DIR", None)})

        def steer(self, steer):
            angle = super().steer(steer)
            recorder.log("actuator", call="steer", requested=_num(steer), servo_angle_deg=_num(angle, 2),
                         servo_duty_pct=_num(servo_min + angle * (servo_max - servo_min) / 180.0, 3),
                         dry=int(self.dry))
            return angle

        def drive(self, speed):
            super().drive(speed)
            recorder.log("actuator", call="drive", requested=_num(speed), motor_duty_pct=_num(abs(self.speed), 2),
                         direction=("" if not self.speed else ("forward" if self.speed > 0 else "reverse")),
                         dry=int(self.dry))

        def close(self):
            recorder.event("car_close", {"dry": self.dry})
            super().close()

    RecordingCar.__name__ = base.__name__
    return RecordingCar


def recording_camera_class(base, recorder, clock):
    """Subclass of line_tracing_low_mount.PiCam that queues every frame for the video."""

    class RecordingPiCam(base):
        _next_id = 0

        def read(self):
            start = clock()
            frame = super().read()
            captured = clock()
            if frame is not None:
                RecordingPiCam._next_id += 1
                recorder.frame(frame, RecordingPiCam._next_id, start, captured)
            return frame

    RecordingPiCam.__name__ = base.__name__
    return RecordingPiCam


def recording_side_sonar_class(base, recorder):
    """Subclass of line_tracing_low_mount.SideSonar: every side read goes to ultrasonic.csv.

    SideSonar reads through ``self.reader`` (an UltrasonicReader), so only the
    reader is wrapped; polling, freshness and close() stay B's code.
    """

    class RecordingSideSonar(base):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.reader = RecordingSonar(self.reader, recorder)
            recorder.event("side_sonar_open", {"pins": getattr(self.reader, "pins", None)})

        def close(self):
            # B releases only the side pins here; the racing reader sets them up again.
            recorder.event("side_sonar_close", {"pins": getattr(self.reader, "pins", None)})
            super().close()

    RecordingSideSonar.__name__ = base.__name__
    return RecordingSideSonar


def recording_controller_class(base, recorder, name: str, clock):
    """Subclass of a controller with step(sensors, track, now_s) -> ControlCommand."""

    class RecordingController(base):
        _steps = 0

        def step(self, sensors, track, now_s):
            start = clock()
            command = super().step(sensors, track, now_s)
            end = clock()
            RecordingController._steps += 1
            debug = getattr(self, "debug", None)
            mode = getattr(debug, "mode", None) or getattr(self, "last_reason", "")
            stop = mode if command.motor_pwm <= 0 else ""
            detail = {}
            if debug is not None and hasattr(debug, "__dataclass_fields__"):
                detail = {k: getattr(debug, k) for k in debug.__dataclass_fields__}
            row = {"controller": name, "step": RecordingController._steps, "now_s": repr(float(now_s)),
                   "mode": mode, "stop_reason": stop, "motor_pwm": repr(float(command.motor_pwm)),
                   "steering_rad": repr(float(command.steering_rad)), "compute_ms": _num((end - start) * 1e3, 3),
                   "detail": json.dumps(detail, default=str) if detail else ""}
            row.update(sensor_columns(sensors))
            row.update(track_columns(track))
            recorder.log("control", **row)
            return command

    RecordingController.__name__ = base.__name__
    return RecordingController


def video_only_saver_class(base, recorder):
    """FrameSaver that counts frames but writes no JPEG (the video already has them)."""

    class VideoOnlySaver(base):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            recorder.event("frame_saver", {"jpeg": False, "reason": "recorded once in video.mp4"})

        def __call__(self, small):
            self.count += 1

    VideoOnlySaver.__name__ = base.__name__
    return VideoOnlySaver


@contextlib.contextmanager
def patched(target, **attrs):
    old = {key: getattr(target, key) for key in attrs}
    for key, value in attrs.items():
        setattr(target, key, value)
    try:
        yield
    finally:
        for key, value in old.items():
            setattr(target, key, value)


@contextlib.contextmanager
def instrument(recorder, line_module, run_course_module, record_video: bool = True,
               perception=None, boundary=None):
    """Record a run of racing.fusion.run_course.main without changing its code.

    ``perception`` / ``boundary`` (PerceptionParams / BoundaryParams) replace the
    defaults that make_on_green builds; None keeps B's defaults.
    """
    clock = recorder.clock
    rc = run_course_module
    original_make_sonar = rc._make_sonar
    original_race = rc.race
    original_detect_line = line_module.detect_line
    original_detect_light = line_module.detect_light
    last_light = {}
    line_state = {"state": ""}

    def make_sonar(*args, **kwargs):
        return RecordingSonar(original_make_sonar(*args, **kwargs), recorder)

    def race(*args, **kwargs):
        recorder.set_phase("RACE")
        recorder.event("race_start")
        try:
            return original_race(*args, **kwargs)
        finally:
            recorder.event("race_end")

    def detect_light(small):
        out = original_detect_light(small)
        last_light.clear()
        last_light.update({k: out[k] for k in ("red", "green", "red_bot", "green_bot")})
        return out

    def detect_line(small, view, *args, **kwargs):
        # Pass every argument through (12/03: detect_line(small, view, color_mask, min_contrast)).
        out = original_detect_line(small, view, *args, **kwargs)
        row = {"found": int(out["found"]), "state": line_state["state"],
               **{k: _num(v) for k, v in last_light.items()},
               "threshold": _num(out.get("threshold"), 1), "floor_median": _num(out.get("median"), 1),
               "why_not_found": out.get("why", "")}
        if out["found"]:
            row.update(e_y=_num(out["e_y"]), e_psi_rad=_num(out["e_psi"]), lateral_cm=_num(out["lateral_cm"], 2),
                       partial=int(bool(out.get("partial", False))), end_cm=_num(out.get("end_cm"), 2))
        recorder.log("line", **row)
        return out

    class RecordingFinish(line_module.FinishAlignment):
        def update(self, now, light, line, *args, **kwargs):
            # 12/03: update(now, light, line, sides=None); sides = SideSonar.fresh() in cm or None.
            before = self.state
            command = super().update(now, light, line, *args, **kwargs)
            line_state["state"] = self.state
            sides = args[0] if args else kwargs.get("sides")
            if sides is not None or self.state != "FOLLOW" or before != "FOLLOW":
                psi = getattr(self, "psi", None)
                recorder.log("finish", now_s=_num(now), state=self.state,
                             sonar_left_cm=_num((sides or {}).get("left"), 2),
                             sonar_right_cm=_num((sides or {}).get("right"), 2),
                             centre_rear_cm=_num(getattr(self, "centre_rear", None), 2),
                             heading_deg=_num(math.degrees(psi), 2) if psi is not None else "",
                             tries=getattr(self, "tries", ""),
                             steer=_num(command[0]) if command else "", speed=_num(command[1], 1) if command else "")
            if self.state != before:
                recorder.event("line_state", {"from": before, "to": self.state,
                                              "rear_error_cm": getattr(self, "rear_error", None),
                                              "clearance_cm": getattr(self, "clearance", None),
                                              "centre_rear_cm": getattr(self, "centre_rear", None),
                                              "tries": getattr(self, "tries", None)})
            return command

    line_attrs = {"Car": recording_car_class(line_module.Car, recorder, line_module),
                  "detect_line": detect_line, "detect_light": detect_light,
                  "FinishAlignment": RecordingFinish}
    if hasattr(line_module, "SideSonar"):
        line_attrs["SideSonar"] = recording_side_sonar_class(line_module.SideSonar, recorder)
    if record_video:
        line_attrs["PiCam"] = recording_camera_class(line_module.PiCam, recorder, clock)
    rc_attrs = {"_make_sonar": make_sonar, "race": race,
                "FusionController": recording_controller_class(rc.FusionController, recorder, "fusion", clock)}
    if record_video and hasattr(rc, "FrameSaver"):
        # B (7257b0d) saves racing frames as JPEG (FrameSaver, also used by the
        # --no-camera FrameRecorder thread). The camera is already recorded once
        # into video.mp4 by RecordingPiCam, so the JPEG copy is skipped here:
        # one camera, one encoding. B's own runs (without run_logged) are unchanged.
        rc_attrs["FrameSaver"] = video_only_saver_class(rc.FrameSaver, recorder)
    if perception is not None:
        rc_attrs["PerceptionParams"] = lambda: perception
    if boundary is not None:
        rc_attrs["BoundaryParams"] = lambda: boundary
    with patched(line_module, **line_attrs), patched(rc, **rc_attrs):
        yield


