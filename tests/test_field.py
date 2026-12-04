"""Hardware-free tests of the field-day tools (racing/field).

Fakes replace the car, GPIO, ultrasonics and camera. These tests check the
software (recording, safety limits, analysis, replay, exports); they do not
show that anything works on the real car.
"""
import contextlib
import io
import json
import math
import tempfile
import time
import types
import unittest
from dataclasses import replace
from pathlib import Path

from racing.field import drive_test, measurements, replay, run_logged, sonar_test
from racing.field.hardware import FakeCar, FakeClock, FakeSonar, FakeWorld, Hardware, open_fake
from racing.field.hooks import (RecordingCarProxy, RecordingSonar, instrument, recording_controller_class,
                                sensor_columns, sensors_from_row, track_columns, track_from_row)
from racing.field.recorder import RunRecorder, read_csv
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / "config" / "field_measurements.template.json"
FAKE = ROOT / "tests" / "fixtures" / "field_measurements_fake.json"

try:
    import cv2  # noqa: F401
    import numpy  # noqa: F401
    HAVE_CV = True
except ImportError:
    HAVE_CV = False


def quiet(fn, *args, **kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*args, **kwargs)


def tmpdir(test):
    d = tempfile.TemporaryDirectory()
    test.addCleanup(d.cleanup)
    return Path(d.name)


class RecorderTests(unittest.TestCase):
    def test_rows_events_and_summary(self):
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, metadata={"x": 1}, video=False)
        rec.log("ultrasonic", sensor="front", status="ok", distance_m=0.5)
        rec.set_phase("RACE")
        rec.frame(object(), 1, 1.0, 1.01)
        summary = rec.close()
        self.assertEqual(read_csv(run / "ultrasonic.csv")[0]["phase"], "INIT")
        self.assertEqual(read_csv(run / "frames.csv")[0]["skipped"], "1")
        self.assertIn("phase", [e["event"] for e in read_csv(run / "events.csv")])
        self.assertEqual(json.loads((run / "config.json").read_text())["x"], 1)
        self.assertTrue(summary["threads_finished"])
        self.assertEqual(sum(summary["rows_dropped"].values()), 0)

    def test_full_queue_drops_instead_of_blocking(self):
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, video=False, queue_size=4)
        writer = rec._writers["control"]
        original = writer.writerow
        writer.writerow = lambda row: (time.sleep(0.05), original(row))   # slow SD card
        start = time.perf_counter()
        accepted = sum(rec.log("control", step=i) for i in range(200))
        elapsed = time.perf_counter() - start
        summary = rec.close()
        self.assertLess(elapsed, 0.5)              # the control loop never waited for the writer
        self.assertGreater(summary["rows_dropped"]["control"], 0)
        self.assertEqual(accepted + summary["rows_dropped"]["control"], 200)
        self.assertEqual(len(read_csv(run / "control.csv")), accepted)

    def test_close_does_not_hang_when_a_writer_died(self):
        rec = RunRecorder(tmpdir(self) / "run", video=False, queue_size=2)
        import threading
        hook, threading.excepthook = threading.excepthook, lambda args: None
        try:
            rec._rows.put(("nope", {}))                        # KeyError kills the row thread
            rec._row_thread.join(timeout=2)
        finally:
            threading.excepthook = hook
        for _ in range(5):
            rec.log("events", event="x")
        start = time.perf_counter()
        rec.close()
        self.assertLess(time.perf_counter() - start, 5)

    def test_unknown_stream_rejected(self):
        rec = RunRecorder(tmpdir(self) / "run", video=False)
        self.addCleanup(rec.close)
        with self.assertRaises(KeyError):
            rec.log("nope", a=1)


class HookTests(unittest.TestCase):
    def test_sensor_and_track_round_trip_exactly(self):
        sensors = SensorData(RangeSample(10.123456789, RangeStatus.OK, 0.1234567891),
                             RangeSample(10.2, RangeStatus.TIMEOUT), RangeSample(10.3, RangeStatus.INVALID))
        track = TrackState(10.25, True, centerline=((0.1, 0.0123456789), (0.4, 0.05)), lateral_error_m=0.01,
                           curvature_inv_m=1.5, confidence=0.8)
        row = {**sensor_columns(sensors), **track_columns(track)}
        row = {k: str(v) for k, v in row.items()}                        # as read back from CSV
        self.assertEqual(sensors_from_row(row), sensors)
        self.assertEqual(track_from_row(row), track)
        self.assertEqual(track_from_row({**row, "track_valid": "0"}), TrackState(10.25))

    def test_race_frames_encoded_once(self):
        """run_logged records the camera into video.mp4; B's JPEG FrameSaver only counts (no 2nd encoding)."""
        from racing.field.hooks import video_only_saver_class
        from racing.fusion import run_course as rc
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, video=False)
        saver = video_only_saver_class(rc.FrameSaver, rec)(run / "frames", 1)
        for _ in range(3):
            saver("frame")                                  # never reaches cv2.imwrite
        rec.close()
        self.assertEqual((saver.count, saver.saved), (3, 0))
        self.assertEqual(list((run / "frames").iterdir()), [])
        self.assertIn("frame_saver", [e["event"] for e in read_csv(run / "events.csv")])

    def test_recording_wrappers_log_inputs_and_outputs(self):
        run = tmpdir(self) / "run"
        clock = FakeClock()
        world = FakeWorld(clock)
        rec = RunRecorder(run, clock=clock, video=False)
        sonar = RecordingSonar(FakeSonar(world, ("front",)), rec)
        car = RecordingCarProxy(FakeCar(world), rec)
        sample = sonar.read("front")
        car.steer(0.5)
        car.drive(30)
        car.drive(0)
        rec.close()
        us = read_csv(run / "ultrasonic.csv")[0]
        self.assertEqual(float(us["captured_at_s"]), sample.captured_at_s)
        act = read_csv(run / "actuator.csv")
        self.assertEqual([a["call"] for a in act], ["steer", "drive", "drive"])
        self.assertEqual(act[1]["motor_duty_pct"], "30.0")
        self.assertEqual(act[1]["direction"], "forward")
        self.assertEqual(act[2]["direction"], "")

    def test_controller_wrapper_records_step(self):
        from racing.fusion.controller import FusionController
        fusion, _, _ = measurements.apply_fusion(measurements.fusion_overrides(measurements.load(FAKE))[0])
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, video=False)
        ctrl = recording_controller_class(FusionController, rec, "fusion", time.monotonic)(fusion)
        sensors = SensorData(*(RangeSample(1.0, RangeStatus.OK, d) for d in (0.15, 1.5, 0.15)))
        cmd = ctrl.step(sensors, TrackState(1.0), 1.01)
        rec.close()
        row = read_csv(run / "control.csv")[0]
        self.assertEqual(row["controller"], "fusion")
        self.assertEqual(float(row["motor_pwm"]), cmd.motor_pwm)
        self.assertEqual(row["mode"], ctrl.debug.mode)
        self.assertEqual(sensors_from_row(row), sensors)

    def test_instrument_patches_and_restores(self):
        line, rc = fake_modules()
        originals = (line.Car, line.PiCam, line.detect_line, rc.race, rc._make_sonar, rc.FusionController)
        rec = RunRecorder(tmpdir(self) / "run", video=False)
        with instrument(rec, line, rc):
            self.assertIsNot(line.Car, originals[0])
            rc.race()
            self.assertEqual(rec.phase, "RACE")
        rec.close()
        self.assertEqual((line.Car, line.PiCam, line.detect_line, rc.race, rc._make_sonar, rc.FusionController),
                         originals)


def fake_modules():
    line = types.ModuleType("fake_line")
    line.SERVO_MIN_DUTY, line.SERVO_MAX_DUTY = 3, 12

    line.STEER_DIR = 1

    class Car:                                   # signatures as in B's line code since 12/03
        def __init__(self, dry, center=94, steer_range=45):
            self.dry, self.speed = dry, 0.0
            self.center, self.steer_range = center, steer_range

        def steer(self, s):
            return self.center + self.steer_range * s

        def drive(self, s):
            self.speed = s

        def close(self):
            pass
    line.Car = Car
    line.PiCam = type("PiCam", (), {"read": lambda self: None, "close": lambda self: None})
    line.calls = []

    def detect_line(small, view, color_mask=None, min_contrast=None):
        line.calls.append(("detect_line", color_mask, min_contrast))
        return {"found": False, "threshold": 256.0, "median": 80.0, "why": "low contrast"}
    line.detect_line = detect_line
    line.detect_light = lambda small: {"red": 0, "green": 0, "red_bot": -1, "green_bot": -1}

    class FinishAlignment:
        def __init__(self, args=None, view=None):
            self.state, self.centre_rear, self.psi, self.tries = "FOLLOW", None, 0.0, 0

        def update(self, now, light, line_, sides=None):
            line.calls.append(("update", sides))
            if sides:
                self.state, self.centre_rear = "CENTER_BACK", 1.0
                return 0.1, -30.0
            return None
    line.FinishAlignment = FinishAlignment

    class SideSonar:                             # reads through self.reader like B's class
        def __init__(self):
            self.reader = FakeSideReader()

        def poll(self):
            return self.reader.read("left")

        def close(self):
            self.reader.close()
    line.SideSonar = SideSonar
    rc = types.ModuleType("fake_rc")
    rc.race = lambda *a, **k: None
    rc._make_sonar = lambda *a, **k: None
    rc.FusionController = type("FusionController", (), {"step": lambda self, *a: None})
    return line, rc


class FakeSideReader:
    pins = {"left": (17, 27), "right": (5, 6)}
    names = ("left", "right")

    def __init__(self):
        self.closed = False

    def read(self, name):
        return RangeSample(5.0, RangeStatus.OK, 0.12)

    def close(self):
        self.closed = True


class LineStageHookTests(unittest.TestCase):
    """12/03 B signatures: Car(dry, center, range), detect_line(..., min_contrast), update(..., sides)."""

    def test_new_arguments_pass_through_and_are_recorded(self):
        line, rc = fake_modules()
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, video=False)
        with instrument(rec, line, rc, record_video=False):
            car = line.Car(True, 94, 45)
            self.assertEqual(car.steer(0.0), 94)
            line.detect_line("small", "view", "mask", 42)
            finish = line.FinishAlignment("args", "view")
            self.assertIsNone(finish.update(1.0, {}, {"found": False}))
            self.assertEqual(finish.update(1.1, {}, {"found": False}, {"left": 10.0, "right": 12.5}), (0.1, -30.0))
            finish.update(1.2, {}, {"found": False}, sides={"left": None, "right": 12.0})
            side = line.SideSonar()
            side.poll()
            side.close()
            self.assertTrue(side.reader._sonar.closed)            # B's close() still releases the pins
        rec.close()
        self.assertEqual(line.calls, [("detect_line", "mask", 42), ("update", None),
                                      ("update", {"left": 10.0, "right": 12.5}),
                                      ("update", {"left": None, "right": 12.0})])
        row = read_csv(run / "line.csv")[0]
        self.assertEqual((row["why_not_found"], row["threshold"]), ("low contrast", "256.0"))
        fin = read_csv(run / "finish.csv")
        self.assertEqual([(f["state"], f["sonar_left_cm"], f["sonar_right_cm"]) for f in fin],
                         [("CENTER_BACK", "10.0", "12.5"), ("CENTER_BACK", "", "12.0")])
        self.assertEqual((fin[0]["steer"], fin[0]["speed"]), ("0.1", "-30.0"))
        us = read_csv(run / "ultrasonic.csv")
        self.assertEqual([(u["sensor"], u["phase"], u["distance_m"]) for u in us], [("left", "INIT", "0.12")])
        events = {e["event"]: e["detail"] for e in read_csv(run / "events.csv")}
        self.assertEqual(json.loads(events["car_open"])["servo_center_deg"], 94)
        self.assertIn("side_sonar_close", events)
        self.assertIn("line_state", events)

    def test_old_modules_without_side_sonar_still_work(self):
        line, rc = fake_modules()
        del line.SideSonar
        rec = RunRecorder(tmpdir(self) / "run", video=False)
        with instrument(rec, line, rc, record_video=False):
            line.detect_line("small", "view")
        rec.close()
        self.assertFalse(hasattr(line, "SideSonar"))


class FakeGPIO:
    BCM, OUT, IN, LOW, HIGH = "BCM", "out", "in", 0, 1

    def __init__(self):
        self.calls = []

    def setmode(self, mode):
        self.calls.append(("setmode", mode))

    def setup(self, pin, direction, initial=None):
        self.calls.append(("setup", pin))

    def output(self, pin, value):
        pass

    def input(self, pin):
        return 0                                  # never answers -> INVALID after echo_rise_timeout_s

    def cleanup(self, pins=None):
        self.calls.append(("cleanup", tuple(sorted(pins)) if pins is not None else None))


@contextlib.contextmanager
def fake_rpi(gpio):
    import sys
    rpi = types.ModuleType("RPi")
    rpi.GPIO = gpio
    saved = {k: sys.modules.get(k) for k in ("RPi", "RPi.GPIO")}
    sys.modules["RPi"], sys.modules["RPi.GPIO"] = rpi, gpio
    try:
        yield
    finally:
        for key, module in saved.items():
            if module is None:
                sys.modules.pop(key, None)
            else:
                sys.modules[key] = module


def straight_tape_images(folder: Path, line, count=8):
    """Synthetic upright frames of a straight 2 cm tape on the camera axis (line code geometry)."""
    import argparse
    import cv2
    import numpy as np
    folder.mkdir()
    view = line.GroundView(argparse.Namespace(height_cm=line.CAMERA_HEIGHT_CM, tilt_deg=line.CAMERA_TILT_DEG,
                                              vfov_deg=line.CAMERA_VFOV_DEG, camera_x_cm=0.0,
                                              near_cm=line.NEAR_CM, far_cm=line.FAR_CM))
    small = np.full((line.PROC_H, line.PROC_W, 3), 70, np.uint8)
    for row in range(line.PROC_H):
        distance = float(view.distance_at(np.float64(row)))
        if not 0 < distance < 60:
            continue
        half = (line.LINE_WIDTH_CM / 2) * view.focal / view.depth_at(distance)
        small[row, max(0, int(view.cx - half)):int(view.cx + half) + 1] = 235
    # Noise like a real image (a perfectly two-valued image makes Otsu return the floor value itself).
    noise = np.random.default_rng(3).integers(-12, 13, small.shape)
    small = np.clip(small.astype(int) + noise, 0, 255).astype(np.uint8)
    frame = cv2.resize(small, (640, 480), interpolation=cv2.INTER_NEAREST)
    for i in range(count):
        cv2.imwrite(str(folder / f"{i:03d}.png"), frame)
    return folder


@unittest.skipUnless(HAVE_CV, "OpenCV / numpy are not installed")
class RealLineModuleTests(unittest.TestCase):
    """instrument() around B's real line_tracing_low_mount (offline images, fake GPIO only)."""

    def setUp(self):
        from racing.course import line_tracing_low_mount as line
        from racing.fusion import run_course as rc
        self.line, self.rc = line, rc

    def test_offline_line_run_is_recorded(self):
        from racing.field.hooks import patched
        base = tmpdir(self)
        images = straight_tape_images(base / "img", self.line)
        run = base / "run"
        rec = RunRecorder(run, video=False)
        # line.main writes its own log next to __file__; keep it in the temp folder.
        with instrument(rec, self.line, self.rc, record_video=False), \
                patched(self.line, __file__=str(base / "line.py")):
            quiet(self.line.main, ["--images", str(images)])
        rec.close()
        rows = read_csv(run / "line.csv")
        self.assertEqual(len(rows), 8)
        self.assertTrue(all(r["found"] == "1" for r in rows), rows[0])
        # "state" is the FinishAlignment state before this frame's update ("" before the first one).
        self.assertEqual({r["state"] for r in rows[1:]}, {"FOLLOW"})
        # Tape on the lens axis: the line code reports the lens offset itself, x + = RIGHT
        # (CAMERA_X_CM; racing lens_y_m uses + = LEFT, see measurements.camera_check).
        self.assertAlmostEqual(float(rows[0]["lateral_cm"]), self.line.CAMERA_X_CM, delta=0.3)
        steer = [a for a in read_csv(run / "actuator.csv") if a["call"] == "steer"]
        self.assertTrue(steer and all(a["dry"] == "1" for a in steer))
        self.assertAlmostEqual(float(steer[0]["servo_angle_deg"]), self.line.SERVO_CENTER, delta=10)
        car_open = json.loads(next(e["detail"] for e in read_csv(run / "events.csv") if e["event"] == "car_open"))
        self.assertEqual(car_open["servo_center_deg"], self.line.SERVO_CENTER)
        self.assertEqual(car_open["dry"], True)
        self.assertTrue((base / "logs").is_dir())

    def test_side_sonar_is_recorded_and_releases_only_its_pins(self):
        from racing.fusion.params import FusionParams, HardwareParams
        gpio = FakeGPIO()
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, video=False)
        rec.set_phase("LINE")
        hw = HardwareParams()
        with fake_rpi(gpio), instrument(rec, self.line, self.rc, record_video=False):
            side = self.line.SideSonar()
            side.poll()
            side.poll()
            self.assertEqual(set(side.fresh()), {"left", "right"})
            side.close()
            # Racing hand-off (run_course.on_green): the racing reader sets the pins up again.
            racing = self.rc._make_sonar(gpio, hw, FusionParams(), True)
            racing.read("front")
        rec.close()
        # 12/03 (B 3c2acbd): left (5, 6) / right (17, 27) swapped; SideSonar also reads the front (e1de3ca).
        self.assertEqual((hw.left_pins, hw.right_pins, hw.front_pins), ((5, 6), (17, 27), (23, 24)))
        side_pins = tuple(sorted(hw.left_pins + hw.right_pins + hw.front_pins))
        cleanup = gpio.calls.index(("cleanup", side_pins))
        later_setups = {c[1] for c in gpio.calls[cleanup:] if c[0] == "setup"}
        self.assertTrue(set(side_pins) <= later_setups)
        self.assertNotIn(("cleanup", None), gpio.calls)         # no full cleanup: motor/servo pins untouched
        us = read_csv(run / "ultrasonic.csv")
        self.assertEqual([(u["sensor"], u["phase"]) for u in us], [("left", "LINE"), ("right", "LINE"),
                                                                   ("front", "LINE")])
        events = [e["event"] for e in read_csv(run / "events.csv")]
        self.assertLess(events.index("side_sonar_open"), events.index("side_sonar_close"))

    def test_recording_wrappers_match_b_signatures(self):
        import inspect
        self.assertIn("min_contrast", inspect.signature(self.line.detect_line).parameters)
        self.assertIn("sides", inspect.signature(self.line.FinishAlignment.update).parameters)
        self.assertIn("center", inspect.signature(self.line.Car.__init__).parameters)


class HardwareCloseTests(unittest.TestCase):
    def test_car_closed_even_if_camera_close_fails(self):
        hw = open_fake(dry=False, sensors=("front",))
        closed = []
        hw.car.close = lambda: closed.append("car")

        class BadCamera:
            def close(self):
                raise RuntimeError("camera")
        hw.camera = BadCamera()
        with self.assertRaises(RuntimeError):
            hw.close()
        self.assertEqual(closed, ["car"])


class DriveTestTests(unittest.TestCase):
    def run_cli(self, argv):
        return quiet(drive_test.main, argv)

    def test_constant_run_measures_fake_speed_and_coast(self):
        base = tmpdir(self)
        self.run_cli(["run", "--pc-fake", "--duty", "34", "--cut-m", "0.8", "--front-m", "2.6",
                      "--out-base", str(base)])
        run = next(base.iterdir())
        res = drive_test.analyze_run(run)
        truth_speed = (34 - 22) * 0.03                       # FakeWorld numbers, not vehicle data
        self.assertEqual(res["cut_reason"], "cut_distance")
        self.assertAlmostEqual(res["speed_mps"], truth_speed, delta=0.01)
        # Discrete coast of the fake world (dt = ping interval 0.032 s): about 0.048 m.
        self.assertAlmostEqual(res["coast_stop_m"], 0.048, delta=0.01)
        act = read_csv(run / "actuator.csv")
        self.assertEqual(float(act[-1]["motor_duty_pct"]), 0.0)
        table = drive_test.summarize([res, dict(res, coast_stop_m=0.07), dict(res, warning="aborted")])
        self.assertEqual(table[0]["runs"], 2)
        self.assertEqual(table[0]["coast_stop_m"], 0.07)       # longest coast kept (conservative)

    def test_interrupted_run_is_not_used(self):
        hw = open_fake(dry=False, sensors=("front",), front_m=2.6)
        run = tmpdir(self) / "run"
        rec = RunRecorder(run, clock=hw.clock, video=False)
        original, calls = hw.sonar.read, {"n": 0}

        def read(name):
            calls["n"] += 1
            if calls["n"] == 40:
                raise KeyboardInterrupt
            return original(name)
        hw.sonar.read = read
        with self.assertRaises(KeyboardInterrupt):
            quiet(drive_test.constant_run, hw, rec, 34, 0.8, 5, 1, True)
        rec.event("abort", "ctrl-c")
        rec.close()
        self.assertEqual(hw.car.speed, 0)
        res = drive_test.analyze_run(run)
        self.assertEqual(res["cut_reason"], "aborted")
        self.assertEqual(drive_test.summarize([res]), [])

    def test_coast_needs_a_stationary_end(self):
        base = tmpdir(self)
        self.run_cli(["run", "--pc-fake", "--duty", "34", "--cut-m", "0.8", "--front-m", "2.6",
                      "--coast-s", "0.05", "--out-base", str(base)])
        res = drive_test.analyze_run(next(base.iterdir()))
        self.assertIn("error", res)
        self.assertEqual(drive_test.summarize([res]), [])

    def test_min_duty_ramp_finds_motion_and_stops_motor(self):
        hw = open_fake(dry=False, sensors=("front",), front_m=2.5)
        rec = RunRecorder(tmpdir(self) / "run", clock=hw.clock, video=False)
        res = quiet(drive_test.min_duty, hw, rec, None, 18, 36, 1, 0.5, 0.6, 0.03, True)
        rec.close()
        self.assertGreater(res["min_duty"]["moved_at_duty"], 22)      # fake deadzone 22 %
        self.assertLessEqual(res["min_duty"]["moved_at_duty"], 26)
        self.assertEqual(hw.car.speed, 0)

    def test_unreliable_front_sensor_aborts_before_driving(self):
        hw = open_fake(dry=False, sensors=("front",))
        hw.sonar.timeouts = {"front": 1.0}
        rec = RunRecorder(tmpdir(self) / "run", clock=hw.clock, video=False)
        with self.assertRaises(drive_test.Abort):
            quiet(drive_test.constant_run, hw, rec, 30, 0.8, 5, 1, True)
        rec.close()
        self.assertEqual(hw.car.speed, 0)

    def test_sensor_loss_while_driving_cuts_motor(self):
        hw = open_fake(dry=False, sensors=("front",), front_m=2.6)
        rec = RunRecorder(tmpdir(self) / "run", clock=hw.clock, video=False)
        original = hw.sonar.read
        calls = {"n": 0}

        def read(name):
            calls["n"] += 1
            sample = original(name)                    # a real read always takes time
            if calls["n"] > 20:
                return RangeSample(sample.captured_at_s, RangeStatus.INVALID)
            return sample
        hw.sonar.read = read
        res = quiet(drive_test.constant_run, hw, rec, 34, 0.8, 5, 0.2, True)
        rec.close()
        self.assertEqual(res["run"]["stop_reason"], "front_sensor_lost")
        self.assertEqual(hw.car.speed, 0)

    def test_limits_are_enforced(self):
        base = tmpdir(self)
        for argv in (["run", "--pc-fake", "--duty", "55"], ["run", "--pc-fake", "--duty", "30", "--cut-m", "0.2"],
                     ["run", "--pc-fake", "--duty", "30", "--dry"], ["bench", "--pc-fake", "--duties", "5"],
                     ["run", "--pc-fake", "--duty", "30", "--max-drive-s", "20"]):
            with self.subTest(argv=argv), self.assertRaises(SystemExit):
                with contextlib.redirect_stderr(io.StringIO()):
                    self.run_cli(argv + ["--out-base", str(base)])
        self.assertEqual(list(base.iterdir()), [])            # rejected before opening anything

    def test_bench_and_steer_check_record_answers(self):
        base = tmpdir(self)
        self.run_cli(["bench", "--pc-fake", "--duties", "20", "30", "--hold-s", "0.2", "--out-base", str(base)])
        self.run_cli(["steer-check", "--pc-fake", "--out-base", str(base)])
        events = [e["event"] for run in base.iterdir() for e in read_csv(run / "events.csv")]
        self.assertEqual(events.count("bench_answer"), 2)
        self.assertEqual(events.count("steer_check"), 5)


class SonarTests(unittest.TestCase):
    def test_statistics(self):
        rows = [{"sensor": "front", "status": s, "distance_m": d, "captured_at_s": str(t), "read_ms": "30"}
                for t, s, d in ((0.0, "ok", "0.30"), (0.1, "timeout", ""), (0.2, "timeout", ""),
                                (0.3, "ok", "0.32"))]
        stats = sonar_test.analyze_rows(rows, {"front": 0.30})["front"]
        self.assertEqual(stats["timeout_rate"], 0.5)
        self.assertEqual(stats["max_consecutive_bad"], 2)
        self.assertAlmostEqual(stats["period_mean_s"], 0.1)
        self.assertAlmostEqual(stats["bias_m"], 0.01)

    def test_record_cli(self):
        base = tmpdir(self)
        quiet(sonar_test.main, ["record", "--pc-fake", "--seconds", "1", "--out-base", str(base),
                                "--truth-m", "front=2.239"])
        run = next(base.iterdir())
        stats = json.loads((run / "analysis.json").read_text())
        self.assertEqual(set(stats), {"left", "front", "right"})
        self.assertAlmostEqual(stats["front"]["bias_m"], 0.0, delta=0.01)


class MeasurementTests(unittest.TestCase):
    def test_template_is_blocked_and_lists_missing(self):
        data = measurements.load(TEMPLATE)
        report = measurements.check(data)
        self.assertIn("motor.min_moving_duty_pct", report["missing"])
        self.assertEqual(len(report["open_checks"]), 6)
        self.assertFalse(measurements.drive_allowed(data)[0])
        self.assertIsNone(measurements.export_a2(data, allow_synthetic=False)[0])

    def test_template_geometry_is_consistent(self):
        v = measurements.load(TEMPLATE)["vehicle"]
        self.assertAlmostEqual(v["rear_axle_to_front_bumper_m"] + v["rear_axle_to_rear_bumper_m"],
                               v["bumper_length_m"])
        self.assertGreater(v["bumper_length_m"], v["body_length_m"])   # different measured objects
        self.assertEqual(measurements.check(measurements.load(TEMPLATE))["warnings"], [])

    def test_steering_from_circle_radius(self):
        data = measurements.load(FAKE)
        s = measurements.steering_summary(data)
        self.assertAlmostEqual(s["max_steering_rad"], math.atan(0.18 / 0.42))
        servo58 = next(t for t in s["tests"] if t["servo_deg"] == 58)
        self.assertAlmostEqual(servo58["car_steer"], -0.8)            # SERVO_CENTER 94 since 12/03
        self.assertEqual(servo58["expected_turn"], "left")         # same as fusion.steering_circle

    def test_circle_tests_follow_code_servo_mapping(self):
        code = measurements.line_constants()
        for path in (TEMPLATE, FAKE):
            data = measurements.load(path)
            with self.subTest(file=path.name):
                self.assertEqual(data["steering"]["servo_center_deg"], code["SERVO_CENTER"])
                tests = measurements.steering_summary(data)["tests"]
                self.assertTrue({0.4, 0.8} <= {abs(t["car_steer"]) for t in tests})
                for t in tests:
                    self.assertAlmostEqual(t["car_steer"], t["car_steer_cmd"])
        angles = measurements.circle_test_angles(measurements.load(TEMPLATE))
        self.assertEqual({k: v["applied"] for k, v in angles.items()},
                         {"-0.80": 58, "+0.80": 130, "-0.40": 76, "+0.40": 112, "-1.00": 49, "+1.00": 135})
        self.assertEqual(angles["+1.00"]["requested"], 139)            # clipped by SERVO_LIMIT

    def test_stale_circle_angle_blocks(self):
        data = self.ready()
        data["steering"]["circle_tests"][0]["servo_deg"] = 54          # 90-based angle left in the file
        self.assertTrue(any("car_steer_cmd" in b for b in measurements.check(data)["blocking"]))
        self.assertFalse(measurements.drive_allowed(data)[0])

    def test_camera_lateral_sign_line_vs_racing(self):
        self.assertAlmostEqual(measurements.lens_y_from_line_x_cm(-0.75), 0.0075)   # 7.5 mm left
        self.assertAlmostEqual(measurements.lens_y_from_line_x_cm(0.45), -0.0045)   # 4.5 mm right
        self.assertEqual(measurements.camera_check(measurements.load(FAKE))["issues"], [])
        data = measurements.load(FAKE)
        data["camera"]["lens_y_m"] = -0.0075                          # line sign copied without flipping
        issues = measurements.camera_check(data)["issues"]
        self.assertTrue(any("lens_y_m" in i and "sign" in i for i in issues), issues)
        line_45_right = {"CAMERA_X_CM": 0.45, "LENS_TO_REAR_AXLE_CM": 21.0}
        self.assertEqual(measurements.camera_check(
            {"camera": {"lens_x_m": 0.21, "lens_y_m": -0.0045}}, line_45_right)["issues"], [])
        template = measurements.load(TEMPLATE)
        self.assertEqual(measurements.camera_check(template)["issues"], [])
        template["camera"]["lens_y_m"] = None
        self.assertTrue(any("lens_y_m is not confirmed" in i for i in measurements.camera_check(template)["issues"]))

    def ready(self):
        data = measurements.load(FAKE)
        data["checks"] = {k: True for k in measurements.CHECKS}
        return data

    def test_ready_file_is_allowed(self):
        ok, reasons = measurements.drive_allowed(self.ready())
        self.assertTrue(ok, reasons)

    def test_only_json_true_counts_as_checked(self):
        for value in ("false", "true", "TODO", 1):
            data = self.ready()
            data["checks"]["safety_stop_verified"] = value
            with self.subTest(value=value):
                self.assertFalse(measurements.drive_allowed(data)[0])

    def test_wrong_turn_direction_blocks_driving(self):
        data = self.ready()
        data["steering"]["circle_tests"][0]["observed_turn"] = "right"
        self.assertTrue(any("STEER_DIR" in b for b in measurements.check(data)["blocking"]))
        self.assertFalse(measurements.drive_allowed(data)[0])

    def test_servo_mapping_must_match_line_code(self):
        code = measurements.line_constants()
        self.assertEqual(set(code), {"STEER_DIR", "SERVO_CENTER", "STEER_RANGE"})
        data = self.ready()
        data["steering"]["steer_dir"] = -code["STEER_DIR"]
        self.assertFalse(measurements.drive_allowed(data)[0])

    def test_stop_distance_uses_highest_applied_duty(self):
        data = self.ready()
        data["motor"]["min_moving_duty_pct"] = 37              # to_car_command raises 34 % -> 37 %
        self.assertEqual(measurements.fusion_max_duty(data), 37)
        needed, _ = measurements.stop_distance_needed(data, 37)
        row40 = data["motor"]["speed_table"][2]                 # next faster measured row (40 %)
        self.assertAlmostEqual(needed, round(row40["coast_stop_m"] + row40["speed_mps"] * (0.096 + 0.031)
                                             + measurements.STOP_MARGIN_M, 3))
        data["motor"]["speed_table"] = data["motor"]["speed_table"][:1]   # only 30 % measured
        ok, reasons = measurements.drive_allowed(data)
        self.assertFalse(ok)
        self.assertTrue(any("stop distance" in r for r in reasons))

    def test_negative_coast_blocks(self):
        data = self.ready()
        data["motor"]["speed_table"][1]["coast_stop_m"] = -0.001
        self.assertFalse(measurements.drive_allowed(data)[0])

    def test_speed_fit(self):
        k, dz = measurements.speed_fit([{"duty_pct": 30, "speed_mps": 0.3}, {"duty_pct": 40, "speed_mps": 0.6}])
        self.assertAlmostEqual(k, 3.0)
        self.assertAlmostEqual(dz, 0.2)
        self.assertIsNone(measurements.speed_fit([{"duty_pct": 30, "speed_mps": 0.3}]))

    def test_exports_are_valid_and_safety_distances_only_grow(self):
        from racing.control.config import ControllerConfig
        from racing.control.controller import RacingController
        from racing.fusion.params import FusionParams
        out = tmpdir(self) / "export"
        result = measurements.export(FAKE, out)
        self.assertTrue(result["a2"] and result["simulation"])
        cfg = ControllerConfig.from_json(out / "a2_controller.json")
        base = ControllerConfig.from_json(ROOT / "tests/fixtures/a2_simulation.json")
        self.assertGreaterEqual(cfg.front_stop_m, base.front_stop_m)
        with self.assertRaises(ValueError):
            RacingController(cfg, execution="hardware")              # still offline-only
        fusion, hw, perception = measurements.apply_fusion(json.loads((out / "fusion_overrides.json").read_text()))
        self.assertEqual(fusion.problems(), [])
        self.assertGreaterEqual(fusion.speed.front_stop_m, FusionParams().speed.front_stop_m)
        self.assertEqual(hw.min_moving_duty, 26)
        self.assertEqual(perception.problems(), [])
        data = measurements.load(FAKE)
        for row in data["motor"]["speed_table"]:
            row["coast_stop_m"] = 0.01                                 # tiny coast: keep the larger default
        overrides, _ = measurements.fusion_overrides(data)
        self.assertNotIn("front_stop_m", overrides["speed"])
        report = (out / "export_report.md").read_text()
        self.assertIn("max_pair_skew_s", report)                       # sequential read order warning

    def test_export_refuses_existing_output(self):
        out = tmpdir(self)
        (out / "x").write_text("keep")
        with self.assertRaises(ValueError):
            measurements.export(FAKE, out)


class RunLoggedGateTests(unittest.TestCase):
    def test_driving_runs_are_blocked(self):
        base = tmpdir(self)
        for argv in (["--out-base", str(base)],
                     ["--measurements", str(FAKE), "--out-base", str(base)]):   # fake: checks false
            with self.subTest(argv=argv), self.assertRaises(SystemExit):
                with contextlib.redirect_stderr(io.StringIO()):
                    run_logged.main(argv, open_modules=fake_modules())
        self.assertEqual(list(base.iterdir()), [])


class CameraParamsGateTests(unittest.TestCase):
    def test_camera_params_need_a_confirmed_lens_offset(self):
        base = tmpdir(self)
        data = measurements.load(TEMPLATE)
        data["camera"]["lens_y_m"] = None
        unconfirmed = tmpdir(self) / "unconfirmed.json"
        unconfirmed.write_text(json.dumps(data))
        err = io.StringIO()
        with contextlib.redirect_stderr(err), self.assertRaises(SystemExit):
            run_logged.main(["--measurements", str(unconfirmed), "--camera-params", "--out-base", str(base),
                             "--", "--dry"], open_modules=fake_modules())
        self.assertIn("lens_y_m", err.getvalue())
        self.assertEqual(list(base.iterdir()), [])


@unittest.skipUnless(HAVE_CV, "OpenCV / numpy are not installed")
class EndToEndTests(unittest.TestCase):
    def test_pc_fake_race_is_recorded_and_replays_exactly(self):
        base = tmpdir(self)
        quiet(run_logged.main, ["--pc-fake", "--measurements", str(FAKE), "--camera-params", "--out-base",
                                str(base), "--label", "t", "--", "--max-run-s", "0.5"])
        run = next(base.iterdir())
        summary = json.loads((run / "summary.json").read_text())
        self.assertGreater(summary["rows_written"]["control"], 3)
        self.assertGreater(summary["rows_written"]["actuator"], 3)
        self.assertTrue(all(float(a["motor_duty_pct"] or 0) >= 0 and a["dry"] == "1"
                            for a in read_csv(run / "actuator.csv")))
        res = replay.replay_control(run, base / "replay")
        self.assertTrue(res["fusion"]["reproduces_recording"])
        self.assertEqual(res["ticks"], summary["rows_written"]["control"])
        frames = quiet(replay.export_frames, run, base / "frames", 2)
        self.assertGreater(frames, 0)

    def test_ultrasonic_only_run_replays_both_controllers(self):
        base = tmpdir(self)
        quiet(sonar_test.main, ["record", "--pc-fake", "--seconds", "1", "--out-base", str(base)])
        run = next(base.iterdir())
        res = replay.replay_control(run, base / "replay", fusion_params=measurements.apply_fusion(
            measurements.fusion_overrides(measurements.load(FAKE))[0])[0])
        self.assertEqual(res["tick_source"], "ultrasonic")
        self.assertIsNone(res["fusion"]["error"])
        self.assertGreater(sum(res["a2"]["reason_counts"].values()), 0)


if __name__ == "__main__":
    unittest.main()
