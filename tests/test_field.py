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

    class Car:
        def __init__(self, dry):
            self.dry, self.speed = dry, 0.0

        def steer(self, s):
            return 90 + 45 * s

        def drive(self, s):
            self.speed = s

        def close(self):
            pass
    line.Car = Car
    line.PiCam = type("PiCam", (), {"read": lambda self: None, "close": lambda self: None})
    line.detect_line = lambda small, view, mask=None: {"found": False}
    line.detect_light = lambda small: {"red": 0, "green": 0, "red_bot": -1, "green_bot": -1}
    line.FinishAlignment = type("FinishAlignment", (), {"update": lambda self, *a: None, "state": "FOLLOW"})
    rc = types.ModuleType("fake_rc")
    rc.race = lambda *a, **k: None
    rc._make_sonar = lambda *a, **k: None
    rc.FusionController = type("FusionController", (), {"step": lambda self, *a: None})
    return line, rc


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
        servo54 = next(t for t in s["tests"] if t["servo_deg"] == 54)
        self.assertAlmostEqual(servo54["car_steer"], -0.8)
        self.assertEqual(servo54["expected_turn"], "left")         # same as fusion.steering_circle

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
