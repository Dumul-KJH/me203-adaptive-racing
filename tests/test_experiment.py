"""Experiment runner: steering map, profiles, supervisor, race session, analysis, runner (PC, no hardware)."""
import contextlib
import hashlib
import io
import json
import math
import os
import shutil
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from racing.field import analysis, experiment, measurements as M, profiles as P
from racing.field.hardware import open_fake
from racing.field.hooks import RecordingCarProxy, patched
from racing.field.race_session import CommandAdapter, run_race
from racing.field.recorder import RunRecorder, read_csv
from racing.field.steering_map import ServoMapping, map_from_circle_tests
from racing.field.supervisor import SupervisedController, SupervisorParams, SupervisorStop
from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, TrackState

ROOT = Path(__file__).resolve().parents[1]
FAKE = ROOT / "tests" / "fixtures" / "field_measurements_fake.json"
REAL = ROOT / "config" / "field_measurements.json"        # 12/03: only +/-0.8 circles measured
SENSORS = ("left", "front", "right")


def quiet(fn, *args, **kwargs):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*args, **kwargs)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ---------------------------------------------------------------------------
# Steering map (94 deg centre, clipping, asymmetric 12/03 circles)
# ---------------------------------------------------------------------------

class DryStartModeTests(unittest.TestCase):
    def test_priority_start_modes(self):
        check = experiment.dry_start_problems
        self.assertEqual(check({"PRIORITY_STRAIGHT": 80, "START_WAIT": 12},
                               "max_run_s", True), [])
        self.assertEqual(check({"PRIORITY_STRAIGHT": 6, "PRIORITY_PREPARE": 4},
                               "max_run_s", True), [])

    def test_priority_rejects_wrong_modes_and_incomplete_run(self):
        check = experiment.dry_start_problems
        for modes, reason in (
            ({"START_WAIT": 80}, "max_run_s"),
            ({"PRIORITY_STRAIGHT": 9}, "max_run_s"),
            ({"PRIORITY_CAMERA_TURN": 80}, "max_run_s"),
            ({"US_ONLY": 80}, "max_run_s"),
            ({"PRIORITY_STRAIGHT": 80}, "ctrl-c"),
        ):
            self.assertTrue(check(modes, reason, True))

    def test_legacy_gate_unchanged(self):
        check = experiment.dry_start_problems
        self.assertEqual(check({"US_ONLY": 6, "TARGET_STRAIGHT": 4}, "max_run_s"), [])
        self.assertTrue(check({"PRIORITY_STRAIGHT": 80}, "max_run_s"))
        self.assertTrue(check({"US_ONLY": 80}, "ctrl-c"))


class SteeringMapTests(unittest.TestCase):
    def setUp(self):
        self.data = M.load(REAL)

    def test_servo_centre_94_and_clipping(self):
        servo = M.servo_mapping(self.data)
        self.assertEqual((servo.center_deg, servo.range_deg, servo.direction), (94.0, 45.0, 1))
        self.assertEqual(servo.requested(-0.8), 58)
        self.assertEqual(servo.requested(0.8), 130)
        self.assertEqual(servo.requested(1.0), 139)
        self.assertEqual(servo.applied(1.0), 135)               # SERVO_LIMIT
        self.assertTrue(servo.clipped(1.0))
        self.assertFalse(servo.clipped(-1.0))                   # 49 deg is inside 45..135
        self.assertAlmostEqual(servo.effective_steer(1.0), 41 / 45)

    def test_measured_08_is_asymmetric(self):
        smap = M.steering_map(self.data, 0.8)
        left, how_l = smap.side_max("left")
        right, how_r = smap.side_max("right")
        self.assertEqual((how_l, how_r), ("measured", "measured"))
        self.assertAlmostEqual(left, math.atan(0.18 / 0.5475), places=6)
        self.assertAlmostEqual(right, math.atan(0.18 / 0.465), places=6)
        self.assertAlmostEqual(smap.max_steering_rad(), left)  # weaker side limits the controller

    def test_same_wheel_angle_needs_less_right_steer(self):
        smap = M.steering_map(self.data, 0.8)
        top = smap.max_steering_rad()
        left_cmd, info = smap.to_car_steer(top)
        right_cmd, _ = smap.to_car_steer(-top)
        self.assertAlmostEqual(left_cmd, -0.8)
        self.assertEqual(info["side"], "left")
        self.assertTrue(0.6 < right_cmd < 0.8)
        wheel, how = smap.wheel_angle(right_cmd)
        self.assertAlmostEqual(-wheel, top, places=6)
        self.assertEqual(how, "interpolated")

    def test_10_is_extrapolated_and_never_used_as_measured(self):
        smap = M.steering_map(self.data, 1.0)
        self.assertEqual(smap.limit_provenance(), {"left": "extrapolated", "right": "extrapolated"})
        self.assertIsNone(smap.max_steering_rad())
        self.assertIsNotNone(smap.max_steering_rad(allow_extrapolated=True))
        summary = M.steering_summary(self.data, 1.0)
        self.assertIsNone(summary["max_steering_rad"])
        self.assertIsNotNone(summary["max_steering_rad_estimate"])

    def test_half_steer_is_interpolated(self):
        self.assertEqual(M.steering_map(self.data, 0.8).wheel_angle(-0.4)[1], "interpolated")

    def test_full_lock_and_saturation(self):
        smap = M.steering_map(self.data, 0.8)
        top = smap.max_steering_rad()
        cmd, info = smap.to_car_steer(-top, command_max=top, full_lock_at_max=True)
        self.assertEqual(cmd, 0.8)                          # stronger right side used fully in corners
        self.assertTrue(info["full_lock"])
        cmd, info = smap.to_car_steer(0.6)
        self.assertEqual(cmd, -0.8)
        self.assertTrue(info["saturated"])

    def test_wrong_direction_circle_is_dropped(self):
        tests = [{"car_steer_cmd": -0.8, "observed_turn": "right", "rear_axle_radius_m": 0.5}]
        smap = map_from_circle_tests(tests, 0.18, ServoMapping(), 0.8)
        self.assertEqual(smap.left, [])
        self.assertIsNone(smap.max_steering_rad())

    def test_fusion_overrides_set_steer_at_max_with_the_angle(self):
        ov, _ = M.fusion_overrides(self.data, 0.8)
        self.assertEqual(ov["hardware"]["steer_at_max"], 0.8)
        self.assertAlmostEqual(ov["vehicle"]["max_steering_rad"], M.steering_map(self.data, 0.8).max_steering_rad())
        ov, _ = M.fusion_overrides(self.data, 1.0)          # not measured: neither is overridden
        self.assertNotIn("steer_at_max", ov.get("hardware", {}))
        self.assertNotIn("max_steering_rad", ov.get("vehicle", {}))


# ---------------------------------------------------------------------------
# Profiles: duty cap == stop-distance duty, blockers
# ---------------------------------------------------------------------------

class ProfileTests(unittest.TestCase):
    def test_slow08_cap_is_the_stop_distance_duty(self):
        data = M.load(FAKE)
        res = P.resolve(data, "slow-08")
        self.assertEqual(res.blockers, [])
        self.assertEqual(res.duty_cap, 30)
        self.assertEqual(res.hw.max_duty, 30)
        self.assertEqual(res.stop_needed_m, M.stop_distance_needed(data, 30)[0])
        self.assertGreaterEqual(res.fusion.speed.front_stop_m, res.stop_needed_m)
        self.assertEqual(res.supervisor.front_stop_m, res.fusion.speed.front_stop_m)
        self.assertAlmostEqual(res.supervisor.v_max_mps, 0.45 * P.SPEED_MARGIN)
        self.assertEqual(res.hw.steer_at_max, 0.8)
        self.assertEqual(res.hw.min_moving_duty, 26)
        self.assertAlmostEqual(res.fusion.vehicle.max_steering_rad, res.steering_map.max_steering_rad())

    def test_base08_uses_34_and_its_own_stop_distance(self):
        data = M.load(FAKE)
        res = P.resolve(data, "base-08")
        self.assertEqual(res.duty_cap, 34)
        self.assertEqual(res.stop_needed_m, M.stop_distance_needed(data, 34)[0])
        self.assertGreater(res.stop_needed_m, P.resolve(data, "slow-08").stop_needed_m)

    def test_min_duty_above_cap_blocks(self):
        data = M.load(FAKE)
        data["motor"]["min_moving_duty_pct"] = 36
        res = P.resolve(data, "base-08")
        self.assertTrue(any("above the profile cap" in b for b in res.blockers), res.blockers)

    def test_10_profiles_blocked_until_circles_at_10(self):
        res = P.resolve(M.load(FAKE), "slow-10")
        self.assertTrue(any("circle" in b for b in res.blockers), res.blockers)

    def test_nothing_measured_blocks(self):
        res = P.resolve(M.load(REAL), "slow-08")
        text = " ".join(res.blockers)
        self.assertIn("min_moving_duty_pct", text)
        self.assertIsNone(res.supervisor)

    def test_front_stop_never_shrinks(self):
        from racing.fusion.params import FusionParams
        base = FusionParams()
        base.speed = replace(base.speed, front_stop_m=0.3)
        res = P.resolve(M.load(FAKE), "slow-08", base_fusion=base)
        self.assertEqual(res.fusion.speed.front_stop_m, 0.3)

    def test_duties_to_measure(self):
        data = M.load(REAL)
        self.assertEqual(P.duties_to_measure(data, P.PROFILES["slow-08"]), [])   # min duty first
        data["motor"]["min_moving_duty_pct"] = 29
        self.assertEqual(P.duties_to_measure(data, P.PROFILES["slow-08"]), [31.0])
        self.assertEqual(P.duties_to_measure(data, P.PROFILES["base-08"]), [34.0])


# ---------------------------------------------------------------------------
# Supervisor (stub inner controller)
# ---------------------------------------------------------------------------

class StubInner:
    def __init__(self, pwm=0.3, turn_dir=0, turn_source=""):
        from racing.fusion.params import FusionParams
        self.p = FusionParams()
        self.pwm, self.turn_dir, self.turn_source = pwm, turn_dir, turn_source
        self.seen = []
        self.reset()

    def reset(self):
        from racing.fusion.controller import StepDebug
        self.debug = StepDebug()

    def step(self, sensors, track, now_s):
        from racing.fusion.controller import StepDebug
        self.seen.append(sensors)
        self.debug = StepDebug(mode="US_ONLY")
        self.debug.turn_dir, self.debug.turn_source = self.turn_dir, self.turn_source
        self.debug.left_ok = self.debug.right_ok = True
        return ControlCommand(self.pwm, 0.0)


def ok(t, d):
    return RangeSample(t, RangeStatus.OK, d)


def st(t, status):
    return RangeSample(t, status)


class SupervisorTests(unittest.TestCase):
    def make(self, inner=None, **kw):
        params = dict(front_stop_m=0.25, v_max_mps=0.5, front_reliable_range_m=1.5)
        params.update(kw)
        self.inner = inner or StubInner()
        return SupervisedController(self.inner, SupervisorParams(**params))

    def step(self, sup, left, front, right, now):
        return sup.step(SensorData(left, front, right), TrackState(now), now)

    def test_single_side_timeout_is_held_not_open(self):
        sup = self.make()
        self.step(sup, ok(1.0, 0.15), ok(1.0, 1.0), ok(1.0, 0.15), 1.0)
        self.step(sup, st(1.05, RangeStatus.TIMEOUT), ok(1.0, 1.0), ok(1.0, 0.15), 1.05)
        self.assertEqual(self.inner.seen[-1].left.status, RangeStatus.OK)
        self.assertEqual(self.inner.seen[-1].left.captured_at_s, 1.0)     # original time stamp
        self.assertEqual(sup.debug.side_held, "left")
        self.step(sup, st(1.1, RangeStatus.TIMEOUT), ok(1.0, 1.0), ok(1.0, 0.15), 1.1)
        self.assertEqual(self.inner.seen[-1].left.status, RangeStatus.TIMEOUT)   # confirmed

    def test_front_unknown_stops_even_with_both_side_walls(self):
        sup = self.make()
        out = self.step(sup, ok(1.0, 0.15), st(0.0, RangeStatus.MISSING), ok(1.0, 0.15), 1.0)
        self.assertEqual(out.motor_pwm, 0.0)
        self.assertEqual(sup.debug.stop_reason, "FRONT_UNKNOWN")

    def test_front_timeout_counts_as_measured_range_only_if_measured(self):
        sup = self.make()
        out = self.step(sup, ok(1.0, 0.15), st(1.0, RangeStatus.TIMEOUT), ok(1.0, 0.15), 1.0)
        self.assertEqual(out.motor_pwm, 0.3)
        sup = self.make(front_reliable_range_m=None)
        out = self.step(sup, ok(1.0, 0.15), st(1.0, RangeStatus.TIMEOUT), ok(1.0, 0.15), 1.0)
        self.assertEqual(out.motor_pwm, 0.0)
        self.assertEqual(sup.debug.stop_reason, "FRONT_UNKNOWN")

    def test_front_bound_shrinks_with_worst_case_travel(self):
        sup = self.make()
        self.assertEqual(self.step(sup, ok(1.0, 0.15), ok(1.0, 0.5), ok(1.0, 0.15), 1.0).motor_pwm, 0.3)
        for now in (1.2, 1.4):                                  # front not read again (same sample)
            self.step(sup, ok(now, 0.15), ok(1.0, 0.5), ok(now, 0.15), now)
        out = self.step(sup, ok(1.6, 0.15), ok(1.0, 0.5), ok(1.6, 0.15), 1.6)  # 0.5 - 0.5 x 0.6 = 0.2
        self.assertEqual(out.motor_pwm, 0.0)
        self.assertEqual(sup.debug.stop_reason, "FRONT_CLEARANCE")

    def test_sensor_fault_latches_and_ends_the_run(self):
        sup = self.make()
        t = 1.0
        with self.assertRaises(SupervisorStop) as ctx:
            for i in range(6):
                t += 0.03
                self.step(sup, ok(t, 0.15), st(t, RangeStatus.INVALID), ok(t, 0.15), t)
        self.assertIn("SENSOR_FAULT_FRONT", ctx.exception.reason)

    def test_loop_delay_stops_then_latches(self):
        sup = self.make()
        self.step(sup, ok(1.0, 0.15), ok(1.0, 1.0), ok(1.0, 0.15), 1.0)
        out = self.step(sup, ok(1.3, 0.15), ok(1.3, 1.0), ok(1.3, 0.15), 1.3)
        self.assertEqual(out.motor_pwm, 0.0)
        self.assertEqual(sup.debug.stop_reason, "LOOP_DELAY")
        with self.assertRaises(SupervisorStop) as ctx:
            for t in (1.6, 1.9):
                self.step(sup, ok(t, 0.15), ok(t, 1.0), ok(t, 0.15), t)
        self.assertIn("LOOP_DELAY_REPEATED", ctx.exception.reason)

    def test_all_stale(self):
        sup = self.make()
        for now in (1.0, 1.2, 1.4):
            self.step(sup, ok(1.0, 0.15), ok(1.0, 1.4), ok(1.0, 0.15), now)
        out = self.step(sup, ok(1.0, 0.15), ok(1.0, 1.4), ok(1.0, 0.15), 1.5)
        self.assertEqual((out.motor_pwm, sup.debug.stop_reason), (0.0, "ALL_STALE"))

    def test_side_contact(self):
        sup = self.make()
        out = self.step(sup, ok(1.0, 0.02), ok(1.0, 1.0), ok(1.0, 0.2), 1.0)
        self.assertEqual((out.motor_pwm, sup.debug.stop_reason), (0.0, "SIDE_CONTACT_LEFT"))

    def test_turn_needs_open_side_evidence(self):
        sup = self.make(StubInner(turn_dir=1, turn_source="ultrasonic"))
        out = self.step(sup, ok(1.0, 0.15), ok(1.0, 1.0), ok(1.0, 0.15), 1.0)
        self.assertEqual((out.motor_pwm, sup.debug.stop_reason), (0.0, "TURN_LEFT_UNCONFIRMED"))
        sup = self.make(StubInner(turn_dir=1, turn_source="ultrasonic"))
        out = self.step(sup, ok(1.0, 0.6), ok(1.0, 1.0), ok(1.0, 0.15), 1.0)
        self.assertEqual(out.motor_pwm, 0.3)

    def test_long_stop_ends_run_and_never_adds_output(self):
        sup = self.make(StubInner(pwm=0.0))
        t = 1.0
        with self.assertRaises(SupervisorStop):
            while t < 4.0:
                out = self.step(sup, ok(t, 0.15), ok(t, 1.0), ok(t, 0.15), t)
                self.assertEqual(out.motor_pwm, 0.0)
                t += 0.1

    def test_invalid_parameters_refused(self):
        with self.assertRaises(ValueError):
            self.make(v_max_mps=0.0)


# ---------------------------------------------------------------------------
# Race session: adapter, camera failure, Ctrl+C / exception -> motor 0
# ---------------------------------------------------------------------------

class RaceSessionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.res = P.resolve(M.load(FAKE), "slow-08")

    def tearDown(self):
        self.tmp.cleanup()

    def hardware(self, rec):
        hw = open_fake(dry=False, sensors=SENSORS, front_m=2.0, max_range_m=self.res.fusion.ultrasonic.max_range_m)
        hw.car = RecordingCarProxy(hw.car, rec)
        return hw

    def test_adapter_floor_cap_and_log(self):
        with RunRecorder(self.dir / "a", video=False) as rec:
            adapter = CommandAdapter(self.res.steering_map, self.res.hw, rec)
            steer, duty = adapter(ControlCommand(0.2, 0.0), self.res.fusion.vehicle.max_steering_rad)
            self.assertEqual(duty, self.res.hw.min_moving_duty)          # 20 % raised to the minimum
            steer, duty = adapter(ControlCommand(0.5, 0.0), self.res.fusion.vehicle.max_steering_rad)
            self.assertEqual(duty, self.res.duty_cap)                     # 50 % capped
            self.assertEqual(adapter(ControlCommand(0.0, 0.1), 0.3)[1], 0.0)
        rows = read_csv(self.dir / "a" / "command.csv")
        self.assertEqual([r["duty_floor_raised"] for r in rows], ["1", "0", "0"])
        self.assertEqual([r["duty_capped"] for r in rows], ["0", "1", "0"])

    def test_fake_race_ends_with_motor_zero(self):
        rec = RunRecorder(self.dir / "r", video=False)
        hw = self.hardware(rec)
        rec.clock = hw.clock
        end = run_race(hw, self.res, rec, self.dir / "r", False, 30.0, echo=lambda *a: None)
        rec.close()
        self.assertTrue(end["end_reason"].startswith("supervisor"), end)
        self.assertEqual(hw.world.duty, 0)
        self.assertGreater(end["commands"], 10)
        drives = [r for r in read_csv(self.dir / "r" / "actuator.csv") if r["call"] == "drive"]
        self.assertEqual(float(drives[-1]["requested"]), 0.0)
        self.assertTrue((self.dir / "r" / "b" / "race.csv").exists())

    def test_camera_error_does_not_stop_the_race(self):
        def broken():
            raise RuntimeError("no camera")
        rec = RunRecorder(self.dir / "c", video=False)
        hw = self.hardware(rec)
        rec.clock = hw.clock
        end = run_race(hw, self.res, rec, self.dir / "c", False, 30.0, camera_factory=broken, echo=lambda *a: None)
        rec.close()
        self.assertIn("no camera", end["camera"]["error"])
        self.assertTrue(end["end_reason"].startswith("supervisor"))
        events = [e["event"] for e in read_csv(self.dir / "c" / "events.csv")]
        self.assertIn("camera_error", events)

    def _interrupting(self, hw, error, after=20):
        sonar, count = hw.sonar, {"n": 0}

        class Sonar:
            names = sonar.names

            def read(self, name):
                count["n"] += 1
                if count["n"] > after:
                    raise error
                return sonar.read(name)
        hw.sonar = Sonar()

    def test_ctrl_c_and_exception_set_motor_zero(self):
        rec = RunRecorder(self.dir / "k", video=False)
        hw = self.hardware(rec)
        rec.clock = hw.clock
        self._interrupting(hw, KeyboardInterrupt())
        end = run_race(hw, self.res, rec, self.dir / "k", False, 30.0, echo=lambda *a: None)
        self.assertEqual(end["end_reason"], "ctrl-c")
        self.assertEqual(hw.world.duty, 0)
        rec.close()
        rec = RunRecorder(self.dir / "e", video=False)
        hw = self.hardware(rec)
        rec.clock = hw.clock
        self._interrupting(hw, OSError("gpio"))
        with self.assertRaises(OSError):
            run_race(hw, self.res, rec, self.dir / "e", False, 30.0, echo=lambda *a: None)
        self.assertEqual(hw.world.duty, 0)
        rec.close()
        self.assertIn("exception", [e["event"] for e in read_csv(self.dir / "e" / "events.csv")])


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------

class AnalysisTests(unittest.TestCase):
    def test_analysis_merge_report_and_observations(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / "run"
            res = P.resolve(M.load(FAKE), "slow-08")
            rec = RunRecorder(run, video=False, metadata={"profile": res.summary(), "dry": False})
            hw = open_fake(dry=False, sensors=SENSORS, front_m=2.0, max_range_m=res.fusion.ultrasonic.max_range_m)
            rec.clock = hw.clock
            hw.car = RecordingCarProxy(hw.car, rec)
            run_race(hw, res, rec, run, False, 30.0, echo=lambda *a: None)
            rec.close()
            a = analysis.write(run)
            self.assertEqual(a["profile"], "slow-08")
            self.assertGreater(a["control_steps"], 10)
            self.assertGreater(a["merged_rows"], a["control_steps"])
            self.assertIsNotNone(a["control_period_s"]["p95"])
            self.assertTrue(a["stop_reasons"]["entries"])                 # how the run ended is visible
            self.assertIsNone(a["observations"]["laps"])                  # never guessed
            for name in ("analysis.json", "run_report.md", "merged.csv"):
                self.assertTrue((run / name).exists(), name)
            analysis.observe(run, 2, 0, "clean")
            self.assertEqual(analysis.write(run)["observations"]["laps"], 2)

    def test_empty_run_folder(self):
        with tempfile.TemporaryDirectory() as tmp:
            a = analysis.analyze(Path(tmp))
            self.assertIsNone(a["race_s"])
            self.assertEqual(a["control_steps"], 0)


# ---------------------------------------------------------------------------
# Runner
# ---------------------------------------------------------------------------

class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.meas = self.dir / "field_measurements.json"
        shutil.copy2(REAL, self.meas)
        self.base = self.dir / "sessions"
        self.lines = []

    def tearDown(self):
        self.tmp.cleanup()

    def run_main(self, *argv, script=None):
        return quiet(experiment.main, ["--measurements", str(self.meas), "--out-base", str(self.base),
                                       "--max-run-s", "20", "--dry-seconds", "4", *argv],
                     echo=lambda *a: self.lines.append(" ".join(map(str, a))), script=script)

    def session(self):
        return sorted(self.base.glob("*/state.json"))[-1].parent

    def test_pc_fake_full_rehearsal(self):
        before = digest(self.meas)
        self.assertEqual(self.run_main("--pc-fake"), 0, "\n".join(self.lines[-30:]))
        self.assertEqual(digest(self.meas), before)                       # real file never touched
        root = self.session()
        state = json.loads((root / "state.json").read_text())
        for step in ("preflight", "wiring", "steer", "motor", "ctrl-c", "sonar-cycle", "sonar-range", "min-duty",
                     "gate", "dry"):
            self.assertEqual(state["steps"][step]["status"], "done", step)
        data = json.loads((root / "measurements.json").read_text())
        self.assertTrue(all(data["checks"].values()))
        self.assertTrue(all(e["pc_fake"] for e in data["check_log"]))
        self.assertIn("PC-FAKE", data["sources"]["motor.min_moving_duty_pct"])
        self.assertTrue(list(root.glob("measurements.backup-*.json")))
        races = [r for r in state["runs"] if not r["dry"]]
        self.assertEqual(len(races), 1)
        race = Path(races[0]["run_dir"])
        for name in ("analysis.json", "run_report.md", "merged.csv", "summary.json", "observations.json"):
            self.assertTrue((race / name).exists(), name)
        cfg = json.loads((race / "config.json").read_text())
        self.assertEqual(cfg["mode"], "practice")
        self.assertIn("commit", cfg["git"])
        self.assertEqual(cfg["hardware_params"]["max_duty"], cfg["profile"]["duty_cap_pct"])
        self.assertFalse((self.base / ".experiment.lock").exists())

    def test_failed_step_then_resume_skips_done_steps(self):
        self.assertEqual(self.run_main("--pc-fake", script={"confirm-motor": "n"}), 2)
        root = self.session()
        state = json.loads((root / "state.json").read_text())
        self.assertEqual(state["steps"]["motor"]["status"], "failed")
        self.assertNotIn("dry", state["steps"])
        data = json.loads((root / "measurements.json").read_text())
        self.assertFalse(data["checks"]["motor_direction_verified"])
        self.assertEqual(self.run_main("--pc-fake", "--resume"), 0, "\n".join(self.lines[-20:]))
        self.assertEqual(len(list(root.glob("*_wiring*"))), 1)               # not repeated
        self.assertEqual(len(list(root.glob("*_motor-bench*"))), 2)          # repeated after failing

    def test_dry_mode_never_drives(self):
        self.assertEqual(self.run_main("--pc-fake", "--dry"), 0, "\n".join(self.lines[-20:]))
        root = self.session()
        self.assertFalse(list(root.glob("*_steer-check")))
        self.assertFalse(list(root.glob("*_min-duty-*")))
        self.assertFalse(list(root.glob("*_race*")))
        dry = next(root.glob("*_dry"))
        drives = [r for r in read_csv(dry / "actuator.csv") if r["call"] == "drive"]
        self.assertTrue(drives and all(r["dry"] == "1" for r in drives))

    def test_real_mode_on_a_pc_is_blocked_before_any_output(self):
        if Path("/proc/device-tree/model").exists():
            self.skipTest("running on a board")
        self.assertEqual(self.run_main(), 2)
        self.assertTrue(any("not a Raspberry Pi" in line for line in self.lines))
        root = self.session()
        self.assertEqual([p.name for p in root.iterdir() if p.is_dir()], [])

    def test_ctrl_c_during_a_step(self):
        def interrupted(ctx):
            raise KeyboardInterrupt
        with patched(experiment, step_sonar_cycle=interrupted):
            self.assertEqual(self.run_main("--pc-fake"), 130)
        state = json.loads((self.session() / "state.json").read_text())
        self.assertEqual(state["steps"]["sonar-cycle"]["status"], "interrupted")
        self.assertFalse((self.base / ".experiment.lock").exists())

    def test_opened_closes_hardware_on_error(self):
        session = experiment.Session.create(self.base, {"profile": "slow-08", "pc_fake": True})
        store = experiment.Store(self.meas, "test")
        args = experiment.build_parser().parse_args(["--pc-fake"])
        ctx = experiment.Ctx(args, experiment.UI(True, echo=lambda *a: None), session, store, lambda *a: None)
        holder = {}
        with self.assertRaises(RuntimeError):
            with ctx.opened("x", dry=False, sensors=("front",)) as (hw, rec, run_dir):
                holder["hw"] = hw
                hw.car.drive(30)
                raise RuntimeError("boom")
        self.assertEqual(holder["hw"].world.duty, 0)
        events = [e["event"] for e in read_csv(run_dir / "events.csv")]
        self.assertIn("abort", events)

    def test_gate_blocks_open_checks_and_store_backs_up(self):
        res, blockers, _ = experiment.gate(M.load(REAL), "slow-08", False)
        self.assertTrue(any("checks.sensor_wiring_verified" in b for b in blockers))
        store = experiment.Store(self.meas, "test")
        before = self.meas.read_text()
        data = store.load()
        data["track_id"] = "lab"
        backup = store.save(data, "test")
        self.assertEqual(backup.read_text(), before)
        self.assertEqual(store.load()["track_id"], "lab")
        self.assertEqual(store.load()["update_log"][-1]["backup"], str(backup))

    def test_steering_check_at_08_not_reused_for_10(self):
        session = experiment.Session.create(self.base, {"profile": "slow-10", "pc_fake": True})
        ctx = experiment.Ctx(experiment.build_parser().parse_args([]), experiment.UI(True, echo=lambda *a: None),
                             session, experiment.Store(self.meas, "t"), lambda *a: None)
        self.assertFalse(experiment._reusable(ctx, "steering_direction_verified", {"evidence": {"limit": 0.8}}))
        self.assertTrue(experiment._reusable(ctx, "steering_direction_verified", {"evidence": {"limit": 1.0}}))
        self.assertTrue(experiment._reusable(ctx, "motor_direction_verified", {"evidence": {}}))

    def test_lock_refuses_a_second_runner(self):
        lock = experiment.Lock(self.base)
        self.base.mkdir(parents=True, exist_ok=True)
        lock.path.write_text(str(os.getppid()))
        self.assertIn("another experiment runner", lock.acquire())
        lock.release()
        self.assertIsNone(lock.acquire())
        lock.release()

    def test_status_and_analyze_commands(self):
        out = []
        self.assertEqual(experiment.main(["status", "--measurements", str(FAKE), "--out-base", str(self.base)],
                                         echo=out.append), 0)
        self.assertTrue(any("slow-08" in line for line in out))
        self.assertTrue(any("measured" in line for line in out))

    def test_line_pins_match_reserved(self):
        from racing.fusion.params import HardwareParams
        pins = experiment.line_pins()
        self.assertEqual(pins, {"DIR_PIN": 16, "PWM_PIN": 12, "SERVO_PIN": 13})
        self.assertEqual(set(pins.values()), set(HardwareParams().reserved_pins))
        self.assertEqual((HardwareParams().left_pins, HardwareParams().front_pins, HardwareParams().right_pins),
                         ((5, 6), (23, 24), (17, 27)))


if __name__ == "__main__":
    unittest.main()
