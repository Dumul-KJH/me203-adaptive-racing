"""Hardware-free tests for the ultrasonic reader, command mapping and race loop.

GPIO, the car and the clock are replaced by fakes. These tests check the
software logic only; they do not show that the real sensors or car work.
"""
import contextlib
import io
import unittest
from dataclasses import replace

from racing.interfaces import ControlCommand, RangeSample, RangeStatus
from racing.fusion.controller import FusionController
from racing.fusion.params import FusionParams, HardwareParams
from racing.fusion.run_course import main, race, run_from_line, to_car_command
from racing.fusion.sonar import UltrasonicReader


def measured_params() -> FusionParams:
    p = FusionParams()
    p.vehicle = replace(p.vehicle, max_steering_rad=0.45)   # test value, not measured
    p.ultrasonic = replace(p.ultrasonic, side_sensor_offset_m=0.07)
    return p


class FakeClock:
    """Time advances by `tick` on every read, so busy-wait loops terminate."""

    def __init__(self, tick=1e-6):
        self.t = 100.0
        self.tick = tick

    def __call__(self):
        self.t += self.tick
        return self.t

    def sleep(self, seconds):
        self.t += seconds


class FakeGPIO:
    OUT, IN, HIGH, LOW = "out", "in", 1, 0
    SOUND = 343.0

    def __init__(self, clock, echoes):
        """echoes: echo pin -> distance in metres, "silent" or "stuck"."""
        self.clock = clock
        self.echoes = echoes
        self.windows = {}
        self.trigger_to_echo = {}
        self.cleaned = []

    def setup(self, pin, mode, initial=None):
        pass

    def link(self, trigger, echo):
        self.trigger_to_echo[trigger] = echo

    def output(self, pin, value):
        echo = self.trigger_to_echo.get(pin)
        if echo is None or value != self.LOW:
            return
        target = self.echoes[echo]
        if isinstance(target, float):
            rise = self.clock.t + 0.0004
            self.windows[echo] = (rise, rise + 2 * target / self.SOUND)
        elif target == "far":
            rise = self.clock.t + 0.0004
            self.windows[echo] = (rise, rise + 0.038)

    def input(self, pin):
        if self.echoes.get(pin) == "stuck":
            return 1
        start, end = self.windows.get(pin, (0.0, 0.0))
        return int(start <= self.clock.t < end)

    def cleanup(self, pins=None):
        self.cleaned.append(pins)


def make_reader(echo_target, clock=None):
    clock = clock or FakeClock()
    gpio = FakeGPIO(clock, {27: echo_target})
    gpio.link(17, 27)
    reader = UltrasonicReader(gpio, {"left": (17, 27)}, HardwareParams(), 1.5, clock=clock, sleep=clock.sleep)
    return reader, clock


class UltrasonicReaderTest(unittest.TestCase):
    def test_distance(self):
        reader, _ = make_reader(0.20)
        sample = reader.read("left")
        self.assertEqual(sample.status, RangeStatus.OK)
        self.assertAlmostEqual(sample.distance_m, 0.20, delta=0.005)

    def test_beyond_range_is_timeout(self):
        reader, _ = make_reader("far")
        self.assertEqual(reader.read("left").status, RangeStatus.TIMEOUT)

    def test_no_answer_is_invalid(self):
        reader, _ = make_reader("silent")
        self.assertEqual(reader.read("left").status, RangeStatus.INVALID)

    def test_stuck_echo_is_invalid(self):
        reader, _ = make_reader("stuck")
        self.assertEqual(reader.read("left").status, RangeStatus.INVALID)

    def test_pings_are_spaced(self):
        reader, _ = make_reader(0.20)
        first = reader.read("left").captured_at_s
        second = reader.read("left").captured_at_s
        self.assertGreaterEqual(second - first, HardwareParams().ping_interval_s)


class CommandMappingTest(unittest.TestCase):
    def test_left_command_turns_car_left(self):
        # ControlCommand: left positive. Car.steer: right positive.
        steer, _ = to_car_command(ControlCommand(0.3, 0.2), 0.4, HardwareParams(steer_at_max=0.8))
        self.assertAlmostEqual(steer, -0.4)   # half of max steering -> half of 0.8
        steer, _ = to_car_command(ControlCommand(0.3, -0.2), 0.4, HardwareParams(steer_at_max=0.8))
        self.assertAlmostEqual(steer, 0.4)

    def test_max_steering_maps_to_servo_80_percent(self):
        # max_steering_rad -> Car.steer 0.8 -> servo 90 + 0.8 * 45 = 126 deg.
        steer, _ = to_car_command(ControlCommand(0.3, -0.4), 0.4, HardwareParams(steer_at_max=0.8))
        self.assertAlmostEqual(steer, 0.8)
        self.assertAlmostEqual(90 + 45 * steer, 126.0)

    def test_default_uses_full_servo_range(self):
        steer, _ = to_car_command(ControlCommand(0.3, -0.4), 0.4, HardwareParams())
        self.assertAlmostEqual(steer, 1.0)

    def test_steer_is_clipped(self):
        steer, _ = to_car_command(ControlCommand(0.3, 1.0), 0.4, HardwareParams(steer_at_max=0.8))
        self.assertEqual(steer, -0.8)

    def test_duty_mapping(self):
        hw = HardwareParams()
        self.assertEqual(to_car_command(ControlCommand(0.0, 0.0), 0.4, hw)[1], 0.0)
        self.assertAlmostEqual(to_car_command(ControlCommand(0.34, 0.0), 0.4, hw)[1], 34.0)
        self.assertEqual(to_car_command(ControlCommand(0.1, 0.0), 0.4, hw)[1], hw.min_moving_duty)
        self.assertEqual(to_car_command(ControlCommand(0.9, 0.0), 0.4, hw)[1], hw.max_duty)


class HardwareParamsTest(unittest.TestCase):
    def test_front_pins_required_for_driving(self):
        self.assertEqual(HardwareParams().front_pins, (23, 24))     # wired: physical pins 16 / 18
        self.assertEqual(HardwareParams().problems(require_front=True), [])
        hw = HardwareParams(front_pins=(None, None))
        self.assertTrue(hw.problems(require_front=True))
        self.assertEqual(hw.problems(require_front=False), [])

    def test_bad_pins_rejected(self):
        hw = HardwareParams(front_pins=(23, 24))
        self.assertTrue(replace(hw, front_pins=(12, 24)).problems())   # motor PWM pin
        self.assertTrue(replace(hw, front_pins=(17, 24)).problems())   # duplicate
        self.assertTrue(replace(hw, front_pins=(23, 40)).problems())   # not a BCM pin


class FakeCar:
    def __init__(self):
        self.steers, self.drives = [], []

    def steer(self, value):
        self.steers.append(value)

    def drive(self, value):
        self.drives.append(value)


class FakeSonar:
    def __init__(self, clock, readings, interval=0.032):
        self.clock = clock
        self.readings = readings
        self.interval = interval
        self.names = tuple(readings)

    def read(self, name):
        self.clock.sleep(self.interval)
        value = self.readings[name]
        if value is None:
            return RangeSample(self.clock.t, RangeStatus.TIMEOUT)
        return RangeSample(self.clock.t, RangeStatus.OK, value)


def run_race(readings, max_run_s=1.0):
    clock = FakeClock(tick=0.0)
    car = FakeCar()
    lines = []
    race(car, True, FakeSonar(clock, readings), FusionController(measured_params()), HardwareParams(),
         max_run_s, clock=clock, echo=lines.append)
    return car, lines


class RaceLoopTest(unittest.TestCase):
    def test_drives_and_steers_away_from_left_wall(self):
        # Car is left of centre (left wall closer): steer right, i.e. Car.steer > 0.
        car, lines = run_race({"left": 0.12, "front": 1.2, "right": 0.19})
        self.assertGreater(car.steers[-1], 0)
        self.assertTrue(any(d >= HardwareParams().min_moving_duty for d in car.drives))
        self.assertEqual(car.drives[-1], 0)
        self.assertIn("ultrasonic-only", lines[0])

    def test_front_wall_stops(self):
        car, _ = run_race({"left": 0.155, "front": 0.08, "right": 0.155})
        self.assertTrue(all(d == 0 for d in car.drives))

    def test_without_front_sensor_keeps_creeping_in_corridor(self):
        car, _ = run_race({"left": 0.155, "right": 0.155})
        self.assertTrue(any(d > 0 for d in car.drives))

    def test_time_limit_ends_loop(self):
        car, _ = run_race({"left": 0.155, "front": 1.2, "right": 0.155}, max_run_s=0.5)
        self.assertLess(len(car.steers), 0.5 / 0.032 + 2)


class HandOffTest(unittest.TestCase):
    def test_line_stage_calls_racing_on_green(self):
        calls = []

        def fake_line_main(argv, on_green):
            calls.append(argv)
            on_green("car", True)

        def on_green(car, dry):
            calls.append((car, dry))

        run_from_line(fake_line_main, dry=True, show=True, on_green=on_green)
        self.assertEqual(calls, [["--dry", "--show"], ("car", True)])

    def test_main_refuses_unmeasured_values(self):
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                unmeasured = FusionParams()
                unmeasured.vehicle = replace(unmeasured.vehicle, max_steering_rad=None)
                main(["--dry"], fusion=unmeasured)   # steering angle not measured
            with self.assertRaises(SystemExit):
                main([], fusion=measured_params(),   # front pins not set for a real run
                     hw=HardwareParams(front_pins=(None, None)))


if __name__ == "__main__":
    unittest.main()
