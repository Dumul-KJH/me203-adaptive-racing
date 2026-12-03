"""Open the car's hardware through the EXISTING team code, or PC fakes.

Real hardware (Raspberry Pi only):
    motor / servo  racing.course.line_tracing_low_mount.Car   (BCM 16 / 12 / 13)
    ultrasonics    racing.fusion.sonar.UltrasonicReader        (pins in fusion HardwareParams)
    camera         racing.course.line_tracing_low_mount.PiCam  (Picamera2, 640x480, 30 fps)
No pin, duty conversion or camera setting is defined here.

``--pc-fake`` replaces them with a 1-D world (car driving at a wall) so every
field command can be rehearsed on a PC. Fake numbers are NOT vehicle data.
"""
import math
import random
import time
from dataclasses import dataclass, field
from typing import Dict, Optional, Sequence

from racing.interfaces import RangeSample, RangeStatus

SENSOR_ORDER = ("left", "front", "right")


class Hardware:
    """car, sonar (names / read / close), camera (read / close) and a clock."""

    def __init__(self, car, sonar, camera, clock, sleep, gpio=None, fake=False):
        self.car, self.sonar, self.camera = car, sonar, camera
        self.clock, self.sleep, self.gpio, self.fake = clock, sleep, gpio, fake

    def close(self):
        """Motor 0 first; every later step runs even if an earlier one raises."""
        try:
            if self.car is not None:
                self.car.drive(0)
        finally:
            try:
                if self.camera is not None:
                    self.camera.close()
            finally:
                try:
                    # Car.close() calls GPIO.cleanup() for a real (not dry) car; a dry car
                    # does not, so the sonar pins are released here (same as run_course).
                    if self.sonar is not None and (self.car is None or getattr(self.car, "dry", True)):
                        self.sonar.close()
                finally:
                    if self.car is not None:
                        self.car.close()


def open_real(dry: bool, sensors: Sequence[str] = (), camera: bool = False, max_range_m: float = 3.0,
              hw=None, motor: bool = True) -> Hardware:
    """Open B's Car / UltrasonicReader / PiCam. dry=True never drives the motor or servo."""
    from racing.course import line_tracing_low_mount as line
    from racing.fusion.params import HardwareParams
    from racing.fusion.sonar import UltrasonicReader
    hw = hw or HardwareParams()
    car = sonar = cam = gpio = None
    try:
        if motor:
            car = line.Car(dry)
        if sensors:
            import RPi.GPIO as GPIO
            gpio = GPIO
            GPIO.setmode(GPIO.BCM)
            pins = {name: getattr(hw, f"{name}_pins") for name in sensors}
            if any(None in pair for pair in pins.values()):
                raise ValueError(f"ultrasonic pins not set: {pins}")
            sonar = UltrasonicReader(GPIO, pins, hw, max_range_m)
        if camera:
            cam = line.PiCam()
    except Exception:
        Hardware(car, sonar, cam, time.monotonic, time.sleep).close()
        raise
    return Hardware(car, sonar, cam, time.monotonic, time.sleep, gpio=gpio)


# ---------------------------------------------------------------------------
# PC fakes
# ---------------------------------------------------------------------------

class FakeClock:
    def __init__(self, start=1000.0):
        self.t = start

    def __call__(self):
        return self.t

    def sleep(self, seconds):
        self.t += max(0.0, seconds)


class RealClock:
    """time.monotonic / time.sleep, for fakes driven by B's real-time loops."""

    def __call__(self):
        return time.monotonic()

    def sleep(self, seconds):
        time.sleep(max(0.0, seconds))


@dataclass
class FakeWorld:
    """Straight corridor, wall ahead. Illustrative numbers only."""
    clock: FakeClock
    front_m: float = 2.5           # rear axle to the wall ahead
    left_m: float = 0.15
    right_m: float = 0.15
    speed_per_duty: float = 0.03   # m/s per duty % above the deadzone (fake)
    deadzone_duty: float = 22.0
    accel: float = 1.5
    coast_decel: float = 1.2
    noise_m: float = 0.003
    speed: float = 0.0
    duty: float = 0.0
    last_t: Optional[float] = None
    rng: random.Random = field(default_factory=lambda: random.Random(7))

    def advance(self):
        now = self.clock()
        if self.last_t is None:
            self.last_t = now
            return
        dt = now - self.last_t
        self.last_t = now
        target = max(0.0, self.duty - self.deadzone_duty) * self.speed_per_duty
        if target > self.speed:
            self.speed = min(target, self.speed + self.accel * dt)
        else:
            self.speed = max(target, self.speed - self.coast_decel * dt)
        self.front_m -= self.speed * dt


def line_servo_mapping():
    """(SERVO_CENTER, STEER_RANGE, STEER_DIR) parsed from B's line code (no cv2 import)."""
    from racing.field.measurements import line_constants
    code = line_constants()
    return code.get("SERVO_CENTER", 90), code.get("STEER_RANGE", 45), code.get("STEER_DIR", 1)


class FakeCar:
    """Same calls as line_tracing_low_mount.Car (steer returns the servo angle, same mapping)."""

    def __init__(self, world: FakeWorld, dry: bool = False):
        self.world, self.dry = world, dry
        self.center, self.steer_range, self.steer_dir = line_servo_mapping()
        self.angle = None
        self.speed = 0.0

    def steer(self, steer):
        self.world.advance()
        self.angle = max(45.0, min(135.0, self.center + self.steer_dir * self.steer_range * steer))
        return self.angle

    def drive(self, speed):
        self.world.advance()
        self.speed = max(-100.0, min(100.0, float(speed)))
        if not self.dry:
            self.world.duty = self.speed

    def close(self):
        self.drive(0)


class FakeSonar:
    def __init__(self, world: FakeWorld, names: Sequence[str], ping_interval_s: float = 0.032,
                 sensor_x_m: float = 0.261, max_range_m: float = 3.0, timeouts: Dict[str, float] = None):
        self.world, self._names = world, tuple(names)
        self.ping_interval_s, self.sensor_x_m, self.max_range_m = ping_interval_s, sensor_x_m, max_range_m
        self.timeouts = timeouts or {}
        self.closed = False

    @property
    def names(self):
        return self._names

    def read(self, name):
        clock = self.world.clock
        clock.sleep(self.ping_interval_s)
        self.world.advance()
        sent = clock() - 0.004
        if self.world.rng.random() < self.timeouts.get(name, 0.0):
            return RangeSample(sent, RangeStatus.TIMEOUT)
        distance = {"front": self.world.front_m - self.sensor_x_m, "left": self.world.left_m,
                    "right": self.world.right_m}[name] + self.world.rng.gauss(0, self.world.noise_m)
        if distance > self.max_range_m:
            return RangeSample(sent, RangeStatus.TIMEOUT)
        if distance < 0.02:
            return RangeSample(sent, RangeStatus.INVALID)
        return RangeSample(sent, RangeStatus.OK, distance)

    def close(self):
        self.closed = True


class FakeCamera:
    """Grey 640x480 frames with a frame counter (needs numpy)."""

    def __init__(self, clock=None, period_s: float = 1 / 30):
        clock = clock or RealClock()
        self.clock, self.period_s, self.count = clock, period_s, 0

    def read(self):
        import numpy as np
        self.clock.sleep(self.period_s)
        self.count += 1
        frame = np.full((480, 640, 3), 90, np.uint8)
        frame[:, (self.count * 7) % 640] = 255
        return frame

    def close(self):
        pass


def open_fake(dry: bool, sensors: Sequence[str] = (), camera: bool = False, front_m: float = 2.5,
              motor: bool = True, max_range_m: float = 3.0) -> Hardware:
    clock = FakeClock()
    world = FakeWorld(clock, front_m=front_m)
    car = FakeCar(world, dry) if motor else None
    sonar = FakeSonar(world, sensors, max_range_m=max_range_m) if sensors else None
    cam = FakeCamera(clock) if camera else None
    hw = Hardware(car, sonar, cam, clock, clock.sleep, fake=True)
    hw.world = world
    return hw


def open_hardware(pc_fake: bool, **kwargs) -> Hardware:
    if pc_fake:
        kwargs.pop("hw", None)
        return open_fake(**kwargs)
    return open_real(**kwargs)


def percentile(values, q):
    data = sorted(v for v in values if v is not None and math.isfinite(v))
    if not data:
        return None
    k = (len(data) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return data[lo] + (data[hi] - data[lo]) * (k - lo)
