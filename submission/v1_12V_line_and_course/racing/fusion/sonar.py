# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v1 - 12 V supply: line tracing + traffic light, then side-sonar racing (commit d9a8222, 2026-12-07)
# File    : racing/fusion/sonar.py
# Role    : GPIO driver for the HC-SR04 style ultrasonic sensors.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Ultrasonic reader for trigger/echo sensors on Raspberry Pi GPIO.

Timing follows the earlier real-car code (circuit_racing.py): one ping at a
time, pings at least ``ping_interval_s`` apart to limit cross-talk, a 10 us
trigger pulse, then a busy wait on the echo pin.

Changes from the earlier code:
    * Returns ``racing.interfaces.RangeSample`` in metres, so a far wall
      (TIMEOUT) is not confused with a sensor or wiring fault (INVALID).
    * A reading beyond the maximum range is TIMEOUT. The earlier code clipped
      it to the maximum range, which looks like a real wall at that distance.
    * The echo wait stops as soon as the pulse is longer than the maximum range
      needs, instead of always waiting up to the full timeout.
    * The timestamp is taken when the ping is sent.

Not verified on the real car. HC-SR04 style sensors drive the echo pin at 5 V;
check that the Pi input is protected (for example with a voltage divider).
"""
import time
from typing import Callable, Dict, Optional, Tuple

from racing.interfaces import RangeSample, RangeStatus
from racing.fusion.params import HardwareParams

TRIGGER_PULSE_S = 10e-6


# Blocking HC-SR04 style reader for one or more named trigger/echo pin pairs (RPi.GPIO).
class UltrasonicReader:
    # Set up the trigger/echo pins of every sensor and remember the ping timing limits.
    def __init__(self, gpio, pins: Dict[str, Tuple[int, int]], hw: HardwareParams, max_range_m: float,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep):
        self.gpio = gpio
        self.pins = dict(pins)
        self.hw = hw
        self.max_range_m = max_range_m
        self.clock = clock
        self.sleep = sleep
        self.last_ping: Optional[float] = None
        for trigger, echo in self.pins.values():
            gpio.setup(trigger, gpio.OUT, initial=gpio.LOW)
            gpio.setup(echo, gpio.IN)

    # Names of the configured sensors (e.g. 'left', 'right').
    @property
    def names(self):
        return tuple(self.pins)

    # Ping one sensor and return a RangeSample. Waits for the minimum ping interval,
    # returns INVALID if the echo line is already high or never rises, TIMEOUT if the
    # echo is longer than the maximum range, INVALID below the minimum range.
    def read(self, name: str) -> RangeSample:
        gpio, hw, clock = self.gpio, self.hw, self.clock
        trigger, echo = self.pins[name]
        if self.last_ping is not None:
            wait = hw.ping_interval_s - (clock() - self.last_ping)
            if wait > 0:
                self.sleep(wait)
        sent = clock()
        self.last_ping = sent
        if gpio.input(echo):
            # Echo is still high from an earlier ping or the line is stuck.
            return RangeSample(sent, RangeStatus.INVALID)

        gpio.output(trigger, gpio.HIGH)
        self.sleep(TRIGGER_PULSE_S)
        gpio.output(trigger, gpio.LOW)

        deadline = clock() + hw.echo_rise_timeout_s
        while not gpio.input(echo):
            if clock() >= deadline:
                # The sensor never answered: wiring, power or sensor fault.
                return RangeSample(sent, RangeStatus.INVALID)
        start = clock()
        longest = 2 * self.max_range_m / hw.speed_of_sound_mps
        while gpio.input(echo):
            if clock() - start > longest:
                return RangeSample(sent, RangeStatus.TIMEOUT)
        distance = (clock() - start) * hw.speed_of_sound_mps / 2
        if distance < hw.min_range_m:
            return RangeSample(sent, RangeStatus.INVALID)
        if distance > self.max_range_m:
            return RangeSample(sent, RangeStatus.TIMEOUT)
        return RangeSample(sent, RangeStatus.OK, distance)

    # Release the GPIO pins used by the sensors.
    def close(self) -> None:
        self.gpio.cleanup([pin for pair in self.pins.values() for pin in pair])
