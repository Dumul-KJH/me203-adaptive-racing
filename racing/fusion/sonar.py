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


class UltrasonicReader:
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

    @property
    def names(self):
        return tuple(self.pins)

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

    def close(self) -> None:
        self.gpio.cleanup([pin for pair in self.pins.values() for pin in pair])
