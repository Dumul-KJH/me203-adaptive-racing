"""One-second launch followed by ultrasonic wall PD."""
from dataclasses import replace
import sys

from racing.fusion.controller import FusionController, StepDebug
from racing.fusion.params import FusionParams, HardwareParams
from racing.interfaces import ControlCommand, TrackState

LAUNCH_S = 1.0
LAUNCH_PWM = 1.0
LAUNCH_FRONT_MIN_M = 0.70


class SprintWallPD(FusionController):
    def reset(self):
        super().reset()
        self.launch_at = None
        self.launched = False
        self.terminal = False

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        return us_steer

    def step(self, sensors, track, now_s):
        if self.terminal:
            return self._stop(self.debug, "LAUNCH_ABORT")
        if self.launched:
            return super().step(sensors, TrackState(now_s), now_s)

        front = sensors.front
        front_ok = self._range_ok(front, now_s)
        if self.launch_at is None:
            side_ok = all(self._range_ok(sample, now_s)
                          and sample.distance_m > self.p.corner.side_near_m
                          for sample in (sensors.left, sensors.right))
            if not (side_ok and front_ok and front.distance_m >= LAUNCH_FRONT_MIN_M):
                return self._stop(StepDebug(), "LAUNCH_WAIT_CLEAR")
            self.launch_at = now_s

        near_side = any(self._range_ok(sample, now_s)
                        and sample.distance_m <= self.p.corner.side_near_m
                        for sample in (sensors.left, sensors.right))
        if (not front_ok or front.distance_m <= self.p.speed.front_stop_m
                or near_side):
            self.terminal = True
            return self._stop(StepDebug(), "LAUNCH_ABORT")

        if now_s - self.launch_at < LAUNCH_S:
            self.debug = StepDebug(mode="LAUNCH", target_pwm=LAUNCH_PWM)
            return ControlCommand(LAUNCH_PWM, 0.0)

        self.launched = True
        self._pwm = self.p.speed.fallback_pwm
        return super().step(sensors, TrackState(now_s), now_s)


def main():
    from racing.fusion.run_course import main as run
    run(["--no-camera", "--record-every", "0", *sys.argv[1:]],
        fusion=FusionParams(), hw=replace(HardwareParams(), max_duty=100.0),
        controller_factory=SprintWallPD)


if __name__ == "__main__":
    main()
