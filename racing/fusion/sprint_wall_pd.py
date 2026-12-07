"""One-second launch followed by ultrasonic wall PID."""
from dataclasses import replace
import sys

from racing.fusion.controller import FusionController, StepDebug
from racing.fusion.params import FusionParams, HardwareParams
from racing.interfaces import ControlCommand, TrackState

LAUNCH_S = 1.0
LAUNCH_PWM = 1.0
LAUNCH_FRONT_MIN_M = 0.70
WALL_KI = 0.8                 # steering rad per metre-second of offset
WALL_I_LIMIT_RAD = 0.06
MAX_INTEGRAL_DT_S = 0.25


class SprintWallPD(FusionController):
    def reset(self):
        super().reset()
        self.launch_at = None
        self.launched = False
        self.terminal = False
        self.wall_i_rad = 0.0
        self._last_wall_time = None

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        near_m = self.p.corner.side_near_m
        straight = (opening == 0 and left is not None and right is not None
                    and min(left, right) > near_m and front is not None
                    and front > self.p.corner.front_turn_m
                    and offset is not None and us_steer is not None)
        if not straight:
            self.wall_i_rad = 0.0
            self._last_wall_time = None
            return us_steer

        if self._last_wall_time is not None:
            dt = now_s - self._last_wall_time
            if 0 < dt <= MAX_INTEGRAL_DT_S:
                limit = min(WALL_I_LIMIT_RAD, self.p.vehicle.max_steering_rad)
                candidate = max(-limit, min(limit, self.wall_i_rad + WALL_KI * offset * dt))
                current = us_steer + self.wall_i_rad
                updated = us_steer + candidate
                if abs(updated) <= self.p.vehicle.max_steering_rad or abs(updated) < abs(current):
                    self.wall_i_rad = candidate
            elif dt > MAX_INTEGRAL_DT_S:
                self.wall_i_rad = 0.0
        self._last_wall_time = now_s
        return us_steer + self.wall_i_rad

    def step(self, sensors, track, now_s):
        if self.terminal:
            return self._stop(self.debug, self.debug.mode)
        if self.launched:
            return super().step(sensors, TrackState(now_s), now_s)

        front = sensors.front
        front_ok = self._range_ok(front, now_s)
        sides = (sensors.left, sensors.right)
        sides_ok = all(self._range_ok(sample, now_s) for sample in sides)
        near_sides = sum(self._range_ok(sample, now_s)
                         and sample.distance_m <= self.p.corner.side_near_m
                         for sample in sides)
        if self.launch_at is None:
            if front_ok and front.distance_m > self.p.speed.front_stop_m and near_sides == 1:
                return self._start_wall_pid(sensors, now_s)
            if not (sides_ok and not near_sides
                    and front_ok and front.distance_m >= LAUNCH_FRONT_MIN_M):
                return self._stop(StepDebug(), "LAUNCH_WAIT_CLEAR")
            self.launch_at = now_s

        if front_ok and front.distance_m <= self.p.speed.front_stop_m:
            self.terminal = True
            return self._stop(StepDebug(), "LAUNCH_ABORT_FRONT_NEAR")

        if not front_ok:
            # End the boost on lost front evidence. Skip this tick and let
            # the normal wall controller handle the subsequent samples.
            self.launched = True
            return self._stop(StepDebug(), "LAUNCH_TO_PID_FRONT_LOST")

        if not near_sides and now_s - self.launch_at < LAUNCH_S:
            self.debug = StepDebug(mode="LAUNCH", target_pwm=LAUNCH_PWM)
            return ControlCommand(LAUNCH_PWM, 0.0)

        return self._start_wall_pid(sensors, now_s)

    def _start_wall_pid(self, sensors, now_s):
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
