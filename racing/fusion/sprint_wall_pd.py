"""One-second launch followed by ultrasonic wall PID."""
from dataclasses import replace
import sys

from racing.fusion.controller import FusionController, StepDebug
from racing.fusion.params import FusionParams, HardwareParams
from racing.interfaces import ControlCommand, TrackState

# Tune the sprint profile here. Distances are metres and angles are radians.
LAUNCH_S = 1.0
LAUNCH_PWM = 1.0
NORMAL_PWM = 0.50
NEAR_WALL_PWM = 0.35
STRAIGHT_PWM = 1.0

WALL_KP = 3.0
WALL_KI = 0.8
WALL_KD = 0.25
WALL_I_LIMIT_RAD = 0.06
MAX_INTEGRAL_DT_S = 0.25
WALL_D_FILTER_S = 0.05
STEER_RATE_RAD_S = 8.0

SIDE_NEAR_M = 0.08
SIDE_AVOID_STEER_FRACTION = 0.65
FRONT_SLOW_M = 0.60
FRONT_STOP_M = 0.20
I_FRONT_MIN_M = 0.45
STRAIGHT_FRONT_MIN_M = 1.0
STRAIGHT_OFFSET_MAX_M = 0.02
STRAIGHT_STEER_MAX_RAD = 0.10
STRAIGHT_CONFIRM_SAMPLES = 2


def sprint_params():
    if not (0 <= NEAR_WALL_PWM <= NORMAL_PWM <= STRAIGHT_PWM <= 1
            and 0 < LAUNCH_PWM <= 1 and 0 < LAUNCH_S
            and 0 <= WALL_KP and 0 <= WALL_KI and 0 <= WALL_KD
            and 0 <= WALL_I_LIMIT_RAD and 0 < MAX_INTEGRAL_DT_S
            and 0 < FRONT_STOP_M < FRONT_SLOW_M <= STRAIGHT_FRONT_MIN_M
            and FRONT_STOP_M < I_FRONT_MIN_M
            and 0 < STRAIGHT_OFFSET_MAX_M and 0 < STRAIGHT_STEER_MAX_RAD
            and STRAIGHT_CONFIRM_SAMPLES >= 1):
        raise ValueError("Check PWM, PID gains and distance settings in sprint_wall_pd.py")
    base = FusionParams()
    return replace(
        base,
        steering=replace(base.steering, k_center=WALL_KP, k_center_d=WALL_KD,
                         rate_filter_s=WALL_D_FILTER_S, max_rate_rad_s=STEER_RATE_RAD_S),
        corner=replace(base.corner, side_near_m=SIDE_NEAR_M,
                       side_near_steer_frac=SIDE_AVOID_STEER_FRACTION),
        speed=replace(base.speed, front_slow_m=FRONT_SLOW_M, front_stop_m=FRONT_STOP_M),
    )


class SprintWallPD(FusionController):
    def reset(self):
        super().reset()
        self.launch_at = None
        self.launched = False
        self.wall_i_rad = 0.0
        self._last_wall_time = None
        self._straight_stamps = None
        self._straight_count = 0
        self._boost_active = False

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        near_m = self.p.corner.side_near_m
        straight = (opening == 0 and left is not None and right is not None
                    and min(left, right) > near_m and front is not None
                    and front > I_FRONT_MIN_M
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

    def _target_pwm(self, sensors, track, dbg, front, steer):
        target = super()._target_pwm(sensors, track, dbg, front, steer)
        near_wall = any(self._range_ok(sample, self._prev_now)
                        and sample.distance_m <= self.p.corner.side_near_m
                        for sample in (sensors.left, sensors.right))
        limited = (near_wall or front is None or front < self.p.speed.front_slow_m)
        if target is not None:
            target = NEAR_WALL_PWM if limited else NORMAL_PWM
            if limited:
                self._pwm = min(self._pwm, target)
        aligned = (target is not None and dbg.left_ok and dbg.right_ok
                   and not dbg.opening_side and not dbg.near_wall
                   and dbg.offset_m is not None and abs(dbg.offset_m) <= STRAIGHT_OFFSET_MAX_M
                   and front is not None and front >= STRAIGHT_FRONT_MIN_M
                   and abs(steer) <= STRAIGHT_STEER_MAX_RAD
                   and abs(self._steer) <= STRAIGHT_STEER_MAX_RAD)
        if not aligned:
            self._straight_stamps = None
            self._straight_count = 0
            if self._boost_active and target is not None:
                self._pwm = min(self._pwm, target)
            self._boost_active = False
            return target

        stamps = tuple(sample.captured_at_s for sample in
                       (sensors.left, sensors.front, sensors.right))
        if self._straight_stamps is None or all(
                new > old for new, old in zip(stamps, self._straight_stamps)):
            self._straight_stamps = stamps
            self._straight_count += 1
        self._boost_active = self._straight_count >= STRAIGHT_CONFIRM_SAMPLES
        return STRAIGHT_PWM if self._boost_active else target

    def step(self, sensors, track, now_s):
        if self.launch_at is None:
            self.launch_at = now_s
        if not self.launched:
            if now_s - self.launch_at < LAUNCH_S:
                self.debug = StepDebug(mode="LAUNCH", target_pwm=LAUNCH_PWM)
                return ControlCommand(LAUNCH_PWM, 0.0)
            self.launched = True
            self._pwm = NORMAL_PWM
        command = super().step(sensors, TrackState(now_s), now_s)
        if self._boost_active:
            self.debug.mode += "+STRAIGHT_BOOST"
        return command


def main():
    from racing.fusion.run_course import main as run
    run(["--no-camera", "--record-every", "0", *sys.argv[1:]],
        fusion=sprint_params(), hw=replace(HardwareParams(), max_duty=100.0),
        controller_factory=SprintWallPD)


if __name__ == "__main__":
    main()
