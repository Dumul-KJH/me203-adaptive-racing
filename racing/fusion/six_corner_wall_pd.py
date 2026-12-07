"""Wall-PD drive with the six-corner recognizer running in shadow mode."""
from racing.interfaces import ControlCommand
from racing.fusion.six_corner import CourseController, RIGHT_WALL_TARGET_CM


STRAIGHT_PWM = 0.38
STRAIGHT_STEER_RATE_RAD_S = 1.5
STRAIGHT_FRONT_CLEAR_M = 0.70
STRAIGHT_BOOST_MAX_STEER_RAD = 0.22
RIGHT_WALL_IMMEDIATE_M = 0.05


class WallPDController(CourseController):
    def _ultrasonic_only_steer(self, now, front, left, right, offset, opening, us_steer):
        super()._ultrasonic_only_steer(now, front, left, right, offset, opening, us_steer)
        if self.terminal:
            return 0.0
        # Keep Fusion's filtered derivative and gains. The right-wall
        # target replaces only the paired-wall proportional error.
        if us_steer is not None and left is not None and right is not None and opening == 0:
            target_offset = (left + right) / 2 - RIGHT_WALL_TARGET_CM / 100
            return us_steer - self.p.steering.k_center * target_offset
        return us_steer

    def _target_pwm(self, sensors, track, dbg, front, steer):
        # A recognized corner must not grant blind-front driving when
        # the steering output is following walls instead of that corner.
        if front is None and (dbg.offset_m is None or dbg.opening_side):
            return None
        target = super()._target_pwm(sensors, track, dbg, front, steer)
        if (target is not None and self._straight(dbg)
                and front is not None and front >= STRAIGHT_FRONT_CLEAR_M
                and abs(steer) <= STRAIGHT_BOOST_MAX_STEER_RAD):
            return max(target, STRAIGHT_PWM)
        return target

    def _straight(self, dbg):
        return (self.phase == "APPROACH" and not self._s_right and not dbg.turn_dir
                and dbg.left_ok and dbg.right_ok and not dbg.opening_side
                and not dbg.near_wall and dbg.front_ok)

    def step(self, sensors, track, now_s):
        previous_steer, previous_time = self._steer, self._prev_now
        command = super().step(sensors, track, now_s)
        # Ease the normal near-right correction in on the approach.
        # At close range, keep the original controller response.
        soft_right_guard = (
            self.phase == "APPROACH" and not self._s_right and not self.debug.turn_dir
            and self.debug.near_wall == -1
            and sensors.right.distance_m > RIGHT_WALL_IMMEDIATE_M
        )
        if (not self.terminal and command.motor_pwm > 0 and previous_time is not None
                and (self._straight(self.debug) or soft_right_guard)):
            change = STRAIGHT_STEER_RATE_RAD_S * max(0.0, now_s - previous_time)
            self._steer = max(previous_steer - change,
                              min(previous_steer + change, command.steering_rad))
            command = ControlCommand(command.motor_pwm, self._steer)
        if not self.terminal:
            self.debug.mode += "_WALL_PD"
        return command


def main():
    import sys
    from racing.fusion.run_course import main as run

    run(["--no-camera", "--record-every", "0", *sys.argv[1:]],
        controller_factory=WallPDController)


if __name__ == "__main__":
    main()
