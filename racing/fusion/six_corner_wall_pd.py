"""Wall-PD drive with the six-corner recognizer running in shadow mode."""
from racing.fusion.six_corner import CourseController, RIGHT_WALL_TARGET_CM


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
        return super()._target_pwm(sensors, track, dbg, front, steer)

    def step(self, sensors, track, now_s):
        command = super().step(sensors, track, now_s)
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
