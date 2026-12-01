"""Conservative offline safety gate; zero PWM is NOT a verified physical brake."""
from math import isfinite
from racing.interfaces import ControlCommand, STOP_REQUEST
from racing.control.wall_following import wall_geometry


class SafetyController:
    def __init__(self, config):
        self.config = config

    def clearances(self, sensors):
        c = self.config
        return (sensors.front.distance_m + c.front_sensor_x_m - c.front_overhang_m,
                sensors.left.distance_m + c.left_sensor_y_m - c.width_m / 2,
                sensors.right.distance_m - c.right_sensor_y_m - c.width_m / 2)

    def check(self, sensors, now_s):
        c = self.config
        if not isfinite(now_s):
            return 'invalid_clock'
        for name in ('left', 'front', 'right'):
            if not getattr(sensors, name).fresh(now_s, getattr(c, name + '_max_age_s')):
                return name + '_unavailable'
        if abs(sensors.left.captured_at_s - sensors.right.captured_at_s) > c.max_pair_skew_s:
            return 'side_timestamp_skew'
        front, left, right = self.clearances(sensors)
        if front <= c.front_stop_m:
            return 'front_obstacle'
        if min(left, right) <= c.side_stop_m:
            return 'side_obstacle'
        return None

    def wall_available(self, sensors):
        c = self.config
        error, width = wall_geometry(sensors, c)
        front, _, _ = self.clearances(sensors)
        return (front >= c.wall_front_clear_m and width <= c.wall_max_width_m
                and abs(error) <= c.wall_max_error_m)

    def camera_agrees(self, sensors, track):
        c = self.config
        # Centerline near the vehicle should agree with the requested corridor offset.
        # A distant corner point is not a lateral-error measurement.
        error, _ = wall_geometry(sensors, c)
        if track.lateral_error_m is not None:
            observed = track.lateral_error_m
        elif track.centerline and 0 < track.centerline[0][0] <= c.comparison_max_x_m:
            observed = track.centerline[0][1]
        else:
            return True
        return abs(observed - error) <= c.max_camera_disagreement_m

    def apply(self, command, sensors, now_s):
        if self.check(sensors, now_s) is not None or command.motor_pwm <= 0:
            return STOP_REQUEST
        c = self.config
        front, left, right = self.clearances(sensors)
        angle = max(-c.max_steering_rad, min(c.max_steering_rad, command.steering_rad))
        pwm = min(command.motor_pwm, c.max_pwm)
        if front < c.front_slow_m or min(left, right) < c.side_warn_m:
            pwm = min(pwm, c.cautious_pwm)
        # Never steer further into a nearby side wall. If the requested trajectory
        # turns toward it, stop instead of silently substituting an unsafe path.
        if (left < c.side_warn_m and angle > 0) or (right < c.side_warn_m and angle < 0):
            return STOP_REQUEST
        return ControlCommand(pwm, angle)
