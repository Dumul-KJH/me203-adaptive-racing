"""PD for parallel corridor walls and lateral-facing ultrasonic sensors only."""
from math import isfinite


def wall_geometry(sensors, config):
    left_y = config.left_sensor_y_m + sensors.left.distance_m
    right_y = config.right_sensor_y_m - sensors.right.distance_m
    return (left_y + right_y) / 2 + config.target_lateral_m, left_y - right_y


class WallFollower:
    def __init__(self, config):
        self.config = config
        self.reset()

    def reset(self):
        self._times = None
        self._error = None
        self._derivative = 0.0
        self._output = 0.0

    def step(self, sensors):
        c = self.config
        error, _ = wall_geometry(sensors, c)
        times = (sensors.left.captured_at_s, sensors.right.captured_at_s)
        if self._times is not None:
            if any(a < b for a, b in zip(times, self._times)):
                raise ValueError('ultrasonic timestamp regression')
            # Update only once BOTH sensors have new measurements.
            if any(a == b for a, b in zip(times, self._times)):
                return self._output
            dt = min(a - b for a, b in zip(times, self._times))
            if dt > c.max_step_s:
                self.reset()
            else:
                derivative = (error - self._error) / dt
                alpha = dt / (c.derivative_filter_tau_s + dt)
                self._derivative += alpha * (derivative - self._derivative)
        output = c.kp * error + c.kd * self._derivative
        if not isfinite(output):
            raise ValueError('nonfinite PD output')
        self._times, self._error = times, error
        self._output = max(-c.max_steering_rad, min(c.max_steering_rad, output))
        return self._output
