"""Curvature <-> Car.steer mapping for the 93.2 deg servo centre.

Physical convention: servo angles below the centre turn left, above turn right.
Car.steer(u) requests servo = center + direction * range * u, clipped to the limits.

The measured full-lock radii fix the wheel angle at the largest usable deflection on
each side. In between, the wheel angle is assumed proportional to the servo
deflection (not measured). Curvature is for the rear-axle path, positive left.
"""
import math

from racing.side_sonar.config import ServoMap


class SteeringMap:
    def __init__(self, servo: ServoMap, wheelbase_m: float):
        if wheelbase_m <= 0:
            raise ValueError("wheelbase must be positive")
        self.servo, self.wheelbase_m = servo, wheelbase_m
        lo, hi = servo.limit_deg
        # Largest servo deflection actually reachable on each side.
        self.left_dev_max = min(servo.range_deg, servo.center_deg - lo)
        self.right_dev_max = min(servo.range_deg, hi - servo.center_deg)
        if self.left_dev_max <= 0 or self.right_dev_max <= 0:
            raise ValueError("servo centre leaves no deflection on one side")
        self.left_wheel_max = math.atan(wheelbase_m / servo.left_full_lock_radius_m)
        self.right_wheel_max = math.atan(wheelbase_m / servo.right_full_lock_radius_m)

    @property
    def max_left_curvature(self) -> float:
        return math.tan(self.left_wheel_max) / self.wheelbase_m

    @property
    def max_right_curvature(self) -> float:
        return math.tan(self.right_wheel_max) / self.wheelbase_m

    def clamp_curvature(self, curvature: float) -> float:
        return max(-self.max_right_curvature, min(self.max_left_curvature, curvature))

    def curvature_to_steer(self, curvature: float) -> float:
        """Car.steer value (u) for a rear-axle curvature (1/m, positive left)."""
        curvature = self.clamp_curvature(curvature)
        wheel = math.atan(self.wheelbase_m * curvature)
        if wheel >= 0:
            deviation = -wheel / self.left_wheel_max * self.left_dev_max
        else:
            deviation = -wheel / self.right_wheel_max * self.right_dev_max
        return deviation / (self.servo.direction * self.servo.range_deg)

    def steer_to_servo(self, steer: float) -> float:
        s = self.servo
        lo, hi = s.limit_deg
        return max(lo, min(hi, s.center_deg + s.direction * s.range_deg * steer))

    def steer_to_wheel(self, steer: float) -> float:
        """Wheel angle (rad, positive left) the car is expected to reach for Car.steer(steer)."""
        deviation = self.steer_to_servo(steer) - self.servo.center_deg
        if deviation <= 0:
            return -deviation / self.left_dev_max * self.left_wheel_max
        return -deviation / self.right_dev_max * self.right_wheel_max

    def steer_to_curvature(self, steer: float) -> float:
        return math.tan(self.steer_to_wheel(steer)) / self.wheelbase_m
