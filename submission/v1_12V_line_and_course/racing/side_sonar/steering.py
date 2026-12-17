# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v1 - 12 V supply: line tracing + traffic light, then side-sonar racing (commit d9a8222, 2026-12-07)
# File    : racing/side_sonar/steering.py
# Role    : Conversion between path curvature, normalized steer and servo angle.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""Curvature <-> Car.steer mapping (servo centre from ServoMap, default 85 deg).

Physical convention: servo angles below the centre turn left, above turn right.
Car.steer(u) requests servo = center + direction * range * u, clipped to the limits.

Full lock is the servo limit on each side (45 / 135 deg), whatever the centre: the
full-lock radii were measured there (48.4 deg was the left lock with the 93.4 centre,
135 deg the right). A centre moved for straight running therefore does not cut the
lock on one side; |u| may exceed 1 (Car.steer only clips the angle). Field 2026-12-08:
with centre 85 the right lock stopped at 130 deg (u = 1) and the car stuck in C5.

The measured full-lock radii fix the wheel angle at the largest deflection on each side. In between, the wheel angle is interpolated linearly through the measured
partial-lock points (ServoMap.left_partial / right_partial); without them it is
proportional to the deflection (not measured). Curvature is for the rear-axle path,
positive left.
"""
import math

from racing.side_sonar.config import ServoMap


# Map between normalized steer (-1..+1), servo angle, wheel angle and path curvature
# (1/m, + = left), interpolated between measured calibration points.
class SteeringMap:
    # Build the steer <-> wheel-angle tables from the servo map, wheelbase and measured partial-lock radii.
    def __init__(self, servo: ServoMap, wheelbase_m: float):
        if wheelbase_m <= 0:
            raise ValueError("wheelbase must be positive")
        self.servo, self.wheelbase_m = servo, wheelbase_m
        lo, hi = servo.limit_deg
        # Deflection from the centre to the servo limit on each side (full lock).
        self.left_dev_max = servo.center_deg - lo
        self.right_dev_max = hi - servo.center_deg
        if self.left_dev_max <= 0 or self.right_dev_max <= 0:
            raise ValueError("servo centre leaves no deflection on one side")
        self.left_wheel_max = math.atan(wheelbase_m / servo.left_full_lock_radius_m)
        self.right_wheel_max = math.atan(wheelbase_m / servo.right_full_lock_radius_m)
        # (deflection deg, wheel angle rad) from the centre to full lock, both increasing.
        self.left_points = self._points(servo.left_partial, self.left_dev_max, self.left_wheel_max, "left")
        self.right_points = self._points(servo.right_partial, self.right_dev_max, self.right_wheel_max, "right")

    # Sorted (servo deflection deg, wheel angle rad) points for one side, from measured turning radii.
    def _points(self, partial, dev_max, wheel_max, side):
        pts = [(0.0, 0.0)]
        for dev, radius in sorted(partial):
            if not 0 < dev < dev_max or radius <= 0:
                raise ValueError(f"{side} partial point ({dev}, {radius}) outside (0, {dev_max:.1f}) deg")
            pts.append((float(dev), math.atan(self.wheelbase_m / radius)))
        pts.append((dev_max, wheel_max))
        if any(b[1] <= a[1] for a, b in zip(pts, pts[1:])):
            raise ValueError(f"{side} partial radii must shrink as the deflection grows")
        return pts

    @staticmethod
    def _interp(pts, x, inverse=False):
        """Piecewise-linear dev -> wheel (or wheel -> dev with inverse=True), clamped."""
        i, j = (1, 0) if inverse else (0, 1)
        x = max(pts[0][i], min(pts[-1][i], x))
        for a, b in zip(pts, pts[1:]):
            if x <= b[i]:
                f = 0.0 if b[i] == a[i] else (x - a[i]) / (b[i] - a[i])
                return a[j] + f * (b[j] - a[j])
        return pts[-1][j]

    # Largest reachable left curvature (1/m) at full left lock.
    @property
    def max_left_curvature(self) -> float:
        return math.tan(self.left_wheel_max) / self.wheelbase_m

    # Largest reachable right curvature magnitude (1/m) at full right lock.
    @property
    def max_right_curvature(self) -> float:
        return math.tan(self.right_wheel_max) / self.wheelbase_m

    # Limit a curvature request to what the steering can actually reach.
    def clamp_curvature(self, curvature: float) -> float:
        return max(-self.max_right_curvature, min(self.max_left_curvature, curvature))

    def curvature_to_steer(self, curvature: float) -> float:
        """Car.steer value (u) for a rear-axle curvature (1/m, positive left)."""
        curvature = self.clamp_curvature(curvature)
        wheel = math.atan(self.wheelbase_m * curvature)
        if wheel >= 0:
            deviation = -self._interp(self.left_points, wheel, inverse=True)
        else:
            deviation = self._interp(self.right_points, -wheel, inverse=True)
        return deviation / (self.servo.direction * self.servo.range_deg)

    # Normalized steer -> servo angle in degrees, limited to the servo range.
    def steer_to_servo(self, steer: float) -> float:
        s = self.servo
        lo, hi = s.limit_deg
        return max(lo, min(hi, s.center_deg + s.direction * s.range_deg * steer))

    def steer_to_wheel(self, steer: float) -> float:
        """Wheel angle (rad, positive left) the car is expected to reach for Car.steer(steer)."""
        deviation = self.steer_to_servo(steer) - self.servo.center_deg
        if deviation <= 0:
            return self._interp(self.left_points, -deviation)
        return -self._interp(self.right_points, deviation)

    # Normalized steer -> path curvature (1/m) through the wheel angle and the wheelbase.
    def steer_to_curvature(self, steer: float) -> float:
        return math.tan(self.steer_to_wheel(steer)) / self.wheelbase_m
