"""Car.steer <-> servo angle <-> front wheel angle, per side, with provenance.

Conventions (do not mix them up):
    Car.steer (line_tracing_low_mount.Car)   + = RIGHT turn, -1..1
    ControlCommand.steering_rad (interfaces) + = LEFT turn, rad
    servo requested = SERVO_CENTER + STEER_DIR * STEER_RANGE * Car.steer
    servo applied   = requested clipped to SERVO_LIMIT (45..135): with centre
                      94, Car.steer +1.0 asks for 139 deg and gets 135 deg, so
                      the applied right range is only +0.911.

Wheel angles come from circle tests: wheel = atan(wheelbase / R_rear_axle).
Each side keeps its own points, so left and right may differ (12/03: left
R 0.5475 m, right R 0.465 m at Car.steer -/+0.8). Between the centre (0, 0:
the car drove straight at SERVO_CENTER) and a measured point the angle is
INTERPOLATED (linear), at a measured point it is MEASURED, beyond the last
measured point it is EXTRAPOLATED. An extrapolated value is never reported
as measured, and ``max_steering_rad`` refuses it unless asked explicitly.
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

MEASURED, INTERPOLATED, EXTRAPOLATED, UNKNOWN = "measured", "interpolated", "extrapolated", "unknown"
TOL = 1e-6


@dataclass(frozen=True)
class ServoMapping:
    center_deg: float = 94.0
    range_deg: float = 45.0
    direction: int = 1
    limit_deg: Tuple[float, float] = (45.0, 135.0)

    def requested(self, car_steer: float) -> float:
        return self.center_deg + self.direction * self.range_deg * car_steer

    def applied(self, car_steer: float) -> float:
        return min(self.limit_deg[1], max(self.limit_deg[0], self.requested(car_steer)))

    def clipped(self, car_steer: float) -> bool:
        return abs(self.applied(car_steer) - self.requested(car_steer)) > TOL

    def effective_steer(self, car_steer: float) -> float:
        """Car.steer that the applied (clipped) servo angle corresponds to."""
        return (self.applied(car_steer) - self.center_deg) / (self.direction * self.range_deg)

    def steer_for_servo(self, servo_deg: float) -> float:
        return (servo_deg - self.center_deg) / (self.direction * self.range_deg)


def line_servo_mapping() -> ServoMapping:
    """Mapping as written in B's line code (parsed, no cv2 import)."""
    from racing.field.measurements import line_constants
    code = line_constants(names=("SERVO_CENTER", "STEER_RANGE", "STEER_DIR", "SERVO_LIMIT"))
    return ServoMapping(float(code.get("SERVO_CENTER", 94)), float(code.get("STEER_RANGE", 45)),
                        int(code.get("STEER_DIR", 1)), tuple(float(x) for x in code.get("SERVO_LIMIT", (45, 135))))


@dataclass(frozen=True)
class CirclePoint:
    """One measured circle on one side. ``steer`` = |effective Car.steer| (after clipping)."""
    steer: float
    wheel_rad: float
    radius_m: float
    car_steer_cmd: float
    servo_requested_deg: float
    servo_applied_deg: float
    source: str = ""


@dataclass
class SteeringMap:
    servo: ServoMapping
    left: List[CirclePoint] = field(default_factory=list)     # Car.steer < 0
    right: List[CirclePoint] = field(default_factory=list)    # Car.steer > 0
    steer_limit: float = 0.8                                  # |Car.steer| the profile may command

    def __post_init__(self):
        self.left = sorted(self.left, key=lambda p: p.steer)
        self.right = sorted(self.right, key=lambda p: p.steer)

    # ---- wheel angle of a Car.steer -------------------------------------
    def _side(self, car_steer: float) -> Tuple[str, List[CirclePoint]]:
        return ("right", self.right) if car_steer > 0 else ("left", self.left)

    def wheel_angle(self, car_steer: float) -> Tuple[Optional[float], str]:
        """(wheel angle in rad, + = LEFT like ControlCommand, provenance) for a commanded Car.steer."""
        if abs(car_steer) < TOL:
            return 0.0, MEASURED
        side, points = self._side(car_steer)
        mag = abs(self.servo.effective_steer(car_steer))
        if not points:
            return None, UNKNOWN
        curve = [(0.0, 0.0)] + [(p.steer, p.wheel_rad) for p in points]
        for p in points:
            if abs(p.steer - mag) < TOL:
                return self._signed(side, p.wheel_rad), MEASURED
        for (s0, w0), (s1, w1) in zip(curve, curve[1:]):
            if s0 <= mag <= s1:
                return self._signed(side, w0 + (w1 - w0) * (mag - s0) / (s1 - s0)), INTERPOLATED
        (s0, w0), (s1, w1) = curve[-2], curve[-1]
        return self._signed(side, w1 + (w1 - w0) * (mag - s1) / (s1 - s0)), EXTRAPOLATED

    @staticmethod
    def _signed(side: str, wheel: float) -> float:
        return wheel if side == "left" else -wheel

    def side_max(self, side: str) -> Tuple[Optional[float], str]:
        """|wheel angle| at the profile limit on one side, with provenance."""
        cmd = -self.steer_limit if side == "left" else self.steer_limit
        wheel, how = self.wheel_angle(cmd)
        return (None if wheel is None else abs(wheel)), how

    def max_steering_rad(self, allow_extrapolated: bool = False) -> Optional[float]:
        """Largest steering the controller may ask for: the weaker side at the limit."""
        values = [self.side_max(s) for s in ("left", "right")]
        if any(w is None or how == UNKNOWN for w, how in values):
            return None
        if not allow_extrapolated and any(how == EXTRAPOLATED for _, how in values):
            return None
        return min(w for w, _ in values)

    def limit_provenance(self) -> Dict[str, str]:
        return {s: self.side_max(s)[1] for s in ("left", "right")}

    # ---- command -> Car.steer ------------------------------------------
    def to_car_steer(self, steering_rad: float, command_max: Optional[float] = None,
                     full_lock_at_max: bool = False) -> Tuple[float, dict]:
        """Car.steer for a ControlCommand steering angle (+ = left), side by side.

        The magnitude is limited to what that side reaches at the profile
        limit; the curve is inverted piecewise-linearly (through the centre),
        so equal commands give equal wheel angles on both sides.
        ``full_lock_at_max``: a command at the controller's maximum
        (``command_max``, e.g. B's ultrasonic full turn) uses that side's full
        limit, so the stronger side is not weakened in corners (logged).
        """
        info = {"side": "straight", "saturated": False, "full_lock": False, "wheel_target_rad": steering_rad}
        if abs(steering_rad) < TOL:
            return 0.0, info
        side = "left" if steering_rad > 0 else "right"
        points = self.left if side == "left" else self.right
        sign = -1.0 if side == "left" else 1.0          # Car.steer: right positive
        top, _ = self.side_max(side)
        info["side"] = side
        if top is None or not points:
            # No data for this side: proportional fallback on the limit (logged as such).
            info["mapping"] = "no circle data: proportional"
            return sign * min(1.0, abs(steering_rad)) * self.steer_limit, info
        want = abs(steering_rad)
        if full_lock_at_max and command_max is not None and want >= command_max - TOL:
            info["full_lock"] = True
            info["saturated"] = want > top + TOL
            return sign * self.steer_limit, info
        if want >= top - TOL:
            info["saturated"] = want > top + TOL
            return sign * self.steer_limit, info
        curve = [(0.0, 0.0)] + [(p.steer, p.wheel_rad) for p in points]
        limit_mag = abs(self.servo.effective_steer(sign * self.steer_limit))
        if curve[-1][0] < limit_mag - TOL:
            curve.append((limit_mag, top))                # extrapolated end, only used up to the limit
        for (s0, w0), (s1, w1) in zip(curve, curve[1:]):
            if w0 <= want <= w1 and w1 > w0:
                mag = s0 + (s1 - s0) * (want - w0) / (w1 - w0)
                return sign * min(mag, self.steer_limit), info
        return sign * self.steer_limit, info

    def describe(self) -> dict:
        def pts(points):
            return [{"steer": round(p.steer, 4), "car_steer_cmd": p.car_steer_cmd,
                     "servo_requested_deg": p.servo_requested_deg, "servo_applied_deg": p.servo_applied_deg,
                     "radius_m": p.radius_m, "wheel_deg": round(math.degrees(p.wheel_rad), 2),
                     "source": p.source} for p in points]
        out = {"servo": {"center_deg": self.servo.center_deg, "range_deg": self.servo.range_deg,
                         "direction": self.servo.direction, "limit_deg": list(self.servo.limit_deg)},
               "steer_limit": self.steer_limit, "left": pts(self.left), "right": pts(self.right)}
        for side in ("left", "right"):
            cmd = -self.steer_limit if side == "left" else self.steer_limit
            wheel, how = self.side_max(side)
            out[f"{side}_at_limit"] = {"car_steer": cmd, "servo_requested_deg": self.servo.requested(cmd),
                                       "servo_applied_deg": self.servo.applied(cmd),
                                       "servo_clipped": self.servo.clipped(cmd),
                                       "wheel_deg": None if wheel is None else round(math.degrees(wheel), 2),
                                       "provenance": how}
        m = self.max_steering_rad()
        out["max_steering_rad"] = m
        out["max_steering_rad_estimate"] = self.max_steering_rad(allow_extrapolated=True)
        return out


def map_from_circle_tests(tests: List[dict], wheelbase_m: float, servo: ServoMapping,
                          steer_limit: float) -> SteeringMap:
    """Build a map from measurement-file circle tests (observed turn must match the convention)."""
    left, right = [], []
    for t in tests:
        radius = t.get("rear_axle_radius_m")
        if not radius or t.get("observed_turn") not in ("left", "right"):
            continue
        cmd = t.get("car_steer_cmd")
        if cmd is None:
            cmd = servo.steer_for_servo(t["servo_deg"])
        expected = "right" if cmd > 0 else "left"
        if t["observed_turn"] != expected:
            continue                                     # wrong direction: check() reports it as blocking
        point = CirclePoint(steer=abs(servo.effective_steer(cmd)), wheel_rad=math.atan(wheelbase_m / radius),
                            radius_m=radius, car_steer_cmd=cmd, servo_requested_deg=servo.requested(cmd),
                            servo_applied_deg=servo.applied(cmd), source=t.get("source", ""))
        same = left if cmd < 0 else right
        # Repeated measurements of one point: keep the SMALLER wheel angle (weaker turn, conservative).
        twin = next((p for p in same if abs(p.steer - point.steer) < TOL), None)
        if twin is None:
            same.append(point)
        elif point.wheel_rad < twin.wheel_rad:
            same[same.index(twin)] = point
    return SteeringMap(servo, left, right, steer_limit)
