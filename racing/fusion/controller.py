"""Camera + ultrasonic fusion racing controller (hardware free).

Inputs follow ``racing.interfaces``:
    sensors: left / front / right ultrasonic ``RangeSample``
    track:   camera ``TrackState`` in the rear-axle frame (x forward, y left)
Output: ``ControlCommand`` (normalised forward motor command, steering in rad,
left positive).

How the two sensors are combined:
    * Side ultrasonics keep the car centred (PD on the lateral offset). They
      are reliable on straights but cannot tell which way a corner turns.
    * The camera looks ahead. Pure pursuit on its centreline steers through
      corners, and its corner distance / curvature slows the car early.
    * Steering is a weighted blend: the camera weight is low on straights and
      high near corners. Values are not blindly summed: a source that is stale,
      invalid or inconsistent is dropped.
    * When the camera loses the path inside a corner (the corner leaves its
      field of view), the controller keeps turning with the last curvature the
      camera reported, while the side ultrasonics correct the centring.
    * Without any camera information it falls back to an ultrasonic-only turn:
      when the front wall gets close it turns towards the more open side and
      holds that direction until the front opens again.
    * A side wall closer than ``corner.side_near_m`` forces steering away from
      it and limits the speed, whatever the other sources say.
    * If no usable guidance is left, or the front wall is too close, it stops.

This module never touches hardware. Stopping here means a zero motor command;
the real braking behaviour must be verified on the car.
"""
from dataclasses import dataclass
import math
from typing import Optional

from racing.interfaces import ControlCommand, RangeSample, SensorData, TrackState
from racing.fusion.params import FusionParams


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _interp(x: float, x0: float, x1: float, y0: float, y1: float) -> float:
    if x <= x0:
        return y0
    if x >= x1:
        return y1
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


@dataclass
class StepDebug:
    """What the controller decided on the last step (for logging)."""
    mode: str = "INIT"
    left_ok: bool = False
    front_ok: bool = False
    right_ok: bool = False
    camera_ok: bool = False
    camera_corner: bool = False
    offset_m: Optional[float] = None
    opening_side: int = 0
    turn_dir: int = 0
    turn_source: str = ""
    near_wall: int = 0
    camera_weight: float = 0.0
    ultrasonic_steer: Optional[float] = None
    camera_steer: Optional[float] = None
    target_pwm: float = 0.0


class FusionController:
    def __init__(self, params: FusionParams):
        params.require_complete()
        self.p = params
        self.debug = StepDebug()
        self.reset()

    def reset(self) -> None:
        self._prev_now: Optional[float] = None
        self._prev_offset: Optional[float] = None
        self._offset_rate = 0.0
        self._turn_dir = 0
        self._turn_feedforward: Optional[float] = None
        self._turn_started = 0.0
        self._last_corner_curvature: Optional[float] = None
        self._last_corner_time = -math.inf
        self._steer = 0.0
        self._pwm = 0.0
        self.debug = StepDebug()

    # ------------------------------------------------------------------
    # Sensor checks
    # ------------------------------------------------------------------
    def _range_ok(self, sample: RangeSample, now_s: float) -> bool:
        u = self.p.ultrasonic
        return sample.fresh(now_s, u.max_age_s) and sample.distance_m <= u.max_range_m

    def _camera_ok(self, track: TrackState, now_s: float) -> bool:
        c = self.p.camera
        return track.fresh(now_s, c.max_age_s) and track.confidence >= c.min_confidence

    def _side_offset(self, left: Optional[float], right: Optional[float]):
        """Lateral offset of the car from the corridor centre.

        Positive means the car is right of centre, so it should steer left.
        Returns (offset or None, opening_side) where opening_side is +1 when
        the left side opened (corner or gap), -1 for the right, 0 for neither.
        """
        track, sensor = self.p.track, self.p.ultrasonic.side_sensor_offset_m
        half = track.width_m / 2
        expected = half - sensor                      # sensor to wall when centred (nominal width)
        # Largest left + right sum that is still a normal corridor. Uses the
        # widest expected width so a wide but normal section is not taken for a corner.
        widest = track.width_max_m - 2 * sensor + self.p.corner.opening_margin_m
        left_open = left is None or left > widest
        right_open = right is None or right > widest

        if left is not None and right is not None and left + right <= widest:
            offset = (left - right) / 2
            opening = 0
        elif not left_open and (right_open or left < right):
            offset = left - expected
            opening = -1
        elif not right_open:
            offset = expected - right
            opening = +1
        else:
            return None, 0
        return _clamp(offset, -half, half), opening

    # ------------------------------------------------------------------
    # Steering sources
    # ------------------------------------------------------------------
    def _ultrasonic_steer(self, offset: Optional[float], dt: float) -> Optional[float]:
        s = self.p.steering
        if offset is None:
            self._prev_offset = None
            self._offset_rate = 0.0
            return None
        if self._prev_offset is not None and dt > 0:
            raw = (offset - self._prev_offset) / dt
            alpha = dt / (s.rate_filter_s + dt) if s.rate_filter_s > 0 else 1.0
            self._offset_rate += alpha * (raw - self._offset_rate)
        self._prev_offset = offset
        return s.k_center * offset + s.k_center_d * self._offset_rate

    def _camera_steer(self, track: TrackState) -> Optional[float]:
        """Pure pursuit on the camera centreline (rear-axle frame)."""
        wheelbase = self.p.vehicle.wheelbase_m
        lookahead = self.p.steering.lookahead_m
        target = None
        for x, y in track.centerline:
            if x > 0 and math.hypot(x, y) >= lookahead:
                target = (x, y)
                break
        if target is None:
            ahead = [(x, y) for x, y in track.centerline if x > 0]
            if ahead and math.hypot(*ahead[-1]) >= 0.5 * lookahead:
                target = ahead[-1]
        if target is not None:
            x, y = target
            return math.atan2(2 * wheelbase * y, x * x + y * y)
        if track.heading_error_rad is not None:
            lateral = track.lateral_error_m or 0.0
            return track.heading_error_rad + math.atan2(2 * wheelbase * lateral, lookahead ** 2)
        return None

    def _camera_corner(self, track: TrackState) -> bool:
        if track.corner_distance_m is not None and track.corner_distance_m <= self.p.speed.corner_brake_start_m:
            return True
        return (track.curvature_inv_m is not None
                and abs(track.curvature_inv_m) >= self.p.corner.curvature_threshold)

    # ------------------------------------------------------------------
    # Main step
    # ------------------------------------------------------------------
    def step(self, sensors: SensorData, track: TrackState, now_s: float) -> ControlCommand:
        p = self.p
        max_steer = p.vehicle.max_steering_rad
        dt = 0.0 if self._prev_now is None else max(0.0, now_s - self._prev_now)
        self._prev_now = now_s
        dbg = StepDebug()

        dbg.left_ok = self._range_ok(sensors.left, now_s)
        dbg.right_ok = self._range_ok(sensors.right, now_s)
        dbg.front_ok = self._range_ok(sensors.front, now_s)
        dbg.camera_ok = self._camera_ok(track, now_s)
        left = sensors.left.distance_m if dbg.left_ok else None
        right = sensors.right.distance_m if dbg.right_ok else None
        front = sensors.front.distance_m if dbg.front_ok else None

        offset, opening = self._side_offset(left, right)
        dbg.offset_m, dbg.opening_side = offset, opening
        us_steer = self._ultrasonic_steer(offset, dt)
        cam_steer = self._camera_steer(track) if dbg.camera_ok else None
        if cam_steer is None:
            dbg.camera_ok = False
        if (not dbg.camera_ok and not self._turn_dir and opening == 0
                and us_steer is not None and (front is None or front > p.corner.front_turn_m)):
            us_steer -= p.steering.k_center * p.steering.straight_right_offset_m
        dbg.camera_corner = dbg.camera_ok and self._camera_corner(track)
        dbg.ultrasonic_steer, dbg.camera_steer = us_steer, cam_steer

        # ---- Steering -------------------------------------------------
        if dbg.camera_ok:
            self._turn_dir = 0
            self._turn_feedforward = None
            if dbg.camera_corner and track.curvature_inv_m:
                self._last_corner_curvature = track.curvature_inv_m
                self._last_corner_time = now_s
            if us_steer is None:
                weight = 1.0
            elif dbg.camera_corner:
                weight = p.steering.camera_weight_corner
            else:
                weight = p.steering.camera_weight_straight
            steer = weight * cam_steer + (1 - weight) * (us_steer or 0.0)
            dbg.camera_weight = weight
            dbg.mode = "FUSION_CORNER" if dbg.camera_corner else "FUSION"
            if us_steer is None:
                dbg.mode = "CAMERA_ONLY"
        else:
            steer = self._ultrasonic_only_steer(now_s, front, left, right, offset, opening, us_steer)
            if self._turn_dir:
                dbg.mode = "US_TURN" if self._turn_feedforward is None else "MEMORY_TURN"
            else:
                dbg.mode = "US_ONLY"
            if steer is None:
                return self._stop(dbg, "NO_GUIDANCE")
        dbg.turn_dir = self._turn_dir
        if self._turn_dir:
            dbg.turn_source = "camera_memory" if self._turn_feedforward is not None else "ultrasonic"

        # ---- Near-wall guard ------------------------------------------
        near, push = p.corner.side_near_m, p.corner.side_near_steer_frac * max_steer
        left_near = left is not None and left <= near
        right_near = right is not None and right <= near
        if left_near and not right_near:
            steer = min(steer, -push)
            dbg.near_wall = +1
            dbg.mode += "+NEAR_LEFT"
        elif right_near and not left_near:
            steer = max(steer, push)
            dbg.near_wall = -1
            dbg.mode += "+NEAR_RIGHT"
        steer = _clamp(steer, -max_steer, max_steer)

        # ---- Speed ----------------------------------------------------
        target = self._target_pwm(sensors, track, dbg, front, steer)
        if target is None:
            return self._stop(dbg, "FRONT_STOP" if dbg.front_ok else "FRONT_UNKNOWN_STOP")
        dbg.target_pwm = target

        step_rate = p.steering.max_rate_rad_s * dt
        self._steer += _clamp(steer - self._steer, -step_rate, step_rate) if dt > 0 else steer - self._steer
        rise, fall = p.speed.max_accel_per_s * dt, p.speed.max_decel_per_s * dt
        self._pwm += _clamp(target - self._pwm, -fall, rise)
        self._pwm = _clamp(self._pwm, 0.0, 1.0)
        self.debug = dbg
        return ControlCommand(self._pwm, self._steer)

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        c = self.p.corner
        wheelbase = self.p.vehicle.wheelbase_m

        # Release a held turn once the way ahead is open again.
        if self._turn_dir:
            if self._turn_feedforward is None:
                corridor_back = offset is not None and opening == 0
                release = (front is not None and front > c.front_release_m) or (front is None and corridor_back)
            else:
                release = ((front is not None and front > c.front_release_m)
                           or now_s - self._turn_started > c.max_memory_turn_s)
            if release:
                self._turn_dir = 0
                self._turn_feedforward = None

        # The camera just saw a corner: keep following its curvature.
        recent = now_s - self._last_corner_time <= c.camera_memory_s
        if not self._turn_dir and recent and self._last_corner_curvature:
            self._turn_dir = 1 if self._last_corner_curvature > 0 else -1
            self._turn_feedforward = math.atan(wheelbase * abs(self._last_corner_curvature))
            self._turn_started = now_s
            self._last_corner_curvature = None

        # No camera information: decide from the ultrasonics when the front closes in.
        if not self._turn_dir and front is not None and front < c.front_turn_m:
            if opening:
                self._turn_dir = opening
            elif left is not None and right is not None and abs(left - right) > c.turn_decision_margin_m:
                self._turn_dir = 1 if left > right else -1
            elif left is None and right is not None:
                self._turn_dir = 1
            elif right is None and left is not None:
                self._turn_dir = -1
            if self._turn_dir:
                self._turn_feedforward = None
                self._turn_started = now_s

        if not self._turn_dir:
            return us_steer
        if self._turn_feedforward is not None:
            return self._turn_dir * self._turn_feedforward + (us_steer or 0.0)
        return self._turn_dir * c.turn_steer_frac * self.p.vehicle.max_steering_rad

    def _target_pwm(self, sensors, track, dbg, front, steer) -> Optional[float]:
        s = self.p.speed
        target = s.straight_pwm
        if dbg.camera_ok:
            if track.corner_distance_m is not None:
                target = _interp(track.corner_distance_m, 0.0, s.corner_brake_start_m,
                                 s.corner_pwm, s.straight_pwm)
            if dbg.camera_corner:
                target = min(target, s.corner_pwm)
        else:
            target = s.fallback_pwm
            if self._turn_dir:
                target = min(target, s.corner_pwm)
        if not (dbg.left_ok or dbg.right_ok):
            target = min(target, s.fallback_pwm)
        if dbg.near_wall:
            target = min(target, s.corner_pwm)

        if front is not None:
            if front <= s.front_stop_m:
                return None
            target = min(target, _interp(front, s.front_stop_m, s.front_slow_m, s.creep_pwm, target))
        else:
            # No echo: either a far wall or a failed reading. Only keep moving
            # if another source shows the way ahead is open.
            if dbg.camera_ok and not dbg.camera_corner:
                target = min(target, s.blind_front_pwm)
            elif dbg.camera_ok or (dbg.offset_m is not None and dbg.opening_side == 0) or self._turn_dir:
                target = min(target, s.creep_pwm)
            else:
                return None

        max_steer = self.p.vehicle.max_steering_rad
        target *= 1 - s.steer_slowdown * min(abs(steer) / max_steer, 1.0)
        return _clamp(target, 0.0, 1.0)

    def _stop(self, dbg: StepDebug, mode: str) -> ControlCommand:
        dbg.mode = mode
        dbg.turn_dir = self._turn_dir
        dbg.target_pwm = 0.0
        self._pwm = 0.0
        self.debug = dbg
        return ControlCommand(0.0, self._steer)
