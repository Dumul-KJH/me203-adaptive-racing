"""Opt-in post-S camera assistance; retain V2.1 as the default fallback.

A right turn followed by a corridor is only a route hint, not localization.
The independent supervisor and base front/side guards are unchanged.
"""
from racing.field.side_turn_v2 import SideTurnV2
from racing.interfaces import TrackState


class SideTurnV3(SideTurnV2):
    def __init__(self, params, duty_cap=.30):
        self.duty_cap = min(.40, duty_cap)
        super().__init__(params)

    def reset(self):
        super().reset()
        self._right_seen = False
        self._post_s_until = -1.0
        self._frame = None
        self._left_frames = 0
        self._cam_angle = None
        self._cam_straight = False
        self._assist = False
        self._straight_pairs = 0
        self._pair = None

    def step(self, sensors, track, now_s):
        self._assist = False
        self._cam_angle = self._camera_steer(track) if (
            self._camera_ok(track, now_s) and track.confidence >= .60
            and len(track.centerline) >= 2) else None
        if self._cam_angle is None or self._cam_angle < .12:
            self._left_frames = 0
        elif self._frame is None or track.captured_at_s > self._frame:
            self._left_frames += 1
        if self._frame is None or track.captured_at_s > self._frame:
            self._frame = track.captured_at_s
        self._cam_straight = (self._cam_angle is not None and abs(self._cam_angle) < .07
                              and not self._camera_corner(track))
        # Do not hand the actuator to the unvalidated full-camera controller.
        # V2 remains the primary policy; only the hook below can use vision.
        out = super().step(sensors, TrackState(now_s), now_s)
        if self._turn_dir == -1 and out.motor_pwm > 0:
            self._right_seen = True
        elif self._right_seen and self._normal(
                sensors.left.distance_m if self.debug.left_ok else None,
                sensors.right.distance_m if self.debug.right_ok else None):
            self._right_seen = False
            self._post_s_until = now_s + 12.0
        if self._turn_dir == 1:
            self._post_s_until = -1.0
        if self._assist and out.motor_pwm > 0:
            self.debug.mode = 'CAM_ASSIST' + ('+NEAR' if self.debug.near_wall else '')
        self.debug.camera_steer = self._cam_angle
        return out

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        steer = super()._ultrasonic_only_steer(now_s, front, left, right, offset, opening, us_steer)
        if (self._armed and now_s <= self._post_s_until and not self._turn_dir
                and self._left_frames >= 2 and self._cam_angle is not None
                and front is not None and self.p.speed.front_stop_m < front <= .75
                and left is not None and right is not None
                and min(left, right) >= .09 and max(left, right) <= .32
                and left - right >= -.03 and (steer is None or steer >= -.05)):
            self._assist = True
            self._slow_until = now_s + .35
            return max(steer or 0., min(self.p.vehicle.max_steering_rad, max(.18, self._cam_angle)))
        return steer

    def _target_pwm(self, sensors, track, dbg, front, steer):
        target = super()._target_pwm(sensors, track, dbg, front, steer)
        l = sensors.left.distance_m if dbg.left_ok else None
        r = sensors.right.distance_m if dbg.right_ok else None
        straight = (self._armed and target is not None and not self._assist and not self._uncertain
                    and not self._candidate and not self._turn_dir and not dbg.near_wall
                    and self._prev_now >= self._slow_until and self._cam_straight
                    and front is not None and front >= max(.65, self.p.speed.front_slow_m)
                    and self._normal(l, r) and min(l, r) >= .12 and abs(l-r) <= .04
                    and abs(steer) < .10)
        pair = (sensors.left.captured_at_s, sensors.right.captured_at_s)
        if not straight:
            self._straight_pairs = 0
            self._pair = None
        elif self._pair is None or all(a > b for a, b in zip(pair, self._pair)):
            self._straight_pairs += 1
            self._pair = pair
        if self._straight_pairs >= 3 and self.duty_cap > .30:
            return max(target, self.duty_cap)
        if self._assist and target is not None:
            return min(target, .25)
        return target
