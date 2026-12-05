"""Opt-in C6 turn persistence after an observed right turn.

The post-S cue is a prior, not a position measurement. Confirmed left
opening is still checked by the independent supervisor; no safety
thresholds are changed. V4 is restricted to the measured 30% cap.
"""
from racing.field.side_turn_v2 import SideTurnV2
from racing.field.side_turn_v3 import SideTurnV3
from racing.interfaces import RangeStatus


class SideTurnV4(SideTurnV3):
    def reset(self):
        super().reset()
        self._c6_since = None
        self._c6_exit_count = 0
        self._c6_exit_pair = None
        self._c6_front_stamp = None
        self._c6_near_front = 0
        self._c6_prepare_until = -1.0
        self._c6_mode = ""

    def step(self, sensors, track, now_s):
        self._c6_mode = ""
        out = super().step(sensors, track, now_s)
        if self._c6_mode and out.motor_pwm > 0:
            self.debug.mode = self._c6_mode
        return out

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        # Reuse V2.1, not the transient V3 camera intervention.
        steer = SideTurnV2._ultrasonic_only_steer(
            self, now_s, front, left, right, offset, opening, us_steer)
        if not self._armed:
            return steer
        in_scope = self._c6_since is not None or now_s <= self._post_s_until
        if not in_scope:
            self._c6_near_front = 0
            self._c6_prepare_until = -1.0
            return steer

        p = self.p
        max_steer = p.vehicle.max_steering_rad
        if self._c6_since is not None and now_s - self._c6_since > 5.0:
            # Never drive indefinitely on a remembered direction.
            self._c6_mode = "C6_HOLD_EXPIRED"
            return None

        fs = self._samples.front
        if fs.captured_at_s != self._c6_front_stamp:
            self._c6_front_stamp = fs.captured_at_s
            self._c6_near_front = (self._c6_near_front + 1
                                   if front is not None and p.speed.front_stop_m < front <= .75
                                   else 0)

        ls = self._samples.left
        # Supervisor S1 holds the last OK echo until two TIMEOUTs. This
        # accepts only a fresh filtered TIMEOUT, not INVALID or stale OK.
        timeout_left = (ls.status == RangeStatus.TIMEOUT
                        and 0 <= now_s - ls.captured_at_s <= p.ultrasonic.max_age_s)
        valid_open = (left is not None and right is not None
                      and left >= .24 and left - right > .10
                      and (right <= .16 or (left >= .45 and right <= .30)))
        missing_open = timeout_left and right is not None and .03 <= right <= .13
        # A near inside wall or missing outside wall cannot authorize a turn.
        if right is not None and right >= .03 and (valid_open or missing_open):
            if self._c6_since is None:
                self._c6_since = now_s
            self._c6_exit_count = 0
            self._c6_exit_pair = None
            self._turn_dir = 1
            self._turn_time = self._c6_since
            self._slow_until = now_s + .35
            self._assist = True
            self._c6_mode = "C6_TURN"
            return max_steer

        if self._c6_since is not None:
            # If open evidence disappears, do not label an unconfirmed
            # turn as safe. Use normal wall feedback only, or stop.
            self._turn_dir = 0
            exit_ok = (self._normal(left, right) and min(left, right) >= .10
                       and abs(left-right) <= .06 and front is not None
                       and front >= .60)
            pair = (ls.captured_at_s, self._samples.right.captured_at_s)
            if not exit_ok:
                self._c6_exit_count = 0
                self._c6_exit_pair = None
            elif self._c6_exit_pair is None or all(a > b for a,b in zip(pair,self._c6_exit_pair)):
                self._c6_exit_count += 1
                self._c6_exit_pair = pair
            if self._c6_exit_count >= 3:
                self._c6_since = None
                self._post_s_until = -1.0
                self._c6_prepare_until = -1.0
                self._c6_near_front = 0
            else:
                self._slow_until = now_s + .35
                self._assist = True
                self._c6_mode = "C6_RECENTER"
            return steer

        # Earlier, bounded preparation: camera and a plausible side corridor,
        # or an approaching front with left-side widening. No turn commitment
        # before side opening; preserve base front stop and near-wall guard.
        moderate = (left is not None and right is not None
                    and .12 <= left <= .32 and .09 <= right <= .26
                    and left-right >= .025)
        camera_left = self._cam_angle is not None and self._left_frames >= 2
        if (moderate and front is not None and p.speed.front_stop_m < front <= .75
                and self._c6_near_front >= 2
                and (camera_left or (front <= .60 and left-right >= .045))):
            self._c6_prepare_until = now_s + .40
        if (moderate and now_s <= self._c6_prepare_until
                and front is not None and p.speed.front_stop_m < front <= .80):
            self._assist = True
            self._slow_until = now_s + .35
            self._c6_mode = "C6_PREPARE"
            self._turn_dir = 0
            return max(steer or 0., .65 * max_steer)
        return steer
