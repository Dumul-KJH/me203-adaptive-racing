"""Opt-in V2: stationary start gate, wider side-opening cue, slow uncertainty.

No map, no guessed motion and no change to independent safety thresholds.
"""
from racing.fusion.controller import FusionController
from racing.interfaces import ControlCommand


class SideTurnV2(FusionController):
    def reset(self):
        super().reset()
        self._armed = False
        self._start_count = 0
        self._start_pair = None
        self._candidate = 0
        self._count = 0
        self._stamp = None
        self._turn_time = 0.0
        self._slow_until = 0.0
        self._samples = None
        self._uncertain = False

    def _normal(self, left, right):
        if left is None or right is None:
            return False
        p = self.p
        width = left + right + 2 * p.ultrasonic.side_sensor_offset_m
        return p.track.width_min_m <= width <= p.track.width_max_m

    def step(self, sensors, track, now_s):
        self._samples = sensors
        l = sensors.left.distance_m if self._range_ok(sensors.left, now_s) else None
        r = sensors.right.distance_m if self._range_ok(sensors.right, now_s) else None
        self._uncertain = False
        if not self._armed:
            centered = (self._normal(l, r) and min(l, r) >= .10
                        and abs(l-r) <= .08 and self._range_ok(sensors.front, now_s)
                        and sensors.front.distance_m > self.p.speed.front_stop_m)
            pair = (sensors.left.captured_at_s, sensors.right.captured_at_s)
            if not centered:
                self._start_count = 0
                self._start_pair = None
            elif self._start_pair is None or all(a > b for a, b in zip(pair, self._start_pair)):
                self._start_count += 1
                self._start_pair = pair
            if self._start_count < 3:
                # Run base bookkeeping, but never drive or steer while waiting.
                super().step(sensors, track, now_s)
                self._pwm = self._steer = 0.0
                self.debug.mode = 'START_WAIT'
                self.debug.target_pwm = 0.0
                return ControlCommand(0.0, 0.0)
            self._armed = True
            self._prev_offset = None
            self._offset_rate = 0.0
        return super().step(sensors, track, now_s)

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        p = self.p
        if not self._armed:
            return 0.0
        normal = self._normal(left, right)
        # Strong opening includes S curves, where the outer wall can be 25 cm away.
        # Earlier cue uses a width inconsistency AND a close opposite wall.
        candidate = 0
        if left is not None and right is not None and not normal:
            widest = p.track.width_max_m - 2*p.ultrasonic.side_sensor_offset_m
            for direction, inner, outer in ((1, left, right), (-1, right, left)):
                strong = inner > widest + p.corner.opening_margin_m and outer <= .30 and inner-outer >= .20
                early = inner >= .24 and outer <= .13 and inner+outer >= widest+.02 and inner-outer >= .13
                if strong or early:
                    candidate = direction
                    break
        if candidate:
            self._slow_until = now_s + .35
            stamp = (self._samples.left if candidate > 0 else self._samples.right).captured_at_s
            if candidate != self._candidate:
                self._candidate, self._count, self._stamp = candidate, 0, None
            if stamp != self._stamp:
                self._count += 1
                self._stamp = stamp
            if self._turn_dir and self._turn_dir != candidate:
                self._turn_dir = 0
            if self._count >= 2 and not self._turn_dir:
                self._turn_dir = candidate
                self._turn_time = now_s
            if self._turn_dir and now_s-self._turn_time > 5.0:
                return None
            # First evidence steers provisionally, never waits for a second echo
            # while driving in the opposite direction. Supervisor remains outermost.
            return candidate * p.vehicle.max_steering_rad * (1.0 if self._turn_dir else .85)
        self._candidate = self._count = 0
        self._stamp = None
        if normal:
            self._turn_dir = 0
            return us_steer
        # In a bend, oblique side rays can report a wider corridor than its
        # perpendicular width. Both fresh, moderately short echoes still
        # provide useful feedback. Do not arm a turn on this weaker evidence.
        # Keep the strict width check for the stationary start gate.
        if left is not None and right is not None:
            widest = p.track.width_max_m - 2*p.ultrasonic.side_sensor_offset_m
            excess = left + right - widest
            margin = p.corner.opening_margin_m
            if 0 < excess <= margin and min(left, right) >= .08 and max(left, right) <= .30:
                self._turn_dir = 0
                self._uncertain = True
                self._slow_until = now_s + .35
                # Use the measured difference, not the base controller's
                # one-wall offset or its derivative across a geometry change.
                delta = left - right
                self._prev_offset = delta / 2
                self._offset_rate = 0.0
                steer = p.steering.k_center * delta / 2
                if abs(delta) >= .03:
                    bias = p.vehicle.max_steering_rad * min(.55, excess / margin)
                    steer += bias if delta > 0 else -bias
                return steer
        self._uncertain = True
        self._slow_until = now_s + .35
        if self._turn_dir:
            outer = right if self._turn_dir > 0 else left
            if opening == self._turn_dir and outer is not None and now_s-self._turn_time <= 5.0:
                return self._turn_dir * p.vehicle.max_steering_rad
            self._turn_dir = 0
        # A single missing echo cannot start a turn. Use only existing wall
        # feedback when it actually steers away from the visible nearby wall.
        if left is None and right is not None and right <= .13:
            return max(0.0, us_steer or 0.0)
        if right is None and left is not None and left <= .13:
            return min(0.0, us_steer or 0.0)
        if left is not None and right is not None and min(left, right) <= .13:
            return max(0.0, us_steer or 0.0) if right < left else min(0.0, us_steer or 0.0)
        return None

    def _target_pwm(self, sensors, track, dbg, front, steer):
        target = super()._target_pwm(sensors, track, dbg, front, steer)
        if target is not None and (self._uncertain or self._candidate or self._turn_dir
                                   or self._prev_now < self._slow_until):
            return min(target, .25)
        return target
