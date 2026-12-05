"""Opt-in field controller: early side-opening turn, with existing supervisor."""
from racing.fusion.controller import FusionController


class SideTurnFusion(FusionController):
    """Reuse all B control and safety logic; add an ultrasonic turn entry cue.

    Two distinct valid inner-side echoes plus a nearby outer wall confirm an
    opening even when front range remains long. No timeout alone initiates it.
    A restored corridor releases the turn. Existing front and side stops stay.
    """

    def reset(self):
        super().reset()
        self._side_dir = 0
        self._candidate_dir = 0
        self._candidate_count = 0
        self._candidate_stamp = None
        self._side_started = 0.0
        self._samples = None

    def step(self, sensors, track, now_s):
        self._samples = sensors
        return super().step(sensors, track, now_s)

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        p = self.p
        widest = p.track.width_max_m - 2 * p.ultrasonic.side_sensor_offset_m + p.corner.opening_margin_m
        if self._side_dir:
            if opening == 0 and left is not None and right is not None:
                self._side_dir = self._turn_dir = 0
            elif opening != self._side_dir or now_s - self._side_started > 5.0:
                # Do not continue a turn with conflicting/no side evidence.
                return None
            else:
                self._turn_dir = self._side_dir
                self._turn_feedforward = None
                return self._side_dir * p.corner.turn_steer_frac * p.vehicle.max_steering_rad
        candidate = 0
        if left is not None and right is not None:
            if left > widest and right <= 0.13:
                candidate = 1
            elif right > widest and left <= 0.13:
                candidate = -1
        if candidate:
            stamp = (self._samples.left if candidate > 0 else self._samples.right).captured_at_s
            if candidate != self._candidate_dir:
                self._candidate_count = 0
                self._candidate_stamp = None
            if stamp != self._candidate_stamp:
                self._candidate_count += 1
                self._candidate_stamp = stamp
            self._candidate_dir = candidate
            if self._candidate_count >= 2:
                self._side_dir = self._turn_dir = candidate
                self._turn_feedforward = None
                self._side_started = now_s
                self._candidate_dir = self._candidate_count = 0
                self._candidate_stamp = None
                return candidate * p.corner.turn_steer_frac * p.vehicle.max_steering_rad
        else:
            self._candidate_dir = self._candidate_count = 0
            self._candidate_stamp = None
        return super()._ultrasonic_only_steer(now_s, front, left, right, offset, opening, us_steer)
