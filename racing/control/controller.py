"""A2 hardware-free orchestration. All moving outputs are offline proposals only."""
from math import isfinite
from racing.interfaces import ControlCommand, SensorData, STOP_REQUEST, TrackState
from racing.control.config import ControllerConfig
from racing.control.wall_following import WallFollower
from racing.control.pure_pursuit import steering
from racing.control.safety import SafetyController


class RacingController:
    def __init__(self, config=None, *, execution='offline'):
        if execution != 'offline':
            raise ValueError('hardware execution disabled: A1/actuator validation pending')
        if config is not None and not isinstance(config, ControllerConfig):
            raise ValueError('expected validated ControllerConfig')
        self.config = config
        self.wall = WallFollower(config) if config else None
        self.safety = SafetyController(config) if config else None
        self.reset()

    def reset(self) -> None:
        if self.wall:
            self.wall.reset()
        self._last_time = None
        self._sample_times = None
        self._active = None
        self._latched = False
        self._corner_mode = False
        self._recovery_since = None
        self._recovery_times = None
        self._recovery_count = 0
        self._fault_times = None
        self._step_times = None
        self._last_restart_s = None
        self._escalated = False
        self.last_reason = 'reset'

    def _stop(self, reason):
        if not self._latched:
            # Moving -> stopped. Chatter (a fault soon after the last restart)
            # escalates the restart requirement; an isolated fault does not.
            self._escalated = (self._last_restart_s is not None and self._last_time is not None
                               and self._last_time - self._last_restart_s
                               <= self.config.restart_escalation_window_s)
        # Restart evidence must be newer than the samples present at the latest fault.
        self._fault_times = self._step_times
        if self._fault_times is None:
            self._escalated = True  # Unknown fault evidence: always use the full hold.
        self._latched = True
        self._recovery_since = None
        self._recovery_times = None
        self._recovery_count = 0
        if self.wall:
            self.wall.reset()
        self._active = None
        self.last_reason = reason
        return STOP_REQUEST

    def step(self, sensors: SensorData, track: TrackState, now_s: float) -> ControlCommand:
        if self.config is None:
            return self._stop('unconfigured')
        try:
            return self._step(sensors, track, now_s)
        except (ValueError, TypeError, AttributeError, ArithmeticError):
            return self._stop('invalid_input_or_computation')

    def _step(self, sensors, track, now_s):
        c = self.config
        self._step_times = None
        self._step_times = tuple(getattr(sensors, n).captured_at_s for n in ('left', 'front', 'right')) + (
            track.captured_at_s,)
        if not isfinite(now_s):
            return self._stop('invalid_clock')
        if self._last_time is not None:
            if now_s <= self._last_time:
                return self._stop('non_increasing_clock')
            if now_s - self._last_time > c.max_step_s:
                self._last_time = now_s
                return self._stop('control_gap')
        self._last_time = now_s
        reason = self.safety.check(sensors, now_s)
        if reason:
            return self._stop(reason)
        times = tuple(getattr(sensors, n).captured_at_s for n in ('left', 'front', 'right'))
        if self._sample_times and any(a < b for a, b in zip(times, self._sample_times)):
            return self._stop('sensor_time_regression')
        self._sample_times = times
        camera_fresh = track.fresh(now_s, c.camera_max_age_s)
        if camera_fresh:
            self._corner_mode = not self.safety.parallel_model_applicable(track)
        elif self._corner_mode:
            return self._stop('corner_camera_unavailable')
        if camera_fresh and not self.safety.camera_agrees(sensors, track):
            return self._stop('camera_ultrasonic_disagreement')
        active = c.mode
        if camera_fresh and not self.safety.parallel_model_applicable(track):
            active = 'pure_pursuit'  # Corner geometry: camera tracking, shared range safety.
        if active == 'pure_pursuit':
            try:
                if not camera_fresh:
                    raise ValueError('camera unavailable')
                angle = steering(track, c)
            except ValueError:
                if not c.allow_wall_fallback:
                    return self._stop('camera_path_unavailable')
                active = 'wall'
        if active == 'wall':
            if not self.safety.wall_available(sensors):
                return self._stop('ambiguous_wall_geometry')
            # Fresh camera evidence of a turn cannot be ignored by wall fallback.
            if camera_fresh:
                try:
                    camera_angle = steering(track, c)
                except ValueError:
                    return self._stop('ambiguous_camera_path')
                if abs(camera_angle) > c.max_steering_rad / 2:
                    return self._stop('corner_requires_camera_control')
            if self._active != 'wall':
                self.wall.reset()
            angle = self.wall.step(sensors)
        self._active = active
        pwm = c.cautious_pwm if active == 'wall' or abs(angle) > c.max_steering_rad / 2 else c.cruise_pwm
        command = self.safety.apply(ControlCommand(pwm, angle), sensors, now_s)
        if command == STOP_REQUEST:
            return self._stop('safety_output_stop')
        if self._latched:
            # Sensors this mode relies on: ultrasonics always, camera when it steers.
            used = 4 if active == 'pure_pursuit' else 3
            observations = self._step_times[:used]
            if self._recovery_times is not None and len(observations) != len(self._recovery_times):
                self._recovery_since = None
                self._recovery_times = None
                self._recovery_count = 0
            if self._recovery_since is None:
                self._recovery_since = now_s
            reference = self._recovery_times
            if reference is None and self._fault_times is not None:
                reference = self._fault_times[:used]
            if reference is None or all(a > b for a, b in zip(observations, reference)):
                self._recovery_count += 1
                self._recovery_times = observations
            hold, samples = (c.restart_hold_s, c.restart_samples) if self._escalated else (0., 1)
            if now_s - self._recovery_since + 1e-9 < hold or self._recovery_count < samples:
                self.last_reason = 'restart_wait'
                self.wall.reset()
                return STOP_REQUEST
            self._latched = False
            self._last_restart_s = now_s
            self.wall.reset()
        self.last_reason = active
        return command
