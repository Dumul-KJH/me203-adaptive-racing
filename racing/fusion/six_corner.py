"""Six-corner, three-lap profile for the angled-sonar course."""
from dataclasses import dataclass
import math

from racing.fusion.controller import FusionController, StepDebug
from racing.interfaces import RangeStatus, TrackState


@dataclass(frozen=True)
class Corner:
    direction: int                       # +1 left, -1 right
    preview_cm: float = 55.0
    turn_cm: float = 29.0
    preview_deg: float = 12.0             # front wheel angle, not vehicle yaw
    turn_deg: float = 20.0
    exit_front_cm: float = 60.0


# Start on the straight before C1. C4 and C5 form the linked left-right.
SEGMENTS = (
    Corner(+1),                         # C1
    Corner(+1),                         # C2
    Corner(+1),                         # C3
    Corner(+1),                         # S entry (C4-C5)
    Corner(+1),                         # C6
)
S_EXIT = Corner(-1, preview_cm=42.0, turn_cm=29.0)
LABELS = ("C1", "C2", "C3", "S", "C6")
LAPS = 3
RIGHT_WALL_TARGET_CM = 9.24              # raw sonar estimate for physical 8 cm at 60 deg
CORNER_TIMEOUT_S = 5.0
CONFIRM_PAIRS = 2
MIN_ARC_S = 0.35                         # rejects transient exit evidence at turn-in


class CourseController(FusionController):
    def __init__(self, params):
        for corner in (*SEGMENTS, S_EXIT):
            if not (params.speed.front_stop_m * 100 < corner.turn_cm < corner.preview_cm
                    < corner.exit_front_cm
                    and 0 < corner.preview_deg <= corner.turn_deg
                    <= math.degrees(params.vehicle.max_steering_rad)):
                raise ValueError("Invalid corner profile: check distance and steering limits")
        super().__init__(params)

    def reset(self):
        super().reset()
        self.completed = 0
        self._s_right = False
        self.terminal = False
        self.phase = "APPROACH"
        self._phase_at = 0.0
        self._opening_seen = False
        self._evidence = None
        self._stamps = ()
        self._count = 0

    def _change_phase(self, phase, now):
        self.phase = phase
        self._phase_at = now
        self._evidence = None
        self._stamps = ()
        self._count = 0

    def _confirmed(self, kind, stamps):
        if kind != self._evidence:
            self._evidence, self._stamps, self._count = kind, (), 0
        if kind is not None and (not self._stamps or all(
                new > old for new, old in zip(stamps, self._stamps))):
            self._stamps = stamps
            self._count += 1
        return self._count >= CONFIRM_PAIRS

    def step(self, sensors, track, now_s):
        if self.terminal:
            return self._stop(self.debug, self.debug.mode)
        self._samples = sensors
        # Reuse the existing steering/speed slew limits and stop logic.
        cmd = super().step(sensors, TrackState(now_s), now_s)
        if self.terminal:
            mode = "COURSE_DONE" if self.completed == len(SEGMENTS) * LAPS else "CORNER_TIMEOUT"
            return self._stop(StepDebug(), mode)
        mode = self.debug.mode
        lap, corner = divmod(self.completed, len(SEGMENTS))
        label = ("S_RIGHT" if self._s_right else "S_LEFT") if LABELS[corner] == "S" else LABELS[corner]
        self.debug.mode = f"L{lap + 1}_{label}_{self.phase}_{mode}"
        return cmd

    def _side_open(self, direction, now):
        inside, outside = ((self._samples.left, self._samples.right) if direction > 0
                           else (self._samples.right, self._samples.left))
        age = now - inside.captured_at_s
        return (0 <= age <= self.p.ultrasonic.max_age_s
                and self._range_ok(outside, now)
                and outside.distance_m > self.p.corner.side_near_m
                and (inside.status == RangeStatus.TIMEOUT or (
                    self._range_ok(inside, now)
                    and inside.distance_m > outside.distance_m + .12)))

    def _ultrasonic_only_steer(self, now, front, left, right, offset, opening, us_steer):
        index = self.completed % len(SEGMENTS)
        corner = S_EXIT if self._s_right else SEGMENTS[index]
        if (self.phase != "APPROACH" or self._s_right) and now - self._phase_at > CORNER_TIMEOUT_S:
            self.terminal = True
            return 0.0
        if front is not None and front <= self.p.speed.front_stop_m:
            self._confirmed(None, ())
            return 0.0

        if self.phase == "APPROACH":
            if front is not None and front * 100 <= corner.preview_cm:
                self._turn_dir = corner.direction
                self._change_phase("PREVIEW", now)
            else:
                # Use the existing paired-wall PD. Apply a P-only bias from
                # the calibrated right-wall target when approaching a left.
                if us_steer is not None and left is not None and right is not None and opening == 0:
                    if corner.direction > 0:
                        target_offset = (left + right) / 2 - RIGHT_WALL_TARGET_CM / 100
                        us_steer -= self.p.steering.k_center * target_offset
                return us_steer

        side_stamps = (self._samples.left.captured_at_s, self._samples.right.captured_at_s)
        side_open = self._side_open(corner.direction, now)
        if self.phase == "PREVIEW":
            # A close front echo or two fresh opening observations
            # can start the main turn. The distance is a tunable proxy for yaw.
            if front is not None and front * 100 <= corner.turn_cm:
                self._change_phase("ARC", now)
            elif self._confirmed("entry" if side_open else None, side_stamps):
                self._opening_seen = True
                self._change_phase("ARC", now)
            else:
                return corner.direction * math.radians(corner.preview_deg)

        elapsed = now - self._phase_at
        front_sample = self._samples.front
        front_open = (front is not None and front * 100 >= corner.exit_front_cm
                      or (front_sample.status == RangeStatus.TIMEOUT
                          and 0 <= now - front_sample.captured_at_s <= self.p.ultrasonic.max_age_s))
        if not self._opening_seen:
            self._opening_seen = self._confirmed("arc_open" if side_open else None, side_stamps)
            return corner.direction * math.radians(corner.turn_deg)
        paired_exit = (opening == 0 and left is not None and right is not None
                       and min(left, right) > self.p.corner.side_near_m
                       and abs(left - right) <= .10 and front_open)
        # C4 -> C5: opposite opening + a close front can take over without
        # waiting to re-centre between the two corners.
        s_left = index == 3 and not self._s_right
        linked = (s_left and front is not None
                  and front * 100 <= S_EXIT.preview_cm and self._side_open(-1, now))
        evidence = None
        if elapsed >= MIN_ARC_S and self._opening_seen:
            evidence = "linked" if linked else "exit" if paired_exit else None
        if self._confirmed(evidence, side_stamps):
            self._opening_seen = False
            if s_left:
                self._s_right = True
                if evidence == "linked":
                    self._turn_dir = -1
                    self._change_phase("PREVIEW", now)
                    return -math.radians(S_EXIT.preview_deg)
            else:
                self._s_right = False
                self.completed += 1
                if self.completed == len(SEGMENTS) * LAPS:
                    self.terminal = True
                    return 0.0
            self._turn_dir = 0
            self._change_phase("APPROACH", now)
            return us_steer
        return corner.direction * math.radians(corner.turn_deg)


def main():
    import sys
    from racing.fusion.run_course import main as run

    run(["--no-camera", "--record-every", "0", *sys.argv[1:]],
        controller_factory=CourseController)


if __name__ == "__main__":
    main()
