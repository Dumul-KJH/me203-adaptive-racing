"""Explicit opt-in field tuning on a separate post-repair pilot calibration.

No changes to the original calibration, independent supervisor, or actuator limits.
Speed/coast values in the pilot copy are estimates, not verified measurements.
Change one parameter between runs, not while the motor is powered.
"""
import argparse
from dataclasses import asdict, dataclass, replace
import json
import math
import os
from pathlib import Path

from racing.field.target_race import TargetRace
from racing.interfaces import ControlCommand, RangeStatus, SensorData
from racing.field import measurements as M

TUNE_FILE = Path("config/target_tune.local.json")
PILOT_FILE = Path("config/field_target_pilot.json")
BASE_FILE = Path("config/field_measurements.json")


@dataclass(frozen=True)
class Tuning:
    straight_pct: float = 80
    curve_pct: float = 55
    approach_pct: float = 45
    c6_pct: float = 35
    fallback_pct: float = 30
    center_kp: float = 3.0
    center_kd: float = .25
    lookahead_m: float = .35
    steer_rate: float = 8.
    accel_pwm_s: float = 2.5
    entry_m: float = .85
    entry_diff_m: float = .045
    entry_fraction: float = .65
    straight_distance_m: float = .55
    straight_angle_rad: float = .14
    straight_pairs: int = 2
    c6_exit_yaw: float = .9
    straight_hold_s: float = .18
    cruise_pct: float = 40
    corner_flow_pct: float = 30
    corner_flow_s: float = .45
    exit_pct: float = 30
    exit_window_s: float = 1.8
    transition_pct: float = 30
    front_pace_margin_m: float = .15
    front_flow_margin_m: float = .10
    preview_recenter: bool = False
    c6_recenter_pct: float = 30
    direct_straight: bool = False
    predictive_corner: bool = False
    camera_sonar_fusion: bool = False
    image_corner: bool = False
    course_prior_start: int = 0
    camera_corner_control: bool = False
    race_line_offset_m: float = 0.
    camera_entry_steer_frac: float = 0.
    priority_control: bool = False
    turn_start_m: float = .80
    turn_initial_frac: float = .25
    turn_full_frac: float = 1.
    turn_ramp_s: float = .35
    turn_cue_hold_s: float = 1.5
    turn_front_samples: int = 2
    turn_exit_pairs: int = 3
    turn_max_s: float = 3.
    turn_drive_s: float = 0.
    priority_straight_steer_frac: float = .45
    stable_straight: bool = False
    path_turn: bool = False
    priority_side_near_m: float = 0.  # opt-in uniform exam side clearance
    path_entry_rad: float = .12
    progressive_turn: bool = False
    camera_immediate_turn: bool = False
    camera_turn_row_px: float = 0.
    turn_rise_deg: float = 30.
    turn_release_deg: float = 55.
    turn_target_deg: float = 90.
    turn_clearance_m: float = .12
    turn_clearance_kp: float = 6.
    turn_clearance_kd: float = .20
    s_curve_path: bool = False  # measured-profile rolling C4+C5 planner
    approach_preview: bool = False  # opt-in bounded pre-turn camera steering
    unified_path: bool = False  # opt-in continuous local path/initial curvature
    bend_continuity: bool = False  # bounded branch entry and S fit continuity

    def validate(self):
        ranges = {
            "straight_pct": (30,100), "curve_pct": (25,85),
            "approach_pct": (25,65), "c6_pct": (25,55), "fallback_pct": (25,40),
            "center_kp": (1,6), "center_kd": (0,.8),
            "lookahead_m": (.30,.60), "steer_rate": (3,12),
            "accel_pwm_s": (.5,4), "entry_m": (.50,.95),
            "entry_diff_m": (.025,.10), "entry_fraction": (.30,.90),
            "straight_distance_m": (.40,.90), "straight_angle_rad": (.07,.20),
            "straight_pairs": (2,5), "c6_exit_yaw": (.70,1.30),
            "straight_hold_s": (0,.25), "cruise_pct": (25,55),
            "corner_flow_pct": (25,55), "corner_flow_s": (0,.60),
            "exit_pct": (30,75), "exit_window_s": (.5,2.0),
            "transition_pct": (30,55),
            "front_pace_margin_m": (.10,.20),
            "front_flow_margin_m": (.075,.15),
            "c6_recenter_pct": (30,50),
            "race_line_offset_m": (0,.06),
            "camera_entry_steer_frac": (0,.45),
            "turn_start_m": (.45,.95),
            "turn_initial_frac": (.10,.75),
            "turn_full_frac": (.40,1.),
            "turn_ramp_s": (.10,.80),
            "turn_cue_hold_s": (.30,2.0),
            "turn_front_samples": (1,3),
            "turn_exit_pairs": (2,4),
            "turn_max_s": (1.,4.),
            "turn_drive_s": (0.,3.),
            "path_entry_rad": (.06,.24),
            "priority_side_near_m": (0.,.08),
            "priority_straight_steer_frac": (.20,.65),
            "camera_turn_row_px": (0.,239.),
            "turn_rise_deg": (10.,50.),
            "turn_release_deg": (35.,75.),
            "turn_target_deg": (75.,105.),
            "turn_clearance_m": (.10,.16),
            "turn_clearance_kp": (0.,10.),
            "turn_clearance_kd": (0.,.5),
        }
        for key, (lo, hi) in ranges.items():
            v = getattr(self,key)
            if type(v) not in (int,float) or not math.isfinite(v) or not lo <= v <= hi:
                raise ValueError(f"{key}: expected number in [{lo}, {hi}]")
        if self.priority_side_near_m and (self.priority_side_near_m<.04 or not self.path_turn):
            raise ValueError("uniform priority side clearance requires path_turn and >=4 cm")
        if type(self.s_curve_path) is not bool or (self.s_curve_path and not (
                self.path_turn and self.priority_side_near_m and self.progressive_turn)):
            raise ValueError("s_curve_path requires measured priority clearance, path_turn and progressive_turn")
        if type(self.bend_continuity) is not bool or (self.bend_continuity and not (
                self.path_turn and self.priority_side_near_m and self.s_curve_path
                and not self.unified_path and not self.approach_preview)):
            raise ValueError("bend_continuity requires measured non-unified profile without approach_preview")
        if type(self.unified_path) is not bool or (self.unified_path and not (
                self.path_turn and self.priority_side_near_m and self.s_curve_path
                and not self.approach_preview)):
            raise ValueError("unified_path requires measured integrated profile and no approach_preview")
        if type(self.approach_preview) is not bool or (self.approach_preview and not (
                self.path_turn and self.priority_side_near_m and self.s_curve_path)):
            raise ValueError("approach_preview requires measured integrated priority profile")
        if type(self.camera_immediate_turn) is not bool:
            raise ValueError("camera_immediate_turn must be a boolean")
        if self.camera_immediate_turn and not (self.priority_control and self.progressive_turn):
            raise ValueError("camera_immediate_turn requires priority_control and progressive_turn")
        if self.camera_turn_row_px>0 and not self.camera_immediate_turn:
            raise ValueError("camera_turn_row_px requires camera_immediate_turn")
        if self.turn_drive_s and (not self.camera_turn_row_px or not self.camera_immediate_turn
                                  or not self.progressive_turn
                                  or self.turn_drive_s<.5
                                  or self.turn_drive_s+.4>self.turn_max_s):
            raise ValueError("turn_drive_s requires progressive camera row entry, .5..3 s and >=.4 s timeout reserve")
        if type(self.progressive_turn) is not bool:
            raise ValueError("progressive_turn must be a boolean")
        if self.progressive_turn and not self.priority_control:
            raise ValueError("progressive_turn requires priority_control")
        if not self.turn_rise_deg<self.turn_release_deg<self.turn_target_deg:
            raise ValueError("require turn_rise_deg < turn_release_deg < turn_target_deg")
        if type(self.path_turn) is not bool or (self.path_turn and not (
                self.priority_control and self.stable_straight and self.image_corner)):
            raise ValueError("path_turn requires priority_control, stable_straight and image_corner")
        if type(self.stable_straight) is not bool or (self.stable_straight and not self.priority_control):
            raise ValueError("stable_straight requires priority_control and a boolean flag")
        if type(self.priority_control) is not bool:
            raise ValueError("priority_control must be a boolean")
        if self.priority_control and not (self.image_corner and self.course_prior_start):
            raise ValueError("priority_control requires image_corner and known starting corner")
        if self.turn_initial_frac>self.turn_full_frac:
            raise ValueError("turn_initial_frac must not exceed turn_full_frac")
        if any(type(v) is not int for v in (self.turn_front_samples,self.turn_exit_pairs)):
            raise ValueError("turn sample counts must be integers")
        if 0<self.camera_entry_steer_frac<.15:
            raise ValueError("camera_entry_steer_frac must be 0 (legacy) or .15..45")
        if self.race_line_offset_m>.04 and not self.priority_control:
            raise ValueError("offset above 4 cm requires priority_control")
        if (self.race_line_offset_m or self.camera_entry_steer_frac) and not (self.camera_corner_control or self.priority_control):
            raise ValueError("racing line/entry angle requires camera_corner_control")
        if type(self.camera_corner_control) is not bool:
            raise ValueError("camera_corner_control must be a boolean")
        if self.camera_corner_control and not (self.image_corner and self.course_prior_start):
            raise ValueError("camera_corner_control requires image_corner and course_prior_start")
        if type(self.course_prior_start) is not int or not 0<=self.course_prior_start<=6:
            raise ValueError("course_prior_start must be 0 (off) or 1..6")
        if self.course_prior_start and not self.image_corner:
            raise ValueError("course_prior_start requires image_corner")
        if type(self.image_corner) is not bool:
            raise ValueError("image_corner must be a boolean")
        if type(self.camera_sonar_fusion) is not bool:
            raise ValueError("camera_sonar_fusion must be a boolean")
        if type(self.predictive_corner) is not bool:
            raise ValueError("predictive_corner must be a boolean")
        if type(self.direct_straight) is not bool:
            raise ValueError("direct_straight must be a boolean")
        if type(self.preview_recenter) is not bool:
            raise ValueError("preview_recenter must be a boolean")
        if type(self.straight_pairs) is not int:
            raise ValueError("straight_pairs must be an integer")
        if not self.fallback_pct <= self.approach_pct <= self.curve_pct <= self.straight_pct:
            raise ValueError("require fallback <= approach <= curve <= straight")
        if not self.fallback_pct <= self.c6_pct <= self.curve_pct:
            raise ValueError("require fallback <= c6 <= curve")
        if self.corner_flow_pct > self.curve_pct:
            raise ValueError("corner_flow_pct must not exceed curve_pct")
        if self.c6_recenter_pct > 30 and self.c6_recenter_pct > min(self.approach_pct,self.exit_pct):
            raise ValueError("c6_recenter_pct must not exceed approach_pct or exit_pct when enabled")
        if self.front_flow_margin_m > self.front_pace_margin_m:
            raise ValueError("front_flow_margin_m must not exceed front_pace_margin_m")
        if self.transition_pct > self.curve_pct and self.transition_pct > 30:
            raise ValueError("transition_pct must not exceed curve_pct when enabled")
        if self.exit_pct > self.straight_pct:
            raise ValueError("exit_pct must not exceed straight_pct")
        if self.cruise_pct > self.straight_pct:
            raise ValueError("cruise_pct must not exceed straight_pct")
        return self


def load_tuning(path=TUNE_FILE):
    return Tuning(**json.loads(Path(path).read_text())).validate()


def corner_flow_limit(gap, desired, near):
    """Interpolate pace with side clearance; no boost at/near the wall."""
    lower = max(.085, near + .005)
    if gap <= lower:
        return min(30., desired)
    fraction = min(1., (gap-lower)/max(.02, .13-lower))
    return min(desired, 30. + max(0., desired-30.)*fraction)


def transition_allowed(direction, left, right, angle, steer, curvature, distance,
                       normal, max_sum, near_wall, front_clear, confidence):
    """Moderate pace during recovery; never an authorization based on time alone.

    Distances are side echoes, not a guaranteed swept-body clearance.
    """
    if (not direction or near_wall or not front_clear or confidence < .6
            or any(x is None for x in (left,right,angle,steer,curvature,distance))):
        return False
    return (min(left,right)>=.10 and max(left,right)<=.30
            and (normal or .0 < left+right-max_sum <= .04)
            and .015 <= direction*(left-right) <= .12
            and 0 <= direction*steer <= .24
            and -.03 <= direction*angle <= .20
            and abs(curvature)<=1.4 and distance>=.35)


def post_s_preview(left, right, front, stop, entry, angle, distance, confidence,
                   left_frames, normal, in_scope, candidate, turn, c6_active):
    """Post-right-turn route hint AND current camera/corridor evidence.

    Only a provisional steering bias; not a committed turn or localization.
    """
    return (in_scope and not candidate and not turn and not c6_active
            and normal and left_frames>=2 and confidence>=.6
            and all(x is not None for x in (left,right,front,angle,distance))
            and min(left,right)>=.11 and max(left,right)<=.24
            and left-right>=.015
            and stop+.075<front<=entry
            and angle>=.12 and distance<=.60)


def recenter_geometry(left, right, angle, steer, curvature, distance, heading,
                      normal, confidence):
    """Allow moderate acceleration during an ordinary straight correction."""
    return (normal and confidence>=.6
            and all(x is not None for x in (left,right,angle,steer,curvature,distance))
            and min(left,right)>=.10 and abs(left-right)<=.10
            and abs(angle)<=.18 and abs(steer)<=.24
            and abs(curvature)<=1.0 and distance>=.45
            and (heading is None or abs(heading)<=.18))


def direct_straight_geometry(track, left, right, angle, steer, previous_steer, normal):
    """Recognize WallPerception's explicit two-wall STRAIGHT representation.

    None corner distance alone is not proof of a straight (BEND/OPENING
    may also lack range). Require both fitted boundaries, heading and zero
    curvature. A bounded off-centre correction is compatible with pace.
    """
    return (normal and track is not None and track.valid and track.confidence>=.6
            and track.corner_distance_m is None and track.curvature_inv_m==0.
            and len(track.left_boundary)>=2 and len(track.right_boundary)>=2
            and track.heading_error_rad is not None and abs(track.heading_error_rad)<=.16
            and all(x is not None for x in (left,right,angle,steer,previous_steer))
            and min(left,right)>=.11 and abs(left-right)<=.10
            and abs(angle)<=.18 and abs(steer)<=.18 and abs(previous_steer)<=.18)


def preview_turn_direction(track, left, right, front, angle, steer, normal,
                           stop, entry):
    """Provisional camera-led turn on a clear corridor, not a committed turn."""
    if (not normal or track is None or not track.valid or track.confidence<.6
            or any(x is None for x in (left,right,front,angle,steer,
                                      track.curvature_inv_m,track.corner_distance_m))
            or len(track.centerline)<3):
        return 0
    if not (min(left,right)>=.12 and stop+.10<front<=entry
            and .15<=track.corner_distance_m<=.55
            and abs(angle)>=.12 and abs(track.curvature_inv_m)>=1.0):
        return 0
    direction=1 if angle>0 else -1
    if (direction*track.curvature_inv_m<=0 or direction*(left-right)<-.015
            or direction*steer<-.08):
        return 0
    return direction


def open_path_geometry(track,left,right,angle,steer,previous_steer,normal):
    """Early straight exit when a distant next bend is already reported."""
    if (not normal or track is None or not track.valid or track.confidence<.6
            or any(x is None for x in (left,right,angle,steer,previous_steer,
                                      track.curvature_inv_m,track.corner_distance_m))
            or len(track.centerline)<3):
        return False
    # The camera's path must point along the corridor, not just have a
    # small pure-pursuit angle at one point.
    points=sorted((x,y) for x,y in track.centerline if x>=.15)
    if len(points)<3:
        return False
    x0,y0=points[0]
    x1,y1=points[-1]
    return (x1-x0>=.25 and abs(math.atan2(y1-y0,x1-x0))<=.16
            and min(left,right)>=.11 and abs(left-right)<=.10
            and abs(angle)<=.14 and abs(steer)<=.18 and abs(previous_steer)<=.18
            and abs(track.curvature_inv_m)<=.65 and track.corner_distance_m>=.55
            and (track.heading_error_rad is None or abs(track.heading_error_rad)<=.16))


class DirectStraightEvidence:
    """Two distinct consecutive valid camera frames; recheck geometry each tick."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.stamp, self.count = None, 0

    def observe(self, eligible, stamp):
        if not eligible or stamp is None:
            self.reset()
            return False
        if self.stamp is None or stamp>self.stamp:
            self.stamp = stamp
            self.count = min(2,self.count+1)
        elif stamp<self.stamp:
            self.reset()
            return False
        return self.count>=2


class ExitRecovery:
    """Recent observed turn plus distinct paired echoes of widening clearance.

    This tracks evidence, not vehicle position or heading. A bad pair discards
    the recovery trend; a recent turn alone never enables acceleration.
    """
    def __init__(self):
        self.reset()

    def reset(self):
        self.direction = 0
        self.turn_at = -math.inf
        self.pair = None
        self.previous = None
        self.count = 0

    def clear_trend(self):
        self.pair = self.previous = None
        self.count = 0

    def observe(self, now, direction, left, right, stamps, eligible, window):
        if direction:
            if direction != self.direction:
                self.clear_trend()
            self.direction, self.turn_at = direction, now
            self.clear_trend()
            return False
        if not self.direction or now-self.turn_at > window:
            self.reset()
            return False
        if (not eligible or left is None or right is None
                or max(now-x for x in stamps) > .15
                or min(now-x for x in stamps) < 0
                or abs(stamps[0]-stamps[1]) > .075):
            self.clear_trend()
            return False
        outer = right if self.direction>0 else left
        inner = left if self.direction>0 else right
        delta = inner-outer
        if delta < -.015:
            self.reset()
            return False
        if self.pair is None or all(a>b for a,b in zip(stamps,self.pair)):
            if self.previous is not None:
                old_outer,old_delta = self.previous
                improving = outer>=old_outer+.002 and delta<=old_delta+.005
                self.count = self.count+1 if improving else 0
            self.previous, self.pair = (outer,delta),stamps
        # On an intervening sequential sample, cancel if the visible gap
        # shrinks or imbalance grows. Do not count a partially updated pair.
        elif self.previous is not None and (outer<self.previous[0]-.003
                                            or delta>self.previous[1]+.01):
            self.clear_trend()
            return False
        return self.count>=1


class SideEchoCheck:
    """Confirm a sudden near-wall echo before using it for steering.

    Only the inner target controller sees the previous sample, with its
    original timestamp. Pending confirmation inhibits motor output.
    The outer supervisor receives the unchanged raw readings.
    """
    def __init__(self):
        self.last = None
        self.pending = None

    def update(self, sample, now):
        if not sample.fresh(now, .15):
            self.last = self.pending = None
            return sample, False
        if self.pending is not None:
            if sample.captured_at_s == self.pending.captured_at_s:
                return self.last, True
            # A genuinely persistent close wall is accepted on the next
            # distinct echo. A recovered reading is accepted as well.
            self.pending = None
            self.last = sample
            return sample, False
        old = self.last
        if (old is not None and old.fresh(now,.15)
                and sample.captured_at_s > old.captured_at_s
                and old.distance_m >= .12
                and .03 <= sample.distance_m <= .08
                and old.distance_m-sample.distance_m >= .05):
            self.pending = sample
            return old, True
        self.last = sample
        return sample, False


class TunedTargetRace(TargetRace):
    def __init__(self, params, rows, cap_pct, tuning):
        self.tune = tuning.validate()
        self.cap_pct = cap_pct
        self.c6_exit_yaw = tuning.c6_exit_yaw
        params.steering = replace(params.steering, k_center=tuning.center_kp,
                                  k_center_d=tuning.center_kd,
                                  lookahead_m=tuning.lookahead_m,
                                  max_rate_rad_s=tuning.steer_rate)
        params.speed = replace(params.speed, max_accel_per_s=tuning.accel_pwm_s)
        super().__init__(params, rows, cap_pct)

    def reset(self):
        super().reset()
        self._early_dir = 0
        self._early_count = 0
        self._early_stamp = None
        self._early_active = False
        self._fast_count = 0
        self._fast_pair = None
        self._fast_last_good = None
        self._flow_dir = 0
        self._flow_until = -math.inf
        self._exit = ExitRecovery()
        self._direct = DirectStraightEvidence()
        self._preview = DirectStraightEvidence()
        self._preview_dir = 0
        self._camera_lead = DirectStraightEvidence()
        self._camera_lead_kind = None
        self._camera_lead_mode = ""
        from racing.field.image_corner import ImageTurnMemory, ImageEntryHandoff
        self._image_memory=ImageTurnMemory()
        self._image_handoff=ImageEntryHandoff()
        from racing.field.course_prior import CoursePrior
        self.course_prior=(CoursePrior(self.tune.course_prior_start,
                          pause_grace=.25 if self.tune.camera_entry_steer_frac else 0.)
                          if self.tune.course_prior_start else None)
        self.course_cue_rejected=0
        from racing.field.camera_corner_control import CameraCornerControl
        self._camera_corner_control=CameraCornerControl()
        self.camera_corner_applied=False
        self.race_line_target=0.
        self.camera_corner_requested=None
        self._image_entry=False
        self._image_hold=False
        self._echo_left = SideEchoCheck()
        self._echo_right = SideEchoCheck()

    def _interrupt_camera_corner(self):
        prior=self.course_prior
        self._camera_corner_control.interrupt(
            bool(self._turn_dir or self._candidate or (prior and prior.active)),
            self.tune.camera_entry_steer_frac>0)

    def step(self, sensors, track, now_s):
        self._camera_lead_mode = ""
        self._image_entry=False
        self._image_hold=False
        self.camera_corner_applied=False
        self.race_line_target=0.
        self.camera_corner_requested=None
        self.course_cue_rejected=0
        left, lp = self._echo_left.update(sensors.left, now_s)
        right, rp = self._echo_right.update(sensors.right, now_s)
        cmd = super().step(SensorData(left, sensors.front, right), track, now_s)
        if lp or rp:
            self._pwm = 0.
            self._fast_count, self._fast_pair, self._fast_last_good = 0, None, None
            self._flow_dir, self._flow_until = 0, -math.inf
            self._exit.clear_trend()
            self._direct.reset()
            self._preview.reset()
            self._preview_dir = 0
            self._camera_lead.reset()
            self._camera_lead_kind = None
            self._image_memory.reset()
            self._image_handoff.reset()
            self._interrupt_camera_corner()
            self.camera_corner_applied=False
            self.debug.target_pwm = 0.
            self.debug.mode = "SIDE_ECHO_CHECK"
            return ControlCommand(0.,cmd.steering_rad)
        if cmd.motor_pwm<=0:
            self._interrupt_camera_corner()
            self.camera_corner_applied=False
            self._image_memory.reset()
            self._image_handoff.reset()
            self._camera_lead.reset()
            self._camera_lead_kind=None
        elif self._camera_lead_mode and self.debug.mode in ("US_ONLY","CAM_ASSIST"):
            self.debug.mode=self._camera_lead_mode
        return cmd

    def observe_course(self,sensors,now_s,command,supervised):
        """Called after independent supervisor; never changes its output."""
        prior=self.course_prior
        if prior is None:
            return
        moving=command.motor_pwm>0
        direction=0
        if (moving and supervised.turn_source=="ultrasonic"
                and supervised.turn_dir in (-1,1)
                and supervised.turn_dir*command.steering_rad>=.12):
            direction=supervised.turn_dir
        l,r,f=(sensors.left,sensors.right,sensors.front)
        fresh=all(self._range_ok(x,now_s) for x in (l,r,f))
        exit_ok=(fresh and not supervised.turn_dir
                 and not self._candidate and not self._uncertain
                 and not self._assist and self._c6_since is None
                 and not supervised.near_wall and not self._image_entry
                 and self._normal(l.distance_m,r.distance_m)
                 and min(l.distance_m,r.distance_m)>=.11
                 and abs(l.distance_m-r.distance_m)<=.10
                 and f.distance_m>=.60
                 and abs(l.captured_at_s-r.captured_at_s)<=.075
                 and abs(command.steering_rad)<=.18)
        before=prior.state()
        soft_stop=(not supervised.stop_reason and not supervised.latched
                   and supervised.b_mode in ("NO_GUIDANCE","SIDE_ECHO_CHECK"))
        prior.observe(now_s,direction,moving,exit_ok,(l.captured_at_s,r.captured_at_s),
                      soft_stop=soft_stop)
        if prior.corner!=before[0]:
            self._camera_corner_control.reset()
        if not moving:
            if soft_stop:
                self._interrupt_camera_corner()
            else:
                self._camera_corner_control.abort()
        if prior.state()!=before:
            self._image_handoff.reset()
            if not self._image_memory.exiting:
                self._image_memory.reset()

    def _ultrasonic_only_steer(self, now_s, front, left, right, offset, opening, us_steer):
        steer = super()._ultrasonic_only_steer(now_s, front, left, right, offset, opening, us_steer)
        self._early_active = False
        t, v = self.tune, self._vision
        angle = self._camera_steer(v) if v is not None and self._camera_ok(v,now_s) else None
        direction = 0
        if t.image_corner:
            self._image_memory.observe_turn(self._turn_dir,now_s)
        if (t.preview_recenter and self._armed and steer is not None
                and v is not None and angle is not None
                and post_s_preview(left,right,front,self.p.speed.front_stop_m,
                                   t.entry_m,angle,v.corner_distance_m,v.confidence,
                                   self._left_frames,self._normal(left,right),
                                   now_s<=self._post_s_until,self._candidate,
                                   self._turn_dir,self._c6_since is not None)):
            self._early_active = True
            self._assist = True
            self._slow_until = now_s+.25
            self._c6_mode = "C6_PREVIEW"
            self._image_handoff.reset()
            self._camera_lead.reset()
            self._camera_lead_kind=None
            return max(steer,min(self.p.vehicle.max_steering_rad,
                                 max(angle,.65*self.p.vehicle.max_steering_rad)))
        # In image mode do not let untrusted metric bend angles overwrite
        # ordinary ultrasonic steering. The C6 policy above remains intact.
        if t.image_corner:
            cue=getattr(v,"image_cue",None)
            from racing.field.image_corner import entry_clearance
            handoff=self._image_handoff
            prior=self.course_prior
            if t.camera_corner_control:
                # Camera can continue through the ordinary turn, rather than
                # losing authority at the first ultrasonic opening/candidate.
                # C6-specific recovery is still owned by the previous policy.
                fresh=cue is not None and self._camera_ok(v,now_s)
                if (fresh and cue.direction and not prior.allows(cue.direction)):
                    self.course_cue_rejected=cue.direction
                command=None
                if (self._armed and prior.expected and self._c6_since is None
                        and not self._assist and steer is not None
                        and prior.active in (0,prior.expected)
                        and prior.pause_since is None):
                    command=self._camera_corner_control.update(
                        expected=prior.expected,cue=cue if fresh else None,
                        stamp=v.captured_at_s if fresh else None,now=now_s,
                        left=left,right=right,front=front,normal=self._normal(left,right),
                        stop=self.p.speed.front_stop_m,entry=t.entry_m,
                        near=self.p.corner.side_near_m,baseline=steer,us_steer=us_steer,
                        max_steer=self.p.vehicle.max_steering_rad,
                        sonar_direction=self._turn_dir or self._candidate,
                        entry_steer_frac=t.camera_entry_steer_frac,
                        outside_target=t.race_line_offset_m if prior.corner!=5 else 0.,
                        nominal_side_sum=self.p.track.width_m-2*self.p.ultrasonic.side_sensor_offset_m)
                if command is not None:
                    self.camera_corner_requested=command
                    self.camera_corner_applied=True
                    self._early_active=True
                    self._assist=True
                    self._slow_until=now_s+.25
                    return command
                # No image authority without current evidence. The known
                # sensor policy remains available, including S transitions.
                handoff.reset()
                # Only a known approach corridor may move toward the
                # outside line. No bias on the S connector, an active turn,
                # C6 recovery, or ambiguous geometry.
                if (t.race_line_offset_m and self._armed and fresh and prior.expected
                        and prior.corner!=5 and not prior.active
                        and not self._candidate and not self._turn_dir
                        and not self._uncertain and not self._assist and self._c6_since is None
                        and prior.pause_since is None
                        and front is not None and front>=max(.60,self.p.speed.front_stop_m+.15)):
                    from racing.field.camera_corner_control import outside_line, recover_outside_allowed
                    progressive=t.camera_entry_steer_frac>0
                    normal=self._normal(left,right)
                    nominal=self.p.track.width_m-2*self.p.ultrasonic.side_sensor_offset_m
                    recover=(recover_outside_allowed(prior.expected,left,right,normal,
                                                    nominal,t.race_line_offset_m)
                             if progressive else (self._camera_corner_control.started is None
                                                   and cue.direction!=prior.expected and normal))
                    if recover:
                        self.race_line_target,steer=outside_line(
                            prior.expected,t.race_line_offset_m,left,right,steer,
                            self.p.steering.k_center,self.p.vehicle.max_steering_rad,
                            self.p.corner.side_near_m)
                return steer
            if prior is not None:
                if not prior.expected or prior.active:
                    handoff.reset()
                    return steer
                if (cue is not None and self._camera_ok(v,now_s)
                        and cue.direction and not prior.allows(cue.direction)):
                    # Do not seed either direction memory with a rejected cue.
                    # Also do not pretend a contradictory frame supports a hold.
                    self.course_cue_rejected=cue.direction
                    handoff.reset()
                    if not self._image_memory.confirmed:
                        self._image_memory.reset()
                    return steer
            if self._candidate or self._turn_dir or self._c6_since is not None or self._assist:
                handoff.reset()
                return steer
            fresh=cue is not None and self._camera_ok(v,now_s)
            if fresh and cue.bilateral:
                handoff.reset()
            eligible=(fresh and self._armed and steer is not None and not self._uncertain)
            normal=self._normal(left,right)
            def clear_for(direction,continuing):
                return eligible and entry_clearance(
                    direction,left,right,front,self.p.speed.front_stop_m,t.entry_m,
                    self.p.corner.side_near_m,normal,steer,continuing)
            proposed=0
            if eligible and cue.direction and not handoff.direction and clear_for(cue.direction,False):
                proposed=self._image_memory.entry(cue,now_s)
            was_active=bool(handoff.direction)
            direction=handoff.update(cue if fresh else None,
                        v.captured_at_s if fresh else None,now_s,proposed,
                        clear_for(proposed,False),clear_for(handoff.direction,True))
            if direction:
                self._image_entry=True
                self._image_hold=was_active
                self._early_active=True
                self._assist=True
                self._slow_until=now_s+.25
                amount=.65*self.p.vehicle.max_steering_rad
                return direction*max(direction*steer,amount)
            return steer
        # A fresh camera path leads steering on ordinary clear geometry,
        # not only after the side-opening threshold. Retain the C6 and
        # committed-turn state machines and the base near-wall guard.
        proposal=None
        if (t.camera_sonar_fusion and self._armed and not self._candidate
                and not self._turn_dir and self._c6_since is None
                and not self._uncertain and not self._assist and angle is not None):
            from racing.field.camera_fusion import camera_lead_command
            proposal=camera_lead_command(v,left,right,front,angle,steer,us_steer,
                                         self._normal(left,right),self.p.speed.front_stop_m,
                                         t.entry_m,self.p.vehicle.max_steering_rad)
        kind=proposal[0] if proposal is not None else None
        if kind!=self._camera_lead_kind:
            self._camera_lead.reset()
            self._camera_lead_kind=kind
        if self._camera_lead.observe(proposal is not None,v.captured_at_s if proposal else None):
            self._preview.reset()
            self._preview_dir=0
            self._early_dir=self._early_count=0
            self._early_stamp=None
            if kind=="straight":
                self._camera_lead_mode="CAMERA_FUSED_STRAIGHT"
            else:
                self._camera_lead_mode="CAMERA_FUSED_ENTRY"
                self._early_active=True
                self._assist=True
                self._slow_until=now_s+.25
            return proposal[1]
        # Earlier than the historical 19 cm inner-wall / delta gate.
        # Use two agreeing fresh camera frames, then steer proportionally
        # rather than committing full lock before the opening exists.
        preview=0
        if (t.predictive_corner and self._armed and steer is not None
                and not self._candidate and not self._turn_dir
                and self._c6_since is None and not self._uncertain and angle is not None):
            preview=preview_turn_direction(v,left,right,front,angle,steer,
                                           self._normal(left,right),
                                           self.p.speed.front_stop_m,t.entry_m)
        if preview!=self._preview_dir:
            self._preview.reset()
            self._preview_dir=preview
        if self._preview.observe(bool(preview),v.captured_at_s if preview else None):
            self._early_active=True
            self._assist=True
            self._slow_until=now_s+.25
            self._early_dir=self._early_count=0
            self._early_stamp=None
            max_steer=self.p.vehicle.max_steering_rad
            amount=min(.65*max_steer,max(.12,abs(angle)))
            return preview*max(preview*steer,amount)
        if (self._armed and steer is not None and not self._turn_dir and self._c6_since is None
                and left is not None and right is not None and min(left,right)>=.09
                and front is not None and self.p.speed.front_stop_m+.05 < front <= t.entry_m
                and angle is not None and v.confidence>=.6 and abs(angle)>=.12
                and v.corner_distance_m is not None and v.corner_distance_m<=t.entry_m):
            delta = left-right
            if abs(delta)>=t.entry_diff_m and max(left,right)>=.19 and delta*angle>0:
                direction = 1 if angle>0 else -1
        if not direction:
            self._early_dir = self._early_count = 0
            self._early_stamp = None
        else:
            if direction != self._early_dir:
                self._early_dir, self._early_count, self._early_stamp = direction,0,None
            if self._early_stamp is None or v.captured_at_s>self._early_stamp:
                self._early_count += 1
                self._early_stamp = v.captured_at_s
            if self._early_count>=2:
                # A provisional, corroborated steering bias, not a committed
                # ultrasonic turn. The base side-wall guard still runs after this.
                self._early_active = True
                self._assist = True
                self._slow_until = now_s+.25
                amount = min(self.p.vehicle.max_steering_rad,
                             max(abs(angle), t.entry_fraction*self.p.vehicle.max_steering_rad))
                return direction*max(direction*steer, amount)
        return steer

    def _target_pwm(self, sensors, track, dbg, front, steer):
        baseline = super()._target_pwm(sensors, track, dbg, front, steer)
        if baseline is None or not self._armed:
            self._fast_count, self._fast_pair, self._fast_last_good = 0, None, None
            self._flow_dir, self._flow_until = 0, -math.inf
            self._exit.reset()
            self._direct.reset()
            self._preview.reset()
            self._preview_dir = 0
            self._camera_lead.reset()
            self._camera_lead_kind=None
            self._image_memory.reset()
            self._image_handoff.reset()
            self._interrupt_camera_corner()
            self.camera_corner_applied=False
            return baseline
        t, v = self.tune, self._vision
        now = self._prev_now
        def pwm(pct):
            return min(self.cap_pct, pct)/100.
        l = sensors.left.distance_m if dbg.left_ok else None
        r = sensors.right.distance_m if dbg.right_ok else None
        angle = self._camera_steer(v) if v is not None and self._camera_ok(v,now) else None
        vision = angle is not None and v.confidence>=.4
        # Extra pace eligibility margins only; the calibrated hard stop and
        # independent age-adjusted supervisor remain unchanged.
        clear = front is not None and front>=self.p.speed.front_stop_m+t.front_pace_margin_m
        sides = l is not None and r is not None and min(l,r)>=.10
        distance = v.corner_distance_m if vision else None
        k = abs(v.curvature_inv_m or 0.) if vision else math.inf
        # The camera's distance estimate alone is not a confirmed turn.
        bend = (vision and distance is not None and distance<=t.entry_m
                and (abs(angle)>=.12 or k>=1.0))
        if t.image_corner:
            cue=getattr(v,"image_cue",None)
            if self.camera_corner_applied:
                self._fast_count,self._fast_pair,self._fast_last_good=0,None,None
                self._direct.reset()
                self._exit.reset()
                if (clear and sides and not dbg.near_wall and not self._uncertain
                        and min(l,r)>=.12):
                    self._pace_mode="TARGET_CAMERA_CORNER"
                    return pwm(corner_flow_limit(min(l,r),min(t.approach_pct,t.curve_pct,45),
                                                 self.p.corner.side_near_m))
                self._pace_mode="TARGET_CAMERA_CORNER_SLOW"
                return min(baseline,.30)
            if self._image_entry:
                self._image_memory.exit(False,None)
                self._fast_count,self._fast_pair,self._fast_last_good=0,None,None
                self._direct.reset()
                self._exit.reset()
                self._pace_mode="TARGET_IMAGE_HOLD" if self._image_hold else "TARGET_IMAGE_ENTRY"
                if clear and sides and min(l,r)>=.12 and not dbg.near_wall:
                    return pwm(t.approach_pct)
                return min(baseline,.30)
            image_exit=(cue is not None and self._camera_ok(v,now) and cue.bilateral
                        and not cue.direction and clear and front>=.65
                        and sides and min(l,r)>=.11 and abs(l-r)<=.10
                        and self._normal(l,r) and not dbg.near_wall
                        and not self._candidate and not self._turn_dir
                        and not self._uncertain and not self._assist and not self._early_active
                        and self._c6_since is None and abs(steer)<=.18
                        and abs(self._steer)<=.18)
            if self._image_memory.exit(image_exit,v.captured_at_s if image_exit else None):
                self._flow_dir,self._flow_until=0,-math.inf
                self._exit.reset()
                self._pace_mode="TARGET_IMAGE_EXIT"
                return pwm(t.straight_pct)
            # A brief interruption in a current image-entry sequence is not
            # permission to reaccelerate before side/visual evidence returns.
            if (self._image_handoff.pending(now)
                    or (self._image_memory.direction and not self._image_memory.confirmed
                        and now-self._image_memory.at<=.30)):
                self._fast_count,self._fast_pair,self._fast_last_good=0,None,None
                self._direct.reset()
                if not dbg.near_wall:
                    self._pace_mode="TARGET_IMAGE_WAIT"
                return min(baseline,pwm(t.approach_pct))
        # WallPerception encodes a recognized straight as two fitted walls,
        # zero curvature and no corner distance. The historical pace gate
        # rejected exactly that case. Confirm fresh frames rather than waiting
        # for the old turn cooldown or perfect centering. Never treat unknown
        # curvature or a missing corner distance by itself as a straight.
        c6_released_geometry = (self._c6_since is None and not self._assist)
        direct_ok = (t.direct_straight and clear and front>=.60
                     and sides and vision and not dbg.near_wall
                     and not self._candidate and not self._turn_dir
                     and not self._uncertain and not self._early_active
                     and c6_released_geometry
                     and (direct_straight_geometry(v,l,r,angle,steer,self._steer,
                                                   self._normal(l,r))
                          or (t.predictive_corner and not bend
                              and open_path_geometry(v,l,r,angle,steer,self._steer,
                                                     self._normal(l,r)))))
        if self._direct.observe(direct_ok,v.captured_at_s if vision else None):
            self._flow_dir, self._flow_until = 0, -math.inf
            self._exit.reset()
            self._pace_mode = "TARGET_DIRECT_STRAIGHT"
            return pwm(t.straight_pct)
        # Target-relative error for straight pace eligibility only.
        # Raw distances and independent clearance thresholds are unchanged.
        line_error=abs(l-r-2*self.race_line_target) if sides else math.inf
        corridor = (clear and sides and vision and self._normal(l,r)
                    and line_error<=.06 and not dbg.near_wall
                    and not self._candidate and not self._turn_dir
                    and not self._uncertain and not self._assist and self._c6_since is None
                    and now>=self._slow_until and not bend)
        straight = (corridor and abs(angle)<t.straight_angle_rad
                    and abs(steer)<t.straight_angle_rad and k<.9
                    and distance is not None and distance>=t.straight_distance_m)
        # Hold only through small threshold fluctuations on an independently
        # clear corridor. A turn cue, missing sensor, near wall or stop cancels
        # immediately; this is not a blind timed drive.
        relaxed = (corridor and abs(angle)<t.straight_angle_rad+.06
                   and abs(steer)<t.straight_angle_rad+.06 and k<.9
                   and distance is not None and distance>=max(.40,t.straight_distance_m-.10))
        stamp = (sensors.left.captured_at_s,sensors.right.captured_at_s)
        if straight:
            if self._fast_pair is None or all(a>b for a,b in zip(stamp,self._fast_pair)):
                self._fast_count+=1
                self._fast_pair=stamp
            if self._fast_count>=t.straight_pairs:
                self._fast_last_good=now
        elif not (relaxed and self._fast_last_good is not None
                  and now-self._fast_last_good<=t.straight_hold_s):
            self._fast_count,self._fast_pair,self._fast_last_good=0,None,None
        self._pace_mode = ""
        # Acceleration during recent-turn recentering, not a new steering
        # rule. Retain the turn history through slow wall recovery, but
        # require current straight-looking geometry and improving echoes.
        if self._c6_since is not None or self._early_active:
            self._exit.reset()
        if (self._candidate and self._exit.direction
                and self._candidate != self._exit.direction):
            self._exit.reset()
        exit_geometry = (clear and sides and vision and v.confidence>=.6
                         and self._normal(l,r) and not dbg.near_wall
                         and not self._candidate and not self._turn_dir
                         and not self._uncertain and not self._assist
                         and self._c6_since is None and not bend
                         and abs(angle)<=.14 and abs(steer)<=.18 and k<.9
                         and v.curvature_inv_m is not None
                         and distance is not None and distance>=t.straight_distance_m
                         and abs(l-r)<=.10 and min(l,r)>=.10
                         and (v.heading_error_rad is None or abs(v.heading_error_rad)<=.18))
        observed_turn = (self._turn_dir if self._c6_since is None
                         and self._turn_dir*steer>=.10 else 0)
        transition_geometry = (t.transition_pct>30 and not self._candidate
                               and not self._turn_dir and not self._early_active
                               and self._c6_since is None and vision
                               and transition_allowed(
                                   self._exit.direction,l,r,angle,steer,
                                   v.curvature_inv_m,distance,self._normal(l,r),
                                   self.p.track.width_max_m-2*self.p.ultrasonic.side_sensor_offset_m,
                                   dbg.near_wall,clear,v.confidence))
        # Collect the improving-pair trend before perfect straight alignment.
        # A new candidate, missing/stale echo, opposed camera or close wall
        # still prevents either exit acceleration mode.
        exit_ready = self._exit.observe(now, observed_turn, l, r, stamp,
                                       exit_geometry or transition_geometry, t.exit_window_s)
        if self._fast_count>=t.straight_pairs and (straight or relaxed):
            self._exit.reset()
        elif (t.exit_pct>30 and exit_ready and exit_geometry
                and self._exit.direction*steer>=0
                and self._exit.direction*(l-r)>=.015):
            self._pace_mode = "TARGET_EXIT"
            # Preserve the same 30%-near-wall floor and rise with
            # clearance rather than jumping straight to full duty.
            return pwm(corner_flow_limit(min(l,r),t.exit_pct,
                                         self.p.corner.side_near_m))
        elif exit_ready and transition_geometry:
            self._pace_mode = "TARGET_TRANSITION"
            return pwm(corner_flow_limit(min(l,r),
                                         min(t.transition_pct,t.approach_pct),
                                         self.p.corner.side_near_m))
        # Corner flow is explicitly enabled above 30%. Retain the existing
        # steering policy and front stop; require fresh two-sided feedback
        # and non-conflicting vision. Never use time alone to authorize boost.
        flow_clear = (front is not None and front >= self.p.speed.front_stop_m+t.front_flow_margin_m
                      and l is not None and r is not None and min(l,r)>=.09
                      and vision and v.confidence>=.6 and not dbg.near_wall
                      and self._c6_since is None)
        if not flow_clear or (self._flow_dir and
                (self._flow_dir*angle<-.06 or self._flow_dir*steer<-.03 or
                 (self._turn_dir and self._turn_dir!=self._flow_dir) or
                 (self._candidate and self._candidate!=self._flow_dir))):
            self._flow_dir, self._flow_until = 0, -math.inf
        if self._fast_count>=t.straight_pairs and (straight or relaxed):
            self._flow_dir, self._flow_until = 0, -math.inf
            self._pace_mode = "TARGET_STRAIGHT"
            return pwm(t.straight_pct)
        if t.corner_flow_pct>30 and flow_clear:
            direction = self._turn_dir
            delta = l-r
            # Only a committed turn with supporting opening and steering
            # can establish the recent direction. Neutral vision is allowed,
            # opposing vision is not. No new steering command is created.
            if (direction and direction*delta>=.13 and direction*steer>=.10
                    and direction*angle>=-.03):
                self._flow_dir, self._flow_until = direction, now+t.corner_flow_s
                self._pace_mode = "TARGET_CURVE_FLOW"
                return pwm(corner_flow_limit(min(l,r), t.curve_pct,
                                             self.p.corner.side_near_m))
            # Continue at a bounded recovery pace only while current
            # centering feedback is still turning in the observed direction.
            direction = self._flow_dir
            if (direction and now<=self._flow_until
                    and direction*delta>=.035 and direction*steer>=.06
                    and direction*angle>=-.03 and not self._candidate
                    and max(l,r)<=.32):
                self._pace_mode = "TARGET_CURVE_RECOVERY"
                return pwm(corner_flow_limit(min(l,r), t.corner_flow_pct,
                                             self.p.corner.side_near_m))
        # C6 may remain in its recenter state while the independent
        # release counter / estimated yaw catches up. Do not change those
        # state transitions; only allow a bounded pace on current clear geometry.
        if (t.c6_recenter_pct>30 and clear and sides and vision
                and self._c6_since is not None and self._c6_mode=="C6_RECENTER"
                and not self._turn_dir and not self._candidate
                and not self._uncertain and not dbg.near_wall and not bend
                and recenter_geometry(l,r,angle,steer,v.curvature_inv_m,distance,
                                      v.heading_error_rad,self._normal(l,r),v.confidence)):
            self._pace_mode = "TARGET_C6_RECENTER"
            return pwm(corner_flow_limit(min(l,r),t.c6_recenter_pct,
                                         self.p.corner.side_near_m))
        if clear and sides and vision and not dbg.near_wall:
            if self._c6_since is not None and self._turn_dir==1 and angle>.10 and v.confidence>=.6:
                self._pace_mode = "TARGET_C6"
                return pwm(t.c6_pct)
            if self._c6_since is None and self._turn_dir and self._turn_dir*angle>.10 and v.confidence>=.6:
                self._pace_mode = "TARGET_CURVE"
                return pwm(t.curve_pct)
            # A confirmed side opening but a neutral camera can use a
            # moderate curve pace only with generous outer clearance.
            direction = self._turn_dir
            if (self._c6_since is None and direction and not self._assist
                    and direction*angle>=-.03 and abs(angle)<=.20
                    and min(l,r)>=.12 and direction*(l-r)>=.20
                    and v.confidence>=.6):
                self._pace_mode = "TARGET_CURVE"
                return pwm(min(t.curve_pct,t.approach_pct))
            if self._early_active or (self._normal(l,r) and not self._uncertain
                    and v.confidence>=.6 and bend):
                self._pace_mode = "TARGET_APPROACH"
                return pwm(t.approach_pct)
        # Do not require recent turn memory or perfect centering before a
        # moderate straight correction. Existing full-speed gate is unchanged.
        if (t.preview_recenter and clear and sides and vision and not dbg.near_wall
                and not self._candidate and not self._turn_dir and not self._uncertain
                and not self._assist and self._c6_since is None and not bend
                and recenter_geometry(l,r,angle,steer,v.curvature_inv_m,distance,
                                      v.heading_error_rad,self._normal(l,r),v.confidence)):
            self._pace_mode = "TARGET_RECENTER"
            return pwm(corner_flow_limit(min(l,r),min(t.exit_pct,t.curve_pct),
                                         self.p.corner.side_near_m))
        # Moderate cruise instead of oscillating all the way to the
        # minimum duty on a well-observed, centred straight.
        if relaxed and min(l,r)>=.12 and line_error<=.05:
            self._pace_mode = "TARGET_CRUISE"
            return pwm(min(t.cruise_pct,t.approach_pct))
        # Uncertain geometry, missing data or a near wall remains slow.
        return min(baseline,pwm(t.fallback_pct),.30)


def prepare(base=BASE_FILE, pilot=PILOT_FILE, tuning=TUNE_FILE):
    data = M.load(base)
    data["target_pilot"] = {
        "kind": "post-repair-estimate-v1",
        "basis": "operator 1-second probes: 80%=0.945m, 100%=1.260m total; speed/coast not separately verified",
        "warning": "provisional upper design margins, not verified upper bounds; bounded practice only",
        "previous_speed_table": data["motor"].get("speed_table", []),
        "previous_stop_check": data["checks"].get("stop_distance_measured"),
    }
    # Keep the historical values outside the active curve. Never label
    # them post-repair measurements. The higher coast values are engineering margins.
    data["motor"]["speed_table"] = [
        {"duty_pct":80,"speed_mps":1.10,"coast_stop_m":.20,"runs":0,
         "source":"estimate: post-repair 80% probe; provisional, not measured speed/coast"},
        {"duty_pct":100,"speed_mps":1.45,"coast_stop_m":.25,"runs":0,
         "source":"estimate: post-repair 100% probe; provisional, not measured speed/coast"},
    ]
    data["checks"]["stop_distance_measured"] = False
    data.setdefault("sources",{})["motor.speed_table"] = "estimate: target pilot only, old gear-slip data archived"
    for path, value in ((Path(pilot),data),(Path(tuning),asdict(Tuning()))):
        if path.exists():
            print(f"Kept existing {path}")
        else:
            path.write_text(json.dumps(value,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
            print(f"Created {path}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="cmd",required=True)
    sub.add_parser("prepare")
    r = sub.add_parser("run")
    r.add_argument("--cap",type=int,choices=(80,100),default=80)
    r.add_argument("--seconds",type=float,default=8)
    r.add_argument("--dry",action="store_true")
    r.add_argument("--no-video",action="store_true")
    r.add_argument("--quick-check",action="store_true",
                   help="priority mode: 1.5 s motor-off dry check for repeat tuning; all gates retained")
    r.add_argument("--tune",type=Path,default=TUNE_FILE)
    r.add_argument("--measurements",type=Path,default=PILOT_FILE)
    args = p.parse_args(argv)
    if args.cmd=="prepare":
        prepare()
        return 0
    if not 0<args.seconds<=90:
        p.error("pilot run duration must be in (0,90] seconds")
    try:
        tuning=load_tuning(args.tune)
        data=M.load(args.measurements)
    except (OSError,ValueError,TypeError) as e:
        p.error(str(e))
    if data.get("target_pilot",{}).get("kind")!="post-repair-estimate-v1":
        p.error("run prepare first; this entry point is only for the separate pilot copy")
    if args.quick_check and not tuning.priority_control:
        p.error("--quick-check requires priority_control")
    if tuning.straight_pct>args.cap:
        p.error("straight_pct exceeds --cap")
    print("PILOT estimates, NOT verified speed/coast. Keep track clear; Ctrl+C ends the run.")
    print(json.dumps(asdict(tuning),indent=2))
    os.environ["ME203_TARGET_TUNE_FILE"]=str(args.tune.resolve())
    os.environ["ME203_SIDE_TURN"]="5"
    from racing.field.experiment import main as experiment
    cmd=["--resume","--profile",f"target-{args.cap}","--measurements",str(args.measurements),
         "--battery-v","11.9","--camera-control","--camera-fixed-pitch","--dry-seconds",
         "1.5" if args.quick_check else "3",
         "--max-run-s",str(args.seconds),"--video-every","2"]
    if not args.no_video:cmd.append("--record-video")
    if args.dry:cmd.append("--dry")
    return experiment(cmd)


if __name__=="__main__":
    raise SystemExit(main())
