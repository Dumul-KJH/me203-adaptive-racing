"""Lightweight 2D simulator for the fusion controller (PC only, no hardware).

What is simulated:
    * A closed corridor track built from straights and arcs. The width can be
      constant or vary smoothly between two values along the track.
    * Kinematic bicycle model (rear axle reference) with a first-order speed
      lag, a motor dead band and a steering rate limit.
    * Ultrasonic sensors fired one after another, modelled as a few rays in a
      cone. A ray hitting a wall at a grazing angle returns no echo, and no
      echo within range gives a TIMEOUT sample.
    * Camera, two modes:
      - "ideal": the track centreline ahead (inside a field of view and
        distance window) with noise, latency and optional dropouts.
      - "perception" (--perception): the wall-floor boundary a pinhole camera
        would see from the bouncing car (pitch / roll / height oscillation and
        mounting error) is rendered per image column with pixel noise, and
        racing/fusion/perception.py turns it into the TrackState.

What is NOT simulated:
    * Real images. Perception mode starts from an exact boundary plus noise;
      whether boundary.py can find that boundary in real track images (floor
      and wall colours, lighting, tape lines) is not tested here.
    * Bounce that depends on speed or the track surface (it is a fixed sinusoid).
    * Wheel slip, battery sag, sensor cross-talk and the real track layout.

Results from this file are simulation results only. They are not evidence
that the real car will finish or avoid collisions.

Run:  python3 -m racing.fusion.sim --help
"""
import argparse
from dataclasses import dataclass, field, replace
import math
import random
from typing import List, Optional, Sequence, Tuple

from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState
from racing.fusion.camera_model import CameraPose, PinholeCamera
from racing.fusion.controller import FusionController
from racing.fusion.params import FusionParams, PerceptionParams


# =====================================================================
# Simulation assumptions (NOT measurements of the real car)
# =====================================================================

@dataclass
class SimParams:
    # ---- Vehicle ----
    # Measured: wheelbase 180 mm, body 250 x 150 mm.
    wheelbase_m: float = 0.18
    length_m: float = 0.25
    width_m: float = 0.15
    # Assumed: the 70 mm of overhang split evenly front and rear (not measured).
    rear_overhang_m: float = 0.035         # rear axle to rear of the body
    # Assumed wheel angle at the largest steering command (not measured).
    max_steering_rad: float = 0.45
    steering_rate_rad_s: float = 6.0       # physical servo speed
    max_speed_mps: float = 2.0             # speed at motor command 1.0
    speed_tau_s: float = 0.25              # first-order speed response
    motor_deadband: float = 0.12           # commands below this do not move the car

    # ---- Ultrasonic sensors (x is forward of the rear axle) ----
    # Measured: side sensors 30 mm behind the body front, front sensor 51 mm in
    # front of it. With the assumed overhang the body front is at x = 0.215 m.
    side_sensor_x_m: float = 0.185
    side_sensor_offset_m: float = 0.075    # measured: flush with the 150 mm body sides
    front_sensor_x_m: float = 0.266
    us_cycle_s: float = 0.06               # time to fire all three sensors once
    us_beam_half_rad: float = math.radians(15)
    us_rays: int = 3
    us_max_incidence_rad: float = math.radians(60)
    us_noise_m: float = 0.003
    us_max_range_m: float = 2.0
    us_min_range_m: float = 0.02

    # ---- Camera ----
    camera_enabled: bool = True
    camera_period_s: float = 1 / 30
    camera_latency_s: float = 0.05
    camera_x_m: float = 0.215              # lens forward of the rear axle (assumed at the body front)
    camera_near_m: float = 0.06            # visible window measured from the lens
    camera_far_m: float = 0.60
    camera_hfov_rad: float = math.radians(62)
    camera_noise_m: float = 0.005
    camera_dropout: float = 0.0            # probability that a frame is invalid
    camera_confidence: float = 0.8
    camera_corner_curvature: float = 1.0   # 1/m, used for the reported corner distance
    # "ideal": hand the controller the true centreline plus noise.
    # "perception": render the wall-floor boundary seen by a pinhole camera on
    # a bouncing car and run racing/fusion/perception.py on it.
    camera_mode: str = "ideal"
    camera_columns_step_px: int = 6        # one boundary sample every N image columns
    camera_pixel_noise: float = 0.5        # boundary noise in pixels
    camera_render_range_m: float = 2.0     # walls farther than this are not seen (open floor)
    # Mounting error of the camera at rest (true value minus PerceptionParams value).
    camera_pitch_error_rad: float = 0.0
    camera_roll_error_rad: float = 0.0
    camera_height_error_m: float = 0.0
    # Suspension bounce (sinusoids; assumed, not measured).
    bounce_pitch_rad: float = 0.0
    bounce_roll_rad: float = 0.0
    bounce_height_m: float = 0.0
    bounce_freq_hz: float = 3.0

    # ---- Loop timing ----
    control_period_s: float = 1 / 30
    physics_dt_s: float = 0.01
    seed: int = 0
    side_sensor_yaw_rad: float = math.pi / 2
    initial_lateral_m: float = 0.0
    initial_yaw_rad: float = 0.0
    min_moving_pwm: float = 0.0


def params_for_sim(sim: SimParams, base: Optional[FusionParams] = None) -> FusionParams:
    """Fill the controller's [MEASURE] values with the simulated car's values."""
    params = base or FusionParams()
    params.vehicle = replace(params.vehicle, wheelbase_m=sim.wheelbase_m,
                             max_steering_rad=sim.max_steering_rad)
    params.ultrasonic = replace(params.ultrasonic, side_sensor_offset_m=sim.side_sensor_offset_m,
                                max_range_m=min(params.ultrasonic.max_range_m, sim.us_max_range_m))
    return params


# =====================================================================
# Track
# =====================================================================

@dataclass(frozen=True)
class Straight:
    length_m: float


@dataclass(frozen=True)
class Arc:
    radius_m: float
    angle_rad: float                       # positive turns left


def example_segments() -> List[object]:
    """Example layout with left corners and a left-right chicane on each long side.

    This is NOT the real track. Replace it once the real layout is measured.
    """
    chicane = [Arc(0.8, math.radians(30)), Arc(0.8, math.radians(-30))]
    long_side = [Straight(1.0), *chicane, Straight(1.0)]
    corner = Arc(0.6, math.radians(90))
    return [*long_side, corner, Straight(1.2), corner,
            *long_side, corner, Straight(1.2), corner]


class Track:
    def __init__(self, segments: Sequence[object], width_m: float, step_m: float = 0.01,
                 width_max_m: Optional[float] = None, width_cycles: int = 3):
        """Constant width, or a smooth variation between width_m and width_max_m."""
        self.width_m = width_m
        widest = width_max_m if width_max_m is not None else width_m
        self.half = widest / 2
        xs, ys, hs, ks = [], [], [], []
        x = y = h = 0.0
        for seg in segments:
            if isinstance(seg, Straight):
                length, kappa = seg.length_m, 0.0
            elif isinstance(seg, Arc):
                if seg.radius_m <= self.half:
                    raise ValueError("arc radius must be larger than half the track width")
                length, kappa = seg.radius_m * abs(seg.angle_rad), math.copysign(1 / seg.radius_m, seg.angle_rad)
            else:
                raise TypeError(f"unknown segment {seg!r}")
            n = max(1, math.ceil(length / step_m))
            ds = length / n
            for _ in range(n):
                xs.append(x); ys.append(y); hs.append(h); ks.append(kappa)
                if kappa:
                    chord = 2 / abs(kappa) * math.sin(abs(kappa) * ds / 2)
                else:
                    chord = ds
                mid = h + kappa * ds / 2
                x += chord * math.cos(mid)
                y += chord * math.sin(mid)
                h += kappa * ds
        self.closure_error_m = math.hypot(x, y)
        self.closure_heading_rad = math.atan2(math.sin(h), math.cos(h))
        self.xs, self.ys, self.hs, self.ks = xs, ys, hs, ks
        self.n = len(xs)
        self.length_m = sum(
            math.hypot(xs[(i + 1) % self.n] - xs[i], ys[(i + 1) % self.n] - ys[i]) for i in range(self.n))
        self.step_m = self.length_m / self.n
        mid, amp = (width_m + widest) / 4, (widest - width_m) / 4
        self.halves = [mid - amp * math.cos(2 * math.pi * width_cycles * i / self.n) for i in range(self.n)]

        # Coarse wall polylines for ray casting.
        self.wall_stride = 3
        self.walls: List[Tuple[Tuple[float, float], ...]] = []
        for side in (+1, -1):
            pts = []
            for i in range(0, self.n, self.wall_stride):
                nx, ny = -math.sin(hs[i]), math.cos(hs[i])
                pts.append((xs[i] + side * self.halves[i] * nx, ys[i] + side * self.halves[i] * ny))
            self.walls.append(tuple(pts))

    def nearest(self, x: float, y: float, hint: int, window: int) -> int:
        best, best_d = hint, float("inf")
        for j in range(hint - window, hint + window + 1):
            i = j % self.n
            d = (self.xs[i] - x) ** 2 + (self.ys[i] - y) ** 2
            if d < best_d:
                best, best_d = i, d
        return best

    def nearest_global(self, x: float, y: float) -> int:
        return min(range(self.n), key=lambda i: (self.xs[i] - x) ** 2 + (self.ys[i] - y) ** 2)

    def lateral(self, x: float, y: float, i: int) -> float:
        """Signed offset of (x, y) from the centreline at sample i, left positive."""
        h = self.hs[i]
        return -(x - self.xs[i]) * math.sin(h) + (y - self.ys[i]) * math.cos(h)

    def raycast(self, ox: float, oy: float, angle: float, hint: int, max_range: float):
        """Return (distance, cos_incidence) of the first wall hit, or None."""
        dx, dy = math.cos(angle), math.sin(angle)
        coarse = hint // self.wall_stride
        count = len(self.walls[0])
        window = int((max_range + 0.5) / (self.step_m * self.wall_stride)) + 2
        best = None
        for wall in self.walls:
            for j in range(coarse - window, coarse + window):
                ax, ay = wall[j % count]
                bx, by = wall[(j + 1) % count]
                ex, ey = bx - ax, by - ay
                denom = dx * ey - dy * ex
                if abs(denom) < 1e-12:
                    continue
                wx, wy = ax - ox, ay - oy
                t = (wx * ey - wy * ex) / denom
                u = (wx * dy - wy * dx) / denom
                if t > 0 and 0 <= u <= 1 and (best is None or t < best[0]):
                    seg_len = math.hypot(ex, ey)
                    best = (t, abs(denom) / seg_len)
        if best is None or best[0] > max_range:
            return None
        return best


# =====================================================================
# Synthetic camera image (wall-floor boundary only)
# =====================================================================

def render_boundary(track: "Track", cam: PinholeCamera, pose: CameraPose, lens_x: float, lens_y: float,
                    yaw: float, idx: int, step_px: int, noise_px: float, max_range_m: float,
                    rng: random.Random) -> List[Tuple[float, Optional[float]]]:
    """Wall-floor boundary per image column, as the image part (boundary.py) would report it.

    Each image column is the image of a straight line on the floor. That floor
    line is ray cast against the walls; the first hit is projected back with
    the true (bounced) camera pose. No hit within range gives (u, None).
    (lens_x, lens_y) is the lens position in the world frame.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    columns: List[Tuple[float, Optional[float]]] = []
    for u in range(step_px // 2, cam.width, step_px):
        near = cam.ground_from_pixel(u, cam.height - 1, pose)
        far = cam.ground_from_pixel(u, cam.height - 40, pose)
        if near is None or far is None:
            columns.append((u, None))
            continue
        bearing = math.atan2(far[1] - near[1], far[0] - near[0])
        ox, oy = lens_x + near[0] * c - near[1] * s, lens_y + near[0] * s + near[1] * c
        hit = track.raycast(ox, oy, yaw + bearing, idx, max_range_m)
        if hit is None:
            columns.append((u, None))
            continue
        gx, gy = near[0] + hit[0] * math.cos(bearing), near[1] + hit[0] * math.sin(bearing)
        image = cam.project_ground(gx, gy, pose)
        if image is None:
            columns.append((u, None))
            continue
        v = image[1] + rng.gauss(0.0, noise_px)
        columns.append((u, max(0.0, min(cam.height - 1.0, v))))
    return columns


# =====================================================================
# Simulation
# =====================================================================

@dataclass
class SimResult:
    finished: bool
    laps_completed: int
    lap_times_s: List[float]
    total_time_s: float
    collisions: int
    min_clearance_m: float
    stop_reason: str
    mode_counts: dict = field(default_factory=dict)
    camera_stats: dict = field(default_factory=dict)


class Simulator:
    def __init__(self, sim: SimParams = None, params: FusionParams = None,
                 segments: Sequence[object] = None, track_width_m: Optional[float] = None,
                 track_width_max_m: Optional[float] = None, perception: Optional[PerceptionParams] = None):
        self.sim = sim or SimParams()
        self.params = params_for_sim(self.sim, params)
        width = track_width_m if track_width_m is not None else self.params.track.width_m
        self.track = Track(segments or example_segments(), width, width_max_m=track_width_max_m)
        self.rng = random.Random(self.sim.seed)
        self.controller = FusionController(self.params)
        self.perception = None
        if self.sim.camera_mode == "perception":
            from racing.fusion.perception import WallPerception
            pp = perception or PerceptionParams()
            if pp.lens_x_m is None:
                pp = replace(pp, lens_x_m=self.sim.camera_x_m)
            if pp.front_sensor_ahead_of_lens_m is None:
                pp = replace(pp, front_sensor_ahead_of_lens_m=self.sim.front_sensor_x_m - self.sim.camera_x_m)
            self.perception_params = pp
            self.cam = PinholeCamera(pp.image_width_px, pp.image_height_px, pp.vfov_rad)
            self.perception = WallPerception(pp, self.params, seed=self.sim.seed)
        elif self.sim.camera_mode != "ideal":
            raise ValueError(f"unknown camera mode {self.sim.camera_mode!r}")
        self.camera_stats = {"frames": 0, "valid": 0, "straight": 0, "bend": 0, "opening": 0,
                             "pitch_err_sum": 0.0, "pitch_err_max": 0.0, "pitch_n": 0,
                             "lateral_err_sum": 0.0, "lateral_err_max": 0.0, "lateral_n": 0,
                             "heading_err_sum": 0.0}

    # ---- Sensors -------------------------------------------------------
    def _ultrasonic(self, x, y, yaw, idx, which: int, now: float) -> RangeSample:
        s = self.sim
        sx, sy, sa = [(s.side_sensor_x_m, s.side_sensor_offset_m, s.side_sensor_yaw_rad),
                      (s.front_sensor_x_m, 0.0, 0.0),
                      (s.side_sensor_x_m, -s.side_sensor_offset_m, -s.side_sensor_yaw_rad)][which]
        c, si = math.cos(yaw), math.sin(yaw)
        ox, oy = x + sx * c - sy * si, y + sx * si + sy * c
        best = None
        rays = max(1, s.us_rays)
        for k in range(rays):
            offset = 0.0 if rays == 1 else -s.us_beam_half_rad + 2 * s.us_beam_half_rad * k / (rays - 1)
            hit = self.track.raycast(ox, oy, yaw + sa + offset, idx, s.us_max_range_m)
            if hit is None or hit[1] < math.cos(s.us_max_incidence_rad):
                continue
            if best is None or hit[0] < best:
                best = hit[0]
        if best is None:
            return RangeSample(now, RangeStatus.TIMEOUT)
        best += self.rng.gauss(0.0, s.us_noise_m)
        if best < s.us_min_range_m:
            return RangeSample(now, RangeStatus.INVALID)
        return RangeSample(now, RangeStatus.OK, best)

    def true_pose(self, t: float) -> CameraPose:
        """Camera pose of the simulated car at time t (mounting error + bounce)."""
        s, pp = self.sim, self.perception_params
        w = 2 * math.pi * s.bounce_freq_hz * t
        return CameraPose(pp.tilt_rad + s.camera_pitch_error_rad + s.bounce_pitch_rad * math.sin(w),
                          s.camera_roll_error_rad + s.bounce_roll_rad * math.sin(0.77 * w + 1.0),
                          pp.height_m + s.camera_height_error_m + s.bounce_height_m * math.sin(1.13 * w + 2.0))

    def _perceived_camera(self, x, y, yaw, idx, now: float, sensors: SensorData) -> TrackState:
        s, tr, st = self.sim, self.track, self.camera_stats
        pose = self.true_pose(now)
        c, si = math.cos(yaw), math.sin(yaw)
        lx, ly = self.perception_params.lens_x_m, self.perception_params.lens_y_m
        columns = render_boundary(tr, self.cam, pose, x + lx * c - ly * si, y + lx * si + ly * c, yaw, idx,
                                  s.camera_columns_step_px, s.camera_pixel_noise, s.camera_render_range_m,
                                  self.rng)
        state = self.perception.update(columns, now, sensors)
        dbg = self.perception.debug
        st["frames"] += 1
        st["valid"] += state.valid
        st["straight"] += dbg.mode == "STRAIGHT"
        st["bend"] += dbg.mode == "BEND"
        st["opening"] += dbg.mode == "OPENING"
        if dbg.pitch_measured:
            err = abs(dbg.pitch_rad - pose.pitch_rad)
            st["pitch_err_sum"] += err
            st["pitch_err_max"] = max(st["pitch_err_max"], err)
            st["pitch_n"] += 1
        if dbg.mode == "STRAIGHT":
            err = abs(state.lateral_error_m + tr.lateral(x, y, idx))
            st["lateral_err_sum"] += err
            st["lateral_err_max"] = max(st["lateral_err_max"], err)
            st["lateral_n"] += 1
            true_heading = tr.hs[idx] - yaw
            st["heading_err_sum"] += abs(math.atan2(math.sin(state.heading_error_rad - true_heading),
                                                    math.cos(state.heading_error_rad - true_heading)))
        return state

    def _camera(self, x, y, yaw, idx, now: float, sensors: Optional[SensorData] = None) -> TrackState:
        s, tr = self.sim, self.track
        if not s.camera_enabled or self.rng.random() < s.camera_dropout:
            return TrackState(now)
        if self.perception is not None:
            return self._perceived_camera(x, y, yaw, idx, now, sensors)
        c, si = math.cos(yaw), math.sin(yaw)
        span = int((s.camera_x_m + s.camera_far_m + 0.3) / tr.step_m)
        stride = 3
        points, corner_distance, curvature = [], None, 0.0
        for k in range(0, span, stride):
            i = (idx + k) % tr.n
            dx, dy = tr.xs[i] - x, tr.ys[i] - y
            xv, yv = dx * c + dy * si, -dx * si + dy * c
            x_lens = xv - s.camera_x_m
            if not (s.camera_near_m <= x_lens <= s.camera_far_m):
                continue
            if abs(math.atan2(yv, x_lens)) > s.camera_hfov_rad / 2:
                continue
            points.append((xv + self.rng.gauss(0.0, s.camera_noise_m),
                           yv + self.rng.gauss(0.0, s.camera_noise_m)))
            if abs(tr.ks[i]) > abs(curvature):
                curvature = tr.ks[i]
            if corner_distance is None and abs(tr.ks[i]) >= s.camera_corner_curvature:
                corner_distance = k * tr.step_m
        if len(points) < 3:
            return TrackState(now)
        if abs(tr.ks[idx]) >= s.camera_corner_curvature:
            corner_distance = 0.0
        first = (idx + 1) % tr.n
        heading = math.atan2(math.sin(tr.hs[first] - yaw), math.cos(tr.hs[first] - yaw))
        lateral = -tr.lateral(x, y, idx)
        return TrackState(now, True, centerline=tuple(points), lateral_error_m=lateral,
                          heading_error_rad=heading, curvature_inv_m=curvature,
                          corner_distance_m=corner_distance, confidence=s.camera_confidence)

    def _clearance(self, x, y, yaw, idx) -> float:
        s, tr = self.sim, self.track
        c, si = math.cos(yaw), math.sin(yaw)
        front, back, half_w = s.length_m - s.rear_overhang_m, -s.rear_overhang_m, s.width_m / 2
        worst = float("inf")
        for px, py in ((front, half_w), (front, -half_w), (back, half_w), (back, -half_w),
                       (front / 2, half_w), (front / 2, -half_w)):
            wx, wy = x + px * c - py * si, y + px * si + py * c
            j = tr.nearest(wx, wy, idx, int(0.4 / tr.step_m))
            worst = min(worst, tr.halves[j] - abs(tr.lateral(wx, wy, j)))
        return worst

    # ---- Main loop -----------------------------------------------------
    def run(self, laps: int = 3, max_time_s: float = 120.0, stop_on_collision: bool = True, trace=None) -> SimResult:
        s, tr = self.sim, self.track
        x, y, yaw = tr.xs[0], tr.ys[0], tr.hs[0]
        x -= math.sin(yaw) * s.initial_lateral_m
        y += math.cos(yaw) * s.initial_lateral_m
        yaw += s.initial_yaw_rad
        v = delta = 0.0
        idx = 0
        progress = 0
        t = 0.0
        next_control = next_camera = 0.0
        next_us = [0.0, s.us_cycle_s / 3, 2 * s.us_cycle_s / 3]
        never = TrackState(-1.0)
        samples = [RangeSample(-1.0, RangeStatus.MISSING) for _ in range(3)]
        pending: List[Tuple[float, TrackState]] = []
        track_state = never
        command_pwm = command_steer = 0.0
        collisions, in_collision = 0, False
        min_clear = (self._clearance(x, y, yaw, idx)
                     if s.initial_lateral_m or s.initial_yaw_rad else float("inf"))
        if trace is not None:
            trace(0.0, x, y, yaw, 0.0, 0.0, 0.0, "INIT", 0.0)
        if min_clear < 0 and stop_on_collision:
            return SimResult(False, 0, [], 0.0, 1, min_clear, "collision")
        lap_times: List[float] = []
        last_lap_t = 0.0
        still_since = None
        modes: dict = {}
        reason = "timeout"

        while t < max_time_s:
            idx = tr.nearest(x, y, idx, 30)
            for k in range(3):
                if t >= next_us[k]:
                    samples[k] = self._ultrasonic(x, y, yaw, idx, k, t)
                    next_us[k] += s.us_cycle_s
            if t >= next_camera:
                pending.append((t + s.camera_latency_s, self._camera(x, y, yaw, idx, t, SensorData(*samples))))
                next_camera += s.camera_period_s
            while pending and pending[0][0] <= t:
                track_state = pending.pop(0)[1]
            if t >= next_control:
                cmd = self.controller.step(SensorData(*samples), track_state, t)
                command_pwm, command_steer = cmd.motor_pwm, cmd.steering_rad
                mode = self.controller.debug.mode
                modes[mode] = modes.get(mode, 0) + 1
                next_control += s.control_period_s

            dt = s.physics_dt_s
            applied_pwm = max(command_pwm, s.min_moving_pwm) if command_pwm > 0 else 0.0
            target_v = s.max_speed_mps * applied_pwm if applied_pwm >= s.motor_deadband else 0.0
            v += (target_v - v) * min(1.0, dt / s.speed_tau_s)
            target_delta = max(-s.max_steering_rad, min(s.max_steering_rad, command_steer))
            step = s.steering_rate_rad_s * dt
            delta += max(-step, min(step, target_delta - delta))
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += v / s.wheelbase_m * math.tan(delta) * dt
            t += dt

            if trace is not None:
                trace(t, x, y, yaw, v, applied_pwm, delta, self.controller.debug.mode, command_steer)

            new_idx = tr.nearest(x, y, idx, 30)
            move = new_idx - idx
            if move > tr.n // 2:
                move -= tr.n
            elif move < -tr.n // 2:
                move += tr.n
            progress += move
            idx = new_idx
            if progress >= (len(lap_times) + 1) * tr.n:
                lap_times.append(t - last_lap_t)
                last_lap_t = t
                if len(lap_times) >= laps:
                    reason = "finished"
                    break

            clear = self._clearance(x, y, yaw, idx)
            min_clear = min(min_clear, clear)
            if clear < 0 and not in_collision:
                collisions += 1
                if stop_on_collision:
                    reason = "collision"
                    break
            in_collision = clear < 0

            if v < 0.02:
                still_since = t if still_since is None else still_since
                if t - still_since > 3.0:
                    reason = f"stalled ({self.controller.debug.mode})"
                    break
            else:
                still_since = None

        return SimResult(reason == "finished", len(lap_times), lap_times, t,
                         collisions, min_clear, reason, modes, self._camera_summary())

    def _camera_summary(self) -> dict:
        st = self.camera_stats
        if not st["frames"]:
            return {}
        return {"frames": st["frames"], "valid": st["valid"], "straight": st["straight"],
                "bend": st["bend"], "opening": st["opening"],
                "pitch_err_mean_deg": math.degrees(st["pitch_err_sum"] / st["pitch_n"]) if st["pitch_n"] else None,
                "pitch_err_max_deg": math.degrees(st["pitch_err_max"]) if st["pitch_n"] else None,
                "lateral_err_mean_m": st["lateral_err_sum"] / st["lateral_n"] if st["lateral_n"] else None,
                "lateral_err_max_m": st["lateral_err_max"] if st["lateral_n"] else None,
                "heading_err_mean_deg": math.degrees(st["heading_err_sum"] / st["lateral_n"]) if st["lateral_n"] else None}


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="Simulate the fusion controller on an example track.")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--max-time", type=float, default=120.0, help="simulation time limit in seconds")
    ap.add_argument("--track-width", type=float, default=None, help="corridor width in metres")
    ap.add_argument("--track-width-max", type=float, default=None,
                    help="if set, the width varies smoothly between --track-width and this value")
    ap.add_argument("--camera-dropout", type=float, default=0.0, help="probability of an invalid camera frame")
    ap.add_argument("--no-camera", action="store_true", help="ultrasonic-only run")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--perception", action="store_true",
                    help="render the wall-floor boundary and run perception.py instead of the ideal camera")
    ap.add_argument("--no-shake-compensation", action="store_true",
                    help="perception without pitch / roll / height estimation (for comparison)")
    ap.add_argument("--bounce-pitch-deg", type=float, default=0.0, help="pitch bounce amplitude")
    ap.add_argument("--bounce-roll-deg", type=float, default=0.0, help="roll bounce amplitude")
    ap.add_argument("--bounce-height-mm", type=float, default=0.0, help="lens height bounce amplitude")
    ap.add_argument("--bounce-freq", type=float, default=3.0, help="bounce frequency in Hz")
    ap.add_argument("--pitch-error-deg", type=float, default=0.0, help="camera pitch mounting error")
    ap.add_argument("--roll-error-deg", type=float, default=0.0, help="camera roll mounting error")
    ap.add_argument("--height-error-mm", type=float, default=0.0, help="lens height mounting error")
    ap.add_argument("--pixel-noise", type=float, default=0.5, help="boundary noise in pixels")
    args = ap.parse_args(argv)
    sim = SimParams(camera_enabled=not args.no_camera, camera_dropout=args.camera_dropout, seed=args.seed,
                    camera_mode="perception" if args.perception else "ideal",
                    camera_pixel_noise=args.pixel_noise,
                    camera_pitch_error_rad=math.radians(args.pitch_error_deg),
                    camera_roll_error_rad=math.radians(args.roll_error_deg),
                    camera_height_error_m=args.height_error_mm / 1000,
                    bounce_pitch_rad=math.radians(args.bounce_pitch_deg),
                    bounce_roll_rad=math.radians(args.bounce_roll_deg),
                    bounce_height_m=args.bounce_height_mm / 1000, bounce_freq_hz=args.bounce_freq)
    compensate = not args.no_shake_compensation
    perception = PerceptionParams(estimate_pitch=compensate, estimate_roll_height=compensate)
    result = Simulator(sim, track_width_m=args.track_width, track_width_max_m=args.track_width_max,
                       perception=perception).run(laps=args.laps, max_time_s=args.max_time)
    print("SIMULATION ONLY - not a real vehicle result")
    print(f"result:      {result.stop_reason}")
    print(f"laps:        {result.laps_completed}/{args.laps}")
    print(f"lap times:   {', '.join(f'{lap:.2f} s' for lap in result.lap_times_s) or '-'}")
    print(f"total time:  {result.total_time_s:.2f} s")
    print(f"collisions:  {result.collisions}")
    print(f"min wall clearance: {result.min_clearance_m * 100:.1f} cm")
    print("controller modes (control steps):")
    for mode, count in sorted(result.mode_counts.items(), key=lambda item: -item[1]):
        print(f"  {mode:20s} {count}")
    if result.camera_stats:
        print("camera perception:")
        for key, value in result.camera_stats.items():
            if isinstance(value, float):
                value = f"{value:.4f}"
            print(f"  {key:20s} {value}")


if __name__ == "__main__":
    main()
