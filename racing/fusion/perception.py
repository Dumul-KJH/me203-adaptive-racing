"""Racing camera perception: wall-floor boundary -> TrackState, with shake compensation.

Input per frame: wall-floor boundary points from the image, one per sampled
column, as (u, v) or (u, None) when no wall was found in that column (open
floor up to the horizon). See boundary.py for the image part.

Shake (suspension) compensation:
    * Pitch: on straights the left and right wall-floor boundaries are two
      image lines that meet at the corridor vanishing point. The height of
      that point gives the camera pitch of THIS frame, so bounces are measured
      instead of assumed. When the lines are not visible (corners) the last
      estimate is kept and slowly returns to the resting tilt.
    * Roll and height: the side ultrasonics measure the real distance to each
      wall. The roll and lens height are chosen so that the camera's wall
      positions agree with them. This needs no exact track width (0.45 m is
      not used). Without valid ultrasonic data the last values are kept.

Track estimate:
    * STRAIGHT: both side walls fit lines and no wall is close ahead. The
      centreline is midway between the two walls on the floor.
    * CORNER: a wall is close ahead or one side is open. The car aims at the
      middle of the widest open direction; the path is the arc to that point.

All values in the returned TrackState use the rear-axle frame of
racing/interfaces.py (x forward, y left).
"""
from dataclasses import dataclass, field
import math
import random
from typing import List, Optional, Sequence, Tuple

from racing.interfaces import SensorData, TrackState
from racing.fusion.camera_model import CameraPose, PinholeCamera
from racing.fusion.params import FusionParams, PerceptionParams

Column = Tuple[float, Optional[float]]
Line = Tuple[float, float]          # y = a + b * x in unrolled normalised image coordinates


@dataclass
class PerceptionDebug:
    mode: str = "NONE"
    pitch_rad: float = 0.0
    roll_rad: float = 0.0
    height_m: float = 0.0
    pitch_measured: bool = False
    pitch_source: str = "REST"             # VANISHING_POINT, FRONT_WALL, HOLD or REST
    calibrated: bool = False
    vanishing_point: Optional[Tuple[float, float]] = None
    left_line: Optional[Line] = None
    right_line: Optional[Line] = None
    camera_width_m: Optional[float] = None
    front_range_m: Optional[float] = None
    target_bearing_rad: Optional[float] = None
    points: int = 0
    open_columns: int = 0


def _fit_line(points: Sequence[Tuple[float, float]]) -> Optional[Line]:
    n = len(points)
    if n < 2:
        return None
    mx = sum(p[0] for p in points) / n
    my = sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points)
    if sxx < 1e-12:
        return None
    b = sum((p[0] - mx) * (p[1] - my) for p in points) / sxx
    return my - b * mx, b


class WallPerception:
    def __init__(self, params: PerceptionParams, fusion: FusionParams, seed: int = 0):
        issues = params.problems()
        if issues:
            raise ValueError("Perception parameters are not ready:\n  - " + "\n  - ".join(issues))
        self.p = params
        self.fusion = fusion
        self.cam = PinholeCamera(params.image_width_px, params.image_height_px, params.vfov_rad)
        self.rng = random.Random(seed)
        self.debug = PerceptionDebug()
        self.reset()

    def reset(self) -> None:
        self.pitch = self.p.tilt_rad
        self.roll = 0.0
        self.height = self.p.height_m
        self.split_x = 0.0
        self.width = self.fusion.track.width_m
        self.debug = PerceptionDebug(pitch_rad=self.pitch, height_m=self.height)

    # ------------------------------------------------------------------
    # Image-space wall lines
    # ------------------------------------------------------------------
    def _ransac(self, pts: List[Tuple[float, float]], sign: int) -> Tuple[Optional[Line], list]:
        """Robust line fit. sign = -1 for the left wall (dy/dx < 0), +1 for the right."""
        p = self.p
        if len(pts) < p.min_line_points:
            return None, []
        tol = p.line_tolerance_px / self.cam.f
        min_slope = p.min_side_slope
        best: List[int] = []
        for _ in range(p.ransac_iterations):
            i, j = self.rng.sample(range(len(pts)), 2)
            (x1, y1), (x2, y2) = pts[i], pts[j]
            if abs(x2 - x1) < 1e-9:
                continue
            b = (y2 - y1) / (x2 - x1)
            if sign * b < min_slope:
                continue
            a = y1 - b * x1
            inliers = [k for k, (x, y) in enumerate(pts) if abs(y - (a + b * x)) <= tol]
            if len(inliers) > len(best):
                best = inliers
        if len(best) < p.min_line_points:
            return None, []
        line = _fit_line([pts[k] for k in best])
        if line is None or sign * line[1] < min_slope:
            return None, []
        a, b = line
        best = [k for k, (x, y) in enumerate(pts) if abs(y - (a + b * x)) <= tol]
        if len(best) < p.min_line_points:
            return None, []
        return line, best

    def _wall_lines(self, pixels: List[Tuple[float, float]], roll: float):
        """Fit left and right wall lines in unrolled normalised coordinates.

        First only points nearer than line_fit_range_m (with the current pose)
        are used: the walls must be straight where the lines are fitted, and a
        bend farther ahead would bias the vanishing point and so the pitch.
        If that fails (for example a wrong pitch estimate makes every point
        look far away), all points are tried; the straightness test still applies.
        """
        pose = CameraPose(self.pitch, self.roll, self.height)
        unrolled = [self.cam.unroll(u, v, roll) for u, v in pixels]
        near = []
        for u, v in pixels:
            g = self.cam.ground_from_pixel(u, v, pose)
            near.append(g is not None and math.hypot(*g) <= self.p.line_fit_range_m)
        result = None
        for use in (near, [True] * len(pixels)):
            result = self._fit_sides(unrolled, use)
            if result[4]:
                break
        return result

    def _fit_sides(self, unrolled, use):
        left = [(k, q) for k, q in enumerate(unrolled) if use[k] and q[0] < self.split_x]
        right = [(k, q) for k, q in enumerate(unrolled) if use[k] and q[0] > self.split_x]
        left_line, li = self._ransac([q for _, q in left], -1)
        right_line, ri = self._ransac([q for _, q in right], +1)
        left_idx = [left[k][0] for k in li]
        right_idx = [right[k][0] for k in ri]
        # A curved wall (bend, chicane) leaves many points off its line.
        frac = self.p.straight_inlier_frac
        straight = (left_line is not None and right_line is not None
                    and len(li) >= frac * len(left) and len(ri) >= frac * len(right))
        return left_line, right_line, left_idx, right_idx, straight

    def _vanishing_point(self, left: Line, right: Line) -> Optional[Tuple[float, float]]:
        (a1, b1), (a2, b2) = left, right
        if abs(b1 - b2) < 1e-9:
            return None
        x = (a2 - a1) / (b1 - b2)
        y = a1 + b1 * x
        pitch = math.atan(-y)
        if abs(pitch - self.p.tilt_rad) > self.p.max_pitch_change_rad or abs(x) > 0.6:
            return None
        return x, y

    # ------------------------------------------------------------------
    # Image wall line -> floor line
    # ------------------------------------------------------------------
    def _floor_line(self, line: Line, y_span: Tuple[float, float], pitch: float,
                    height: float) -> Optional[Line]:
        """Floor line Y = c + m * X (lens frame) of an unrolled image wall line.

        The line is evaluated at the nearest and farthest image rows of its
        points, so the result uses the robust image fit, not single far points.
        """
        a, b = line
        horizon = -math.tan(pitch)
        y_near, y_far = y_span
        y_far = max(y_far, horizon + self.p.horizon_margin)
        if y_near <= y_far + 1e-4:
            return None
        ground = []
        for y in (y_near, y_far):
            g = self.cam.ground_from_unrolled((y - a) / b, y, pitch, height)
            if g is None:
                return None
            ground.append(g)
        (x1, y1), (x2, y2) = ground
        if x2 - x1 < 1e-6:
            return None
        m = (y2 - y1) / (x2 - x1)
        return y1 - m * x1, m

    def _walls(self, unrolled_left, unrolled_right, pitch: Optional[float], height: float):
        """Fit both image lines and convert them to floor lines.

        pitch=None uses the pitch of the vanishing point of the two lines.
        Returns (left floor line, right floor line, vanishing point) or None.
        """
        left, right = _fit_line(unrolled_left), _fit_line(unrolled_right)
        if left is None or right is None:
            return None
        vp = self._vanishing_point(left, right)
        if vp is None:
            return None
        if pitch is None:
            pitch = math.atan(-vp[1])
        floor = []
        for line, pts in ((left, unrolled_left), (right, unrolled_right)):
            ys = [q[1] for q in pts]
            g = self._floor_line(line, (max(ys), min(ys)), pitch, height)
            if g is None:
                return None
            floor.append(g)
        return floor[0], floor[1], vp

    # ------------------------------------------------------------------
    # Pitch from the front ultrasonic (no vanishing point visible)
    # ------------------------------------------------------------------
    def _front_wall_pitch(self, pixels, sensors: Optional[SensorData], now_s: float) -> Optional[float]:
        """Pitch that puts the nearest wall point straight ahead at the ultrasonic distance.

        The bearing of a boundary point hardly depends on the pitch, so the
        points straight ahead are found with the current estimate. The pitch
        is then solved (bisection) so that the nearest of them lies at the
        distance measured by the front ultrasonic.
        """
        p = self.p
        if (not p.estimate_pitch_from_front or p.front_sensor_ahead_of_lens_m is None
                or sensors is None or not sensors.front.fresh(now_s, p.front_pitch_max_age_s)):
            return None
        target = sensors.front.distance_m + p.front_sensor_ahead_of_lens_m
        if not 0 < target <= p.front_pitch_max_range_m:
            return None
        pose = CameraPose(self.pitch, self.roll, self.height)
        nearest, nearest_range = None, None
        for u, v in pixels:
            g = self.cam.ground_from_pixel(u, v, pose)
            if g is None or abs(math.atan2(g[1], g[0])) > p.front_cone_rad:
                continue
            r = math.hypot(*g)
            if nearest_range is None or r < nearest_range:
                nearest, nearest_range = (u, v), r
        if nearest is None:
            return None

        def distance(pitch):
            g = self.cam.ground_from_pixel(*nearest, CameraPose(pitch, self.roll, self.height))
            return float("inf") if g is None else math.hypot(*g)

        low = p.tilt_rad - p.max_pitch_change_rad      # looks higher: farther
        high = p.tilt_rad + p.max_pitch_change_rad     # looks lower: nearer
        if not distance(high) <= target <= distance(low):
            return None
        for _ in range(p.calib_iterations + 4):
            mid = (low + high) / 2
            if distance(mid) > target:
                low = mid
            else:
                high = mid
        return (low + high) / 2

    # ------------------------------------------------------------------
    # Roll and height from the side ultrasonics
    # ------------------------------------------------------------------
    def _ultrasonic_walls(self, sensors: Optional[SensorData], now_s: float):
        """Wall offsets left (+) and right (-) of the lens from the side ultrasonics."""
        if sensors is None:
            return None
        u = self.fusion.ultrasonic
        if not (sensors.left.fresh(now_s, u.max_age_s) and sensors.right.fresh(now_s, u.max_age_s)):
            return None
        left, right = sensors.left.distance_m, sensors.right.distance_m
        if not self.fusion.track.plausible(left + right + 2 * u.side_sensor_offset_m, tolerance_m=0.03):
            return None
        y_left = left + u.side_sensor_offset_m - self.p.lens_y_m
        y_right = -(right + u.side_sensor_offset_m) - self.p.lens_y_m
        return y_left, y_right

    def _calibrate(self, pixels, left_idx, right_idx, walls_us) -> bool:
        """Find the roll and height that make the camera walls match the ultrasonic walls.

        For a roll, the wall lines give the wall offsets per metre of lens
        height (c_left, c_right). The height follows from the wall distance
        (y_left - y_right) / (c_left - c_right); the roll is chosen so that the
        middle of the two walls also matches. Bisection on the roll.
        """
        y_left, y_right = walls_us

        def evaluate(roll):
            lefts = [self.cam.unroll(*pixels[k], roll) for k in left_idx]
            rights = [self.cam.unroll(*pixels[k], roll) for k in right_idx]
            walls = self._walls(lefts, rights, None, 1.0)
            if walls is None:
                return None, None
            c_left, c_right = walls[0][0], walls[1][0]
            if c_left - c_right <= 1e-6:
                return None, None
            height = (y_left - y_right) / (c_left - c_right)
            return height * (c_left + c_right) / 2 - (y_left + y_right) / 2, height

        # Scan for a sign change (closest to the current roll), then bisect.
        n = self.p.calib_grid
        grid = [-self.p.max_roll_rad + 2 * self.p.max_roll_rad * k / (n - 1) for k in range(n)]
        values = [(roll, evaluate(roll)[0]) for roll in grid]
        brackets = [(a, ra, b) for (a, ra), (b, rb) in zip(values, values[1:])
                    if ra is not None and rb is not None and ra * rb <= 0]
        if not brackets:
            return False
        low, r_low, high = min(brackets, key=lambda br: abs((br[0] + br[2]) / 2 - self.roll))
        for _ in range(self.p.calib_iterations):
            mid = (low + high) / 2
            r_mid, _ = evaluate(mid)
            if r_mid is None:
                return False
            if r_mid * r_low <= 0:
                high = mid
            else:
                low, r_low = mid, r_mid
        roll = (low + high) / 2
        _, height = evaluate(roll)
        lo, hi = self.p.height_frac_range
        if height is None or not lo * self.p.height_m <= height <= hi * self.p.height_m:
            return False
        a = self.p.calib_alpha
        self.roll += a * (roll - self.roll)
        self.height += a * (height - self.height)
        return True

    # ------------------------------------------------------------------
    # Main update
    # ------------------------------------------------------------------
    def update(self, columns: Sequence[Column], captured_at_s: float,
               sensors: Optional[SensorData] = None) -> TrackState:
        """One camera frame -> TrackState (rear-axle frame). Also sets self.debug."""
        p, cam = self.p, self.cam
        dbg = PerceptionDebug()
        pixels = [(u, v) for u, v in columns if v is not None]
        dbg.points = len(pixels)

        # ---- 1. Wall lines and the vanishing point -> pitch ---------------
        left_line, right_line, left_idx, right_idx, straight = self._wall_lines(pixels, self.roll)
        vp = self._vanishing_point(left_line, right_line) if straight else None
        if not p.estimate_pitch:
            self.pitch = p.tilt_rad
        elif vp is not None:
            self.pitch += p.pitch_alpha * (math.atan(-vp[1]) - self.pitch)
            dbg.pitch_measured, dbg.pitch_source = True, "VANISHING_POINT"
        else:
            front_pitch = self._front_wall_pitch(pixels, sensors, captured_at_s)
            if front_pitch is not None:
                self.pitch += p.pitch_alpha * (front_pitch - self.pitch)
                dbg.pitch_measured, dbg.pitch_source = True, "FRONT_WALL"
            else:
                self.pitch += p.hold_decay * (p.tilt_rad - self.pitch)
                dbg.pitch_source = "HOLD"

        # ---- 2. Roll and height from the ultrasonic wall distances --------
        if not p.estimate_roll_height:
            self.roll, self.height = 0.0, p.height_m
        elif vp is not None:
            heading = math.atan(-vp[0] * math.cos(self.pitch))
            walls_us = self._ultrasonic_walls(sensors, captured_at_s)
            if walls_us is not None and abs(heading) <= p.calib_max_heading_rad:
                dbg.calibrated = self._calibrate(pixels, left_idx, right_idx, walls_us)
        else:
            self.roll += p.hold_decay * (0.0 - self.roll)
            self.height += p.hold_decay * (p.height_m - self.height)
        if vp is not None:
            self.split_x = max(-0.3, min(0.3, vp[0]))
        else:
            self.split_x *= 1 - p.hold_decay

        pose = CameraPose(self.pitch, self.roll, self.height)
        dbg.pitch_rad, dbg.roll_rad, dbg.height_m = self.pitch, self.roll, self.height
        dbg.vanishing_point, dbg.left_line, dbg.right_line = vp, left_line, right_line

        # ---- 3. Floor position of every column ----------------------------
        # Points on the fitted side walls are not a wall ahead, even when the
        # car is turned and a side wall enters the front cone.
        side_points = set(left_idx) | set(right_idx) if vp is not None else set()
        samples = []                        # (bearing from the lens, range or None if open)
        ground_points: List[Optional[Tuple[float, float]]] = []   # per column, lens frame
        front = []
        k = -1
        for u, v in columns:
            ground = None
            if v is not None:
                k += 1
                ground = cam.ground_from_pixel(u, v, pose)
            if ground is None:
                x, _ = cam.unroll(u, cam.cy, self.roll)
                samples.append((math.atan(-x * math.cos(self.pitch)), None))
                ground_points.append(None)
                continue
            rng = math.hypot(*ground)
            bearing = math.atan2(ground[1], ground[0])
            samples.append((bearing, None if rng >= p.open_range_m else rng))
            ground_points.append(ground if rng <= p.max_range_m else None)
            if abs(bearing) <= p.front_cone_rad and k not in side_points:
                front.append(rng)
        dbg.open_columns = sum(1 for s in samples if s[1] is None)
        front_range = min(front) if front else None
        dbg.front_range_m = front_range
        if dbg.points < p.min_line_points:
            dbg.mode = "NO_WALLS"
            self.debug = dbg
            return TrackState(captured_at_s)

        # ---- 4. Straight: centreline between the two walls ----------------
        lens_x, lens_y = p.lens_x_m, p.lens_y_m
        if vp is not None and (front_range is None or front_range >= p.corner_detect_m):
            lefts = [cam.unroll(*pixels[k], self.roll) for k in left_idx]
            rights = [cam.unroll(*pixels[k], self.roll) for k in right_idx]
            walls = self._walls(lefts, rights, self.pitch, self.height)
            if walls is not None:
                (cl, ml), (cr, mr), _ = walls
                dbg.camera_width_m = cl - cr
                if self.fusion.track.plausible(cl - cr, tolerance_m=p.width_tolerance_m):
                    self.width += p.width_alpha * (self._clamp_width(cl - cr) - self.width)
                    c, m = (cl + cr) / 2, (ml + mr) / 2

                    def at(c0, m0):
                        return lambda x: lens_y + c0 + m0 * (x - lens_x)
                    dbg.mode = "STRAIGHT"
                    self.debug = dbg
                    return TrackState(captured_at_s, True,
                                      left_boundary=self._path_points(at(cl, ml)),
                                      right_boundary=self._path_points(at(cr, mr)),
                                      centerline=self._path_points(at(c, m)),
                                      lateral_error_m=lens_y + c - m * lens_x,
                                      heading_error_rad=math.atan(m),
                                      curvature_inv_m=0.0, corner_distance_m=None,
                                      confidence=p.straight_confidence)

        # ---- 5. Bend / corner: centreline half a width from the walls ------
        half = self.width / 2
        corner_distance = max(0.0, front_range - half) if front_range is not None else None
        path = self._offset_centreline(ground_points, half)
        if len(path) >= p.min_path_points:
            target = min(path, key=lambda q: abs(math.hypot(*q) - p.corner_target_m))
            kappa = 2 * target[1] / (target[0] ** 2 + target[1] ** 2)
            dbg.mode = "BEND"
            dbg.target_bearing_rad = math.atan2(target[1], target[0])
            self.debug = dbg
            return TrackState(captured_at_s, True, centerline=path, curvature_inv_m=kappa,
                              corner_distance_m=corner_distance, confidence=p.corner_confidence)

        # ---- 6. Last resort: aim at the widest open direction --------------
        bearing = self._open_bearing(samples)
        dbg.target_bearing_rad = bearing
        tx = lens_x + p.corner_target_m * math.cos(bearing)
        ty = lens_y + p.corner_target_m * math.sin(bearing)
        kappa = 2 * ty / (tx * tx + ty * ty)
        dbg.mode = "OPENING"
        self.debug = dbg
        return TrackState(captured_at_s, True, centerline=self._arc_points(kappa),
                          curvature_inv_m=kappa, corner_distance_m=corner_distance,
                          confidence=p.opening_confidence)

    def _clamp_width(self, width: float) -> float:
        track = self.fusion.track
        return max(track.width_min_m, min(track.width_max_m, width))

    def _offset_centreline(self, ground_points, half: float) -> Tuple[Tuple[float, float], ...]:
        """Centreline from the visible walls (rear-axle frame), sorted by distance.

        Every wall point is moved half a track width along its inward normal
        (towards the camera side). Moved points that end up closer than that
        to another wall point are dropped (inner corners, wrong normals). The
        rest are averaged in distance bins. Works with only one wall in view,
        which is common in corners with the narrow, low camera.
        """
        p = self.p
        chunks, chunk = [], []
        for g in ground_points:
            if g is not None and chunk and math.dist(g, chunk[-1]) > p.chunk_gap_m:
                chunks.append(chunk)
                chunk = []
            if g is None:
                if chunk:
                    chunks.append(chunk)
                chunk = []
            else:
                chunk.append(g)
        if chunk:
            chunks.append(chunk)

        walls = [g for g in ground_points if g is not None]
        min_clear = half - p.offset_clearance_tol_m
        candidates = []
        w = p.normal_window
        for chunk in chunks:
            if len(chunk) < 3:
                continue
            for j, (px, py) in enumerate(chunk):
                (ax, ay), (bx, by) = chunk[max(0, j - w)], chunk[min(len(chunk) - 1, j + w)]
                tx, ty = bx - ax, by - ay
                norm = math.hypot(tx, ty)
                if norm < 1e-6:
                    continue
                nx, ny = -ty / norm, tx / norm
                if nx * -px + ny * -py < 0:
                    nx, ny = -nx, -ny
                cx, cy = px + half * nx, py + half * ny
                if cx <= 0:
                    continue
                if all((cx - qx) ** 2 + (cy - qy) ** 2 >= min_clear ** 2 for qx, qy in walls):
                    candidates.append((cx + p.lens_x_m, cy + p.lens_y_m))

        bins = {}
        for x, y in candidates:
            r = math.hypot(x, y)
            if p.path_start_m <= r <= p.path_end_m:
                bins.setdefault(int((r - p.path_start_m) / p.path_step_m), []).append((x, y))
        path = []
        for key in sorted(bins):
            pts = bins[key]
            path.append((sum(q[0] for q in pts) / len(pts), sum(q[1] for q in pts) / len(pts)))
        return tuple(path)

    def _open_bearing(self, samples) -> float:
        """Middle bearing of the widest run of open columns (closest to ahead on ties)."""
        runs, current = [], []
        for bearing, rng in samples:
            if rng is None:
                current.append(bearing)
            elif current:
                runs.append(current)
                current = []
        if current:
            runs.append(current)
        if runs:
            best = max(runs, key=lambda r: (len(r), -abs(sum(r) / len(r))))
            return sum(best) / len(best)
        return max(samples, key=lambda s: s[1])[0]

    def _path_points(self, lateral_at) -> Tuple[Tuple[float, float], ...]:
        p = self.p
        n = int(round((p.path_end_m - p.path_start_m) / p.path_step_m)) + 1
        xs = [p.path_start_m + k * p.path_step_m for k in range(n)]
        return tuple((x, lateral_at(x)) for x in xs)

    def _arc_points(self, kappa: float) -> Tuple[Tuple[float, float], ...]:
        p = self.p
        n = int(round((p.path_end_m - p.path_start_m) / p.path_step_m)) + 1
        points = []
        for k in range(n):
            s = p.path_start_m + k * p.path_step_m
            if abs(kappa) < 1e-6:
                points.append((s, 0.0))
            else:
                points.append((math.sin(kappa * s) / kappa, (1 - math.cos(kappa * s)) / kappa))
        return tuple(points)
