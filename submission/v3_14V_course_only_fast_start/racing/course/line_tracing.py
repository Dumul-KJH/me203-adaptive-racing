#!/usr/bin/env python3
# ==================================================================================================
# ME203 adaptive racing - code submission
# Version : v3 - 14 V supply: course only v2, fast start on green (commit 24acb23, 2026-12-08)
# File    : racing/course/line_tracing.py
# Role    : Team line-tracing + traffic-light stage (downward camera). Used with
#           --from-line (line following, stop at red, GO on green) and --from-green
#           (only waits for green); it hands its Car to the racer on green.
# Note    : only comments were added for the submission; the executable code is unchanged
#           from the demonstrated commit (verified: identical Python AST).
# ==================================================================================================
"""
ME203 Term Project - (1) Line tracing + (2) Traffic light
Detect the white line with the camera and steer from lateral error e_y and heading error e_psi.
    Small errors are tolerated. As lateral error grows, opposing heading
    correction gives way to steering back toward the tape.

Run (Raspberry Pi, with ~/venvs/mecha activated):
    python3 line_tracing.py --dry            # camera + vision only, motors off (calibration, prints values)
    python3 line_tracing.py                  # real run (Enter to start, Ctrl+C to stop)
    python3 line_tracing.py --save-every 5   # run and save an annotated image every 5 frames
Camera-only alignment trial (enable only when the area behind the car is clear):
    python3 -m racing.course.line_tracing --center --dry --show
    python3 -m racing.course.line_tracing --center --save-every 5
Offline test (works on a PC too, no motors/camera needed):
    python3 line_tracing.py --images <image folder> --save-every 1
Curve following uses the measured lens-to-rear-axle distance (see --curve-follow).
Use --recover-line in practice with clear space behind the car for one short reverse per tape loss.
Camera frames default to a 180-degree rotation for the downward mount.
Image folders default to normal orientation because saved debug images are already corrected.
Racing hand-off: main(argv, on_green) is called by racing.side_sonar.run --from-line.
    The red stop cuts the motor on the first red frame (RED_STOP_FRAC). Without --center the
    wheels are then turned toward the tape (STOP_WHEEL_SCALE of the last tape heading, capped). On green the motor is stopped
    (no GO sprint), the camera is closed and on_green(car, dry, tape_heading_rad) is called;
    the racing code takes over the same Car (its launch replaces the sprint).
    This file closes the Car when on_green returns. Without on_green, GO sprints as before.

Coordinate / sign conventions (image frame, processing resolution 160x120):
    e_y   > 0 : line is right of the vehicle reference          -> steer right
    e_psi > 0 : line leans right going up ("/")       -> steer right
    steer > 0 : right. servo angle = SERVO_CENTER + STEER_DIR * STEER_RANGE * steer
                (smaller angles turn left, 94 deg = straight)
"""

import argparse
import csv
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

# =====================================================================
# 1. Settings  ([CALIB] = tune on the actual track)
# =====================================================================

# ---- GPIO (BCM, same wiring as Lab 6 / Lab 9) ----
DIR_PIN, PWM_PIN, SERVO_PIN = 16, 12, 13
MOTOR_FREQ, SERVO_FREQ = 1000, 50
SERVO_MIN_DUTY, SERVO_MAX_DUTY = 3, 12
SERVO_LIMIT = (45, 135)          # same safety range as the Lab 6/9 code

# ---- Steering ----
SERVO_CENTER = 94                # [CALIB] servo angle at which the wheels are actually straight
STEER_RANGE = 45                 # servo deflection from centre at steer = +/-1
STEER_DIR = +1                   # [CALIB] set to -1 if the car steers the wrong way
SERVO_DEADBAND = 0.5             # ignore smaller angle changes (reduces servo jitter)

# ---- Follow controller tuning ----
K_Y = 1.05                      # Initial lateral gain for the downward camera
K_PSI = 2.5                     # Heading gain per radian outside the deadband
K_D = 0.0                       # Optional derivative gain
FOLLOW_LATERAL_DEADBAND = 0.05   # Normalized error, about 1.5 mm with this camera
FOLLOW_HEADING_DEADBAND_DEG = 3.0
FOLLOW_RECOVERY_OFFSET = 0.15    # Fully prioritize lateral recovery at about 4.5 mm
FOLLOW_OPPOSING_HEADING_RATIO = 0.35

# ---- Speed (motor PWM duty %) ----
# All speeds below were tuned on a 12 V supply. Car.drive scales the PWM duty by TUNED_V / --battery-v
# so the motor sees the same mean voltage (duty x supply) as at 12 V. Logs keep the 12 V-equivalent value.
TUNED_V = 12.0
BATTERY_V_RANGE = (11.0, 14.0)
# [CALIB] Extra duty factor above TUNED_V, (supply V, factor), linear in between. Travel after the first red
# frame ~ v x (one frame + coast tau 0.15 s) ~ 0.4 m/s x 0.18 s ~ 7 cm, so 1 % less speed is ~0.7 mm less.
# 13 V: stopped ~0.3 cm further past the red light than at 12 V (2026-12-08); 4 % less (0.96) was then
#       set back to 0.2 cm by the operator -> 2.7 % less (0.973).
# 14 V: 0.3 cm (operator) -> 4 % less, not measured at 14 V.
# Slows the whole line stage by the same factor. 12 V and below are not affected.
SUPPLY_TRIM = ((12.0, 1.0), (13.0, 0.973), (14.0, 0.96))
SPEED_STRAIGHT = 28              # [CALIB] reduced from 34% to lower stopping coast
SPEED_CURVE = 25                 # [CALIB] reduced from 30% to slow corners and coasting
SPEED_GO = 100                   # full motor PWM duty (hardware max 100%) when leaving on green

# ---- White tape detection ----
PROC_W, PROC_H = 160, 120
ROI_TOP = 0.0
SAT_MAX = 130                    # Allow bluish shadowed white tape; traffic lights use color_mask
TAPE_WIDTH_MM = 20.0             # Nominal track tape width
EDGE_STEP_MIN = 18               # Initial brightness step threshold (8-bit image)
EDGE_CONTRAST_MIN = 25           # Initial tape-to-floor brightness difference
EDGE_MARGIN_PX = 5               # Room to sample each side of a gradient
EDGE_FIT_MAX_RESIDUAL_PX = 2.0    # Reject unreliable extrapolation near the image edge
MIN_ROWS = 16
BOTTOM_SEARCH_ROWS = 18
CAM_X_OFFSET = -0.10             # Calibrate with the car on the centre of a straight line
E_Y_CLAMP = 1.5

# ---- Follow mode ----
FOLLOW_CONFIRM_FRAMES = 2
FOLLOW_STEER_LIMIT = 0.8
FOLLOW_STEER_RATE = 4.0          # Maximum normalized steering change per second
CURVE_MIN_SPAN_ROWS = PROC_H // 3
CURVE_EXIT_WINDOW_S = 0.30       # Fade the correction shortly after a visible bend.
CURVE_EXIT_MAX_TRIM = 0.20       # Reduce residual steering into that bend.
CURVE_EXIT_ARM_WHEEL_DEG = 12.0   # Ignore small steering corrections on straight tape.
CURVE_EXIT_RELEASE_RATIO = 0.8   # Leave the bend alone until the wheel request has dropped.
STRAIGHT_WHEEL_DEADBAND_DEG = 1.25  # Initial wheel-angle tolerance for a centred straight.
STRAIGHT_WHEEL_GAIN = 0.65         # Blend toward this gain when the tape is straight and centred.
STRAIGHT_HEADING_MAX_DEG = 10.0    # Disable straight-line damping once heading error enters a bend.
CURVE_OUTSIDE_OFFSET_MM = 11.0     # Ride slightly outside tape centre in moderate bends for a wider arc.
CURVE_WIDEN_MIN_WHEEL_DEG = 5.0    # Leave straight-line tracking unchanged below this wheel angle.
CURVE_WIDEN_FULL_WHEEL_DEG = 10.0
CURVE_WIDEN_CURVATURE_START = 2.0  # Fade out widening on tight apexes so recovery risk does not rise.
CURVE_WIDEN_CURVATURE_MAX = 3.5
CURVE_WIDEN_MAX_TRIM = 0.48        # Keep at least 52% of the turn angle so widening never straightens out a bend.
CURVE_POST_RECOVERY_OUTSIDE_OFFSET_MM = 15.0  # Widen corners a bit more after the first reverse recovery.
CURVE_POST_RECOVERY_MAX_TRIM = 0.60           # Keep at least 40% of the turn angle after recovery.
CURVE_POST_RECOVERY_PREVIEW_RATIO = 0.50      # Stay widened closer to curve exit after recovery (vs 0.70 before).
# Measured rear-axle circle radii at steer -0.8 / +0.8 (see fusion/params.py).
LEFT_TEST_RADIUS_M, RIGHT_TEST_RADIUS_M = 1.095 / 2, 0.930 / 2

# ---- Traffic light (thresholds checked on Lab 8 red/green images) ----
USE_LIGHT = True
LIGHT_MIN_FRAC = 0.03            # red/green covering >= 3% of the image counts as a light
RED_STOP_FRAC = 0.005            # [CALIB] red stop: cut the motor on the first frame at this fraction, stop on
                                 #         LIGHT_CONFIRM frames (2026-12-08 overshot the light; red was exactly 0
                                 #         in FOLLOW before the light in the 12/07 runs, first frames 0.007/0.051)
STOP_HEADING_MAX_AGE_S = 0.5     # tape heading older than this is not used to set the wheels at the red stop
STOP_WHEEL_SCALE = 0.5           # wheels at the red stop: this fraction of the tape heading (2026-12-08: the full
STOP_WHEEL_MAX_DEG = 10.0        # 17 deg overshot at the racing launch), capped. Same as side_sonar.run launch.
LIGHT_CONFIRM = 2                # consecutive frames needed before changing state
WAIT_GREEN_CONFIRM = 1           # --wait-green (course-only start): go on the first green frame
STOP_ROW = 0.0                   # [CALIB] stop when the bottom of the red area reaches this fraction of image height
                                 #         0.0 = stop as soon as seen. Use red_bot read with --dry at the stop line
GO_DRIVE_S = 0.5                 # drive straight at max speed this long after green

# ---- Start line (tape not visible from the start position) ----
START_SETTLE_S = 0.3             # [CALIB] wheels to SERVO_CENTER, motor off, before the first move
START_STRAIGHT_S = 0.5           # then drive straight blind this long before line following
SPEED_START = SPEED_STRAIGHT

# ---- Downward camera geometry ----
CAMERA_HEIGHT_MM = 59.0          # Floor to lens centre, measured vertically
LENS_AHEAD_OF_BODY_MM = 24.0      # Body front to lens centre, measured forward
CAMERA_HFOV_DEG = 53.5           # Nominal Raspberry Pi Camera Rev 1.3 field of view
CAMERA_VFOV_DEG = 41.4           # Nominal Raspberry Pi Camera Rev 1.3 field of view
CAMERA_HALF_GROUND_DEPTH_MM = CAMERA_HEIGHT_MM * math.tan(math.radians(CAMERA_VFOV_DEG / 2))
# Approximate the camera as vertical, with the bottom of the image toward the car.
FRAME_US = 33333                 # lock frame time (30 fps) so auto exposure cannot slow the loop in dark spots

# ---- Optional tape alignment ----
LENS_TO_BODY_CENTER_CM = 12.5    # Horizontal distance behind the lens
ALIGN_OFFSET_CM = 0.8            # Lateral tolerance at the body centre
ALIGN_FALLBACK_OFFSET_CM = 3.5   # Accept straight heading within this lateral bound after retries.
ALIGN_FALLBACK_AFTER_TRIES = 2   # Keep strict 0.8 cm target until at least 2 alignment cycles have run.
ALIGN_HEADING_DEG = 5.0
ALIGN_FRAMES = 3
ALIGN_SETTLE_S = 0.25
ALIGN_CHECK_S = 0.18
ALIGN_LOOKBACK_S = 0.25
ALIGN_PRESTEER_S = 0.12
ALIGN_REVERSE_MIN_S = 0.20
ALIGN_REVERSE_MAX_S = 0.35
ALIGN_INITIAL_REVERSE_S = 0.50   # Longer straight initial retreat so the car clears red onto the tape.
ALIGN_INITIAL_PULLBACK_S = 0.08  # Leave ~1.5 cm more margin before the red light after the first retreat.
ALIGN_STOP_ROW_MAX = 0.28        # Stop forward return as soon as red re-enters the upper frame.
ALIGN_RED_FRAC = 0.004           # Early red threshold during alignment return to stop ~0.5 cm earlier.
ALIGN_MAX_TRIES = 4
ALIGN_REVERSE_PWM = 28
ALIGN_FORWARD_PWM = 27
ALIGN_LATERAL_FULL_DEG = 1.0     # Allow full gentle lateral centering only once heading is within 1 deg.
ALIGN_LATERAL_ZERO_DEG = 3.0     # Prioritize heading alignment whenever |heading| >= 3 deg.
ALIGN_LATERAL_STEER_MAX = 0.20   # Cap lateral steer so chasing the tape never twists a straight car back off heading.
ALIGN_MIN_EDGE_SPAN = 0.35       # Require this span to estimate the tape at the body centre.
ALIGN_MIN_SHORT_EDGE_SPAN = 0.20 # Recognize short lower edges without estimating body-centre offset.
ALIGN_MAX_EDGE_RESIDUAL_PX = 2.0 # Initial image threshold at processing resolution
ALIGN_FORWARD_STEER_LIMIT = 0.70 # Larger turning radius during alignment to avoid cutting into the side wall.
ALIGN_REVERSE_STEER_LIMIT = 0.35 # Gentle steered reverse so alignment keeps the car from drifting left.
ALIGN_S_RIGHT_STEER = 0.55       # Parking-style right jog when arriving angled right of the tape.
ALIGN_S_RIGHT_S = 0.13
ALIGN_S_STRAIGHT_S = 0.13
ALIGN_S_LEFT_MAX_S = 0.30
ALIGN_S_LEFT_STOP_DEG = 2.0      # End the S-maneuver left turn once heading is within 2 deg of vertical.
# Large heading after the straight retreat (e.g. -16 deg arriving from a left curve, run 2026-12-07): the S
# maneuver has too little room before the light. Turn in reverse instead, once, after the straight retreat has
# cleared the light and the side wall: right steer in reverse swings the nose left (reduces negative heading).
ALIGN_TURN_BACK_DEG = 8.0        # Use the reverse turn when |heading| exceeds this after the straight retreat.
ALIGN_TURN_BACK_STEER = 0.70     # [CALIB]
ALIGN_TURN_BACK_MAX_S = 0.40     # [CALIB] Bounded so the tape stays in view.
# The turn ends once |heading| <= ALIGN_HEADING_DEG: every degree swings the front ~0.42 cm (243 mm lens to rear
# axle) toward the wall, and with the body ~4.5 cm off the tape the ~6 cm wide view loses the tape (run
# 2026-12-07 10.34 s).
# Tape lost at rest after a reverse: drive straight back to the red light and end the alignment there.
ALIGN_BLIND_FORWARD_MAX_S = 1.5  # Safety bound (the reverses before it total under 1 s).
RECOVERY_STEER = 0.45           # Initial steering for reverse recovery while following.
RECOVERY_RECHECK_S = 0.55       # Wait for stable tape after the initial settle, with PWM off.

# ---- Safety ----
MAX_RUN_S = 90                   # auto stop after this time (line tracing limit is 1 min)

# =====================================================================
# 2. Vision: traffic light / line detection
# =====================================================================

def detect_light(small):
    """Return red/green pixel fractions and the bottom position (0-1) of each area."""
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    bright = (s >= 100) & (v >= 100)
    red = ((h <= 10) | (h >= 160)) & bright
    green = (h >= 40) & (h <= 90) & bright

    # Lowest image row (0..1) that has at least 3 lit pixels, or -1 if none.
    def bottom(mask):
        rows = np.nonzero(mask.sum(axis=1) >= 3)[0]
        return float(rows.max()) / (mask.shape[0] - 1) if len(rows) else -1.0

    return {
        "red": float(red.mean()), "green": float(green.mean()),
        "red_bot": bottom(red), "green_bot": bottom(green),
        "color_mask": (red | green).astype(np.uint8),
    }


def front_reference_row(height):
    """Return the image row of the vehicle front, possibly just outside the frame."""
    return (height - 1) / 2 + (height / 2) * LENS_AHEAD_OF_BODY_MM / CAMERA_HALF_GROUND_DEPTH_MM


def clipped_tape_side(smooth, saturation, excluded, rows, xs, widths, a, b):
    """Check that a fitted tape continues to an image edge in the bottom rows."""
    height, width = smooth.shape
    residual = xs - (a * rows + b)
    if (height - 1 - rows[-1] > rows[-1] - rows[0]
            or float(np.sqrt(np.mean(residual ** 2))) > EDGE_FIT_MAX_RESIDUAL_PX):
        return ""

    ys = np.arange(height - EDGE_MARGIN_PX, height)
    centres = a * ys + b
    half_width = (float(np.median(widths)) - 1) / 2  # The pair mask includes both edges.
    if half_width <= EDGE_MARGIN_PX:
        return ""
    left = np.rint(centres - half_width).astype(int)
    right = np.rint(centres + half_width).astype(int)
    if np.all(right >= width - EDGE_MARGIN_PX):
        side, visible, clipped = "right", left, right
    elif np.all(left < EDGE_MARGIN_PX):
        side, visible, clipped = "left", right, left
    else:
        return ""
    if not np.all((visible >= EDGE_MARGIN_PX) & (visible < width - EDGE_MARGIN_PX)):
        return ""

    for y, x, far in zip(ys, visible, clipped):
        # Leave room for blur when the far edge is just inside the image.
        if side == "right":
            tape = slice(x + EDGE_MARGIN_PX, min(width, far - EDGE_MARGIN_PX + 1))
            floor = smooth[y, x - EDGE_MARGIN_PX]
        else:
            tape = slice(max(0, far + EDGE_MARGIN_PX), x - EDGE_MARGIN_PX + 1)
            floor = smooth[y, x + EDGE_MARGIN_PX]
        if (np.min(smooth[y, tape]) - floor < EDGE_CONTRAST_MIN
                or np.any(saturation[y, tape] >= SAT_MAX)
                or (excluded is not None and np.any(excluded[y, tape]))):
            return ""
    return side


def detect_line(small, color_mask=None):
    """Fit the centres of paired dark-to-light and light-to-dark tape edges."""
    H, W = small.shape[:2]
    y0 = int(H * ROI_TOP)
    saturation = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)[..., 1]
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    smooth = cv2.GaussianBlur(gray, (5, 3), 0).astype(np.int16)
    # The step across four pixels is less sensitive to blur than a one-pixel difference.
    step = smooth[:, 4:] - smooth[:, :-4]
    pair_mask = np.zeros((H, W), dtype=np.uint8)
    excluded = (cv2.dilate(color_mask, np.ones((5, 5), np.uint8)) != 0
                if color_mask is not None and color_mask.any() else None)
    nominal_width_px = (TAPE_WIDTH_MM * W /
                        (2 * CAMERA_HEIGHT_MM * math.tan(math.radians(CAMERA_HFOV_DEG / 2))))
    min_width, max_width = 0.55 * nominal_width_px, 1.5 * nominal_width_px
    previous_centre = None

    for y in range(y0, H):
        row = step[y, 1:-1]
        left = np.flatnonzero((row >= EDGE_STEP_MIN) & (row > step[y, :-2])
                              & (row >= step[y, 2:])) + 3
        right = np.flatnonzero((row <= -EDGE_STEP_MIN) & (row < step[y, :-2])
                               & (row <= step[y, 2:])) + 3
        best = None
        best_score = -math.inf
        for x_left in left:
            if x_left < EDGE_MARGIN_PX:
                continue
            for x_right in right:
                width = x_right - x_left
                if not min_width <= width <= max_width or x_right >= W - EDGE_MARGIN_PX:
                    continue
                middle = (x_left + x_right) // 2
                if saturation[y, middle] >= SAT_MAX or (excluded is not None and excluded[y, middle]):
                    continue
                contrast = min(smooth[y, x_left + 5] - smooth[y, x_left - 5],
                               smooth[y, x_right - 5] - smooth[y, x_right + 5],
                               smooth[y, middle] - max(smooth[y, x_left - 5], smooth[y, x_right + 5]))
                if contrast < EDGE_CONTRAST_MIN:
                    continue
                score = contrast - 0.5 * abs(width - nominal_width_px)
                if previous_centre is not None:
                    score -= 2 * abs(middle - previous_centre)
                if score > best_score:
                    best, best_score = (x_left, x_right, middle), score
        if best is not None:
            x_left, x_right, previous_centre = best
            pair_mask[y, x_left:x_right + 1] = 1

    out = {"found": False, "mask": pair_mask}
    count, labels, stats, _ = cv2.connectedComponentsWithStats(pair_mask, connectivity=8)
    tall = [k for k in range(1, count) if stats[k, cv2.CC_STAT_HEIGHT] >= MIN_ROWS]
    bottoms = stats[:, cv2.CC_STAT_TOP] + stats[:, cv2.CC_STAT_HEIGHT]
    candidates = [k for k in tall if bottoms[k] >= H - BOTTOM_SEARCH_ROWS]
    needs_clip_check = not candidates
    if needs_clip_check:
        # Bridge from observed pairs to a visible clipped strip near the image edge.
        candidates = [k for k in tall if bottoms[k] >= H - 3 * BOTTOM_SEARCH_ROWS]
    if not candidates:
        return out
    k = max(candidates, key=lambda index: stats[index, cv2.CC_STAT_HEIGHT])
    m = (labels == k).astype(np.uint8)
    counts = m.sum(axis=1)
    rows = np.flatnonzero(counts)
    xs = (m[rows] @ np.arange(W)) / counts[rows]
    a, b = np.polyfit(rows, xs, 1)                  # x = a*y + b (y grows downward)
    edge = ""
    if needs_clip_check:
        edge = clipped_tape_side(smooth, saturation, excluded, rows, xs, counts[rows], a, b)
        if not edge:
            return out

    x_front = a * front_reference_row(H) + b
    half_ground_width = CAMERA_HEIGHT_MM * math.tan(math.radians(CAMERA_HFOV_DEG / 2))
    e_y = (x_front - (W - 1) / 2) / (W / 2) - CAM_X_OFFSET
    lateral_mm = e_y * half_ground_width
    out.update(found=True, mask=m, a=a, b=b, rows=rows, xs=xs, edge=edge,
               lateral_mm=float(lateral_mm),
               e_y=float(np.clip(e_y, -E_Y_CLAMP, E_Y_CLAMP)),
               e_psi=float(math.atan(-a)))          # + when the line leans right going up
    return out


# Tape path fitted in the visible image: offset, preview distance, curvature and turn.
@dataclass(frozen=True)
class VisibleTapePath:
    front_offset_m: float
    preview_forward_m: float
    preview_right_m: float
    curvature_inv_m: Optional[float]
    curve_turn_rad: float
    fitted_columns: np.ndarray


def fit_visible_path(line, width=PROC_W, height=PROC_H):
    """Fit tape centres on the ground, with forward/right positive from the lens."""
    if not line["found"]:
        return None
    rows, xs = line["rows"], line["xs"]
    span = rows[-1] - rows[0]
    if span < MIN_ROWS - 1 or len(rows) < 0.8 * (span + 1):
        return None

    camera_height_m = CAMERA_HEIGHT_MM / 1000
    x_scale = 2 * camera_height_m * math.tan(math.radians(CAMERA_HFOV_DEG / 2)) / width
    y_scale = 2 * CAMERA_HALF_GROUND_DEPTH_MM / 1000 / height
    forward = ((height - 1) / 2 - rows) * y_scale
    center_column = (width - 1) / 2 + CAM_X_OFFSET * width / 2
    right = (xs - center_column) * x_scale
    degree = 2 if span >= CURVE_MIN_SPAN_ROWS else 1
    fit = np.polynomial.Polynomial.fit(forward, right, degree)
    fitted = fit(forward)
    if np.sqrt(np.mean((right - fitted) ** 2)) > EDGE_FIT_MAX_RESIDUAL_PX * x_scale:
        return None

    near, far = float(forward[-1]), float(forward[0])
    front = -LENS_AHEAD_OF_BODY_MM / 1000
    if far <= front:
        return None
    slope = fit.deriv()
    # The front is just below the image. Only continue the near tangent to that point.
    at = max(front, near)
    offset = fit(at) + (front - at) * slope(at)
    curvature = None
    turn = 0.0
    if degree == 2:
        mid = (near + far) / 2
        curvature = float(fit.deriv(2)(mid) / (1 + slope(mid) ** 2) ** 1.5)
        turn = math.atan(slope(far)) - math.atan(slope(near))
    return VisibleTapePath(float(offset), far - front, float(fitted[0]), curvature, turn,
                           fitted / x_scale + center_column)


# One fitted tape edge used for alignment: heading, end points and centre offset.
@dataclass(frozen=True)
class AlignmentEdge:
    heading_rad: float
    top: Tuple[int, int]
    bottom: Tuple[int, int]
    center_offset_cm: Optional[float] = None


def detect_alignment_edge(small, color_mask=None, body_center_cm=LENS_TO_BODY_CENTER_CM):
    """Fit a single dark-to-light edge. Positive heading leans right toward the top."""
    height, width = small.shape[:2]
    margin = EDGE_MARGIN_PX
    if width <= 2 * margin:
        return None
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    smooth = cv2.GaussianBlur(gray, (5, 3), 0).astype(np.int16)
    saturation = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)[..., 1]
    step = smooth[:, margin + 2:width - margin + 2] - smooth[:, margin - 2:width - margin - 2]
    adjacent = smooth[:, margin + 1:width - margin + 1] - smooth[:, margin - 3:width - margin - 3]
    following = smooth[:, margin + 3:width - margin + 3] - smooth[:, margin - 1:width - margin - 1]
    contrast = smooth[:, 2 * margin:] - smooth[:, :width - 2 * margin]
    rising = ((step >= EDGE_STEP_MIN) & (step > adjacent) & (step >= following)
              & (contrast >= EDGE_CONTRAST_MIN) & (saturation[:, 2 * margin:] < SAT_MAX))
    if color_mask is not None and color_mask.any():
        excluded = cv2.dilate(color_mask, np.ones((5, 2 * margin + 1), np.uint8)) != 0
        rising &= ~excluded[:, margin:width - margin]

    evidence = rising.astype(np.uint8)
    connected = cv2.morphologyEx(evidence, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(connected, connectivity=8)
    candidate = None
    for index in range(1, count):
        if stats[index, cv2.CC_STAT_HEIGHT] < ALIGN_MIN_SHORT_EDGE_SPAN * height:
            continue
        rows, columns = np.nonzero((labels == index) & rising)
        if not len(rows):
            continue
        span = rows[-1] - rows[0] + 1
        if span < ALIGN_MIN_SHORT_EDGE_SPAN * height or len(np.unique(rows)) < 0.8 * span:
            continue
        long_edge = span >= ALIGN_MIN_EDGE_SPAN * height
        if not long_edge and rows[-1] < height - BOTTOM_SEARCH_ROWS:
            continue
        slope, intercept = np.polyfit(rows, columns + margin, 1)
        residual = columns + margin - (slope * rows + intercept)
        if abs(slope) > 1 or np.sqrt(np.mean(residual ** 2)) > ALIGN_MAX_EDGE_RESIDUAL_PX:
            continue
        if candidate is not None:
            return None  # Two credible rising edges leave the tape identity ambiguous.
        top, bottom = int(rows[0]), int(rows[-1])
        offset_cm = None
        if long_edge:
            x_scale = 2 * CAMERA_HEIGHT_MM * math.tan(math.radians(CAMERA_HFOV_DEG / 2)) / width
            y_scale = 2 * CAMERA_HALF_GROUND_DEPTH_MM / height
            body_row = (height - 1) / 2 + body_center_cm * 10 / y_scale
            center_column = (width - 1) / 2 + CAM_X_OFFSET * width / 2
            # Continue the observed straight edge to the body centre and add half the nominal tape width.
            ground_slope = slope * x_scale / y_scale
            tape_half_mm = TAPE_WIDTH_MM * math.hypot(1.0, ground_slope) / 2
            offset_cm = ((slope * body_row + intercept - center_column) * x_scale + tape_half_mm) / 10
        candidate = AlignmentEdge(math.atan(-slope), (round(slope * top + intercept), top),
                                  (round(slope * bottom + intercept), bottom), offset_cm)
    return candidate


# Optional (--center) camera-only alignment at the red light: short forward / reverse
# passes until the tape edge is straight and centred. Not used in the submitted runs.
class TapeAlignment:
    # Start idle with no attempts made.
    def __init__(self):
        self.state = "IDLE"
        self.since = 0.0
        self.tries = 0
        self.streak = 0
        self.forward_budget = 0.0
        self.searching = False
        self.stop_row = -1.0
        self.reverse_steer = 0.0
        self.last_edge = None
        self.last_forward_edge = None
        self.settled_edge = None
        self.s_turn_done = False
        self.turn_back_done = False
        self.turn_back_steer = 0.0
        self.reason = ""

    # Switch to a new alignment state and reset its timers.
    def enter(self, state, now):
        self.state, self.since, self.streak, self.settled_edge = state, now, 0, None

    # Begin aligning after stopping at the light (stop_row = where the red light was seen).
    def start(self, now, stop_row):
        self.stop_row = min(stop_row, ALIGN_STOP_ROW_MAX)
        self.reverse_steer = 0.0
        self.last_edge = None
        self.last_forward_edge = None
        self.s_turn_done = False
        self.turn_back_done = False
        self.enter("CENTER_CHECK", now)

    # End alignment in a final state; returns a zero command.
    def finish(self, state, now, reason=""):
        self.reason = reason
        self.enter(state, now)
        return 0.0, 0.0, None

    # Maximum reverse time for the current pass.
    def reverse_limit_s(self):
        return ALIGN_INITIAL_REVERSE_S if self.searching else ALIGN_REVERSE_MAX_S

    # Start a reverse pass, or abort after the attempt limit.
    def begin_reverse(self, now, searching, edge=None):
        if self.tries >= ALIGN_MAX_TRIES:
            return self.finish("ALIGN_ABORT", now, "alignment attempt limit reached")
        self.tries += 1
        self.searching = searching
        self.forward_budget = 0.0
        self.last_forward_edge = None
        pose = edge if (edge is not None and edge.center_offset_cm is not None) else self.last_edge
        reverse_max = self.reverse_limit_s()
        # Keep the initial retreat near the traffic light straight; allow steered reverse on retries.
        if self.tries == 1 or pose is None:
            self.reverse_steer = 0.0
            self.enter("CENTER_BACK", now)
            return 0.0, -ALIGN_REVERSE_PWM, reverse_max
        self.reverse_steer = self.reverse_correction_steer(pose)
        if abs(self.reverse_steer) < 1e-3:
            self.reverse_steer = 0.0
            self.enter("CENTER_BACK", now)
            return 0.0, -ALIGN_REVERSE_PWM, reverse_max
        self.enter("CENTER_PRESTEER", now)
        return self.reverse_steer, 0.0, None

    # True when an edge is within the normal offset and heading tolerance.
    @staticmethod
    def aligned(edge):
        return (edge is not None and edge.center_offset_cm is not None
                and abs(edge.center_offset_cm) <= ALIGN_OFFSET_CM
                and abs(edge.heading_rad) <= math.radians(ALIGN_HEADING_DEG))

    # Looser offset tolerance used when the strict check keeps failing.
    @staticmethod
    def fallback_aligned(edge):
        return (edge is not None and edge.center_offset_cm is not None
                and abs(edge.center_offset_cm) <= ALIGN_FALLBACK_OFFSET_CM
                and abs(edge.heading_rad) <= math.radians(ALIGN_HEADING_DEG))

    def step(self, now, edge, green, red_row):
        """Return steering, signed duty and an optional motor pulse duration."""
        elapsed = now - self.since
        reliable = edge is not None and edge.center_offset_cm is not None
        if reliable:
            self.last_edge = edge
            if self.state in ("CENTER_FORWARD", "CENTER_S_FORWARD", "CENTER_CHECK"):
                self.last_forward_edge = edge
        aligned = self.aligned(edge)
        # With the downward camera, retreating onto the tape moves the red light above the frame (red_row < 0).
        before_red_stop = red_row < self.stop_row
        if green and self.state not in ("CENTER_APPROACH", "CENTER_FINAL_CHECK"):
            return self.finish("ALIGN_ABORT", now, "green appeared before alignment finished")

        if self.state in ("CENTER_CHECK", "CENTER_BACK_SETTLE", "CENTER_FINAL_CHECK"):
            if elapsed < ALIGN_SETTLE_S:
                return 0.0, 0.0, None
            if reliable:
                self.settled_edge = edge

            self.streak = self.streak + 1 if aligned else 0
            timed_out = elapsed >= ALIGN_SETTLE_S + ALIGN_CHECK_S
            if self.streak >= ALIGN_FRAMES:
                if self.state != "CENTER_FINAL_CHECK" and self.forward_budget > 0 and before_red_stop:
                    self.enter("CENTER_APPROACH", now)
                    return 0.0, ALIGN_FORWARD_PWM, self.forward_budget
                return self.finish("ALIGN_DONE", now, "heading and body centre confirmed")

            if not timed_out or aligned:
                return 0.0, 0.0, None
            if self.state == "CENTER_CHECK":
                check_pose = edge if reliable else (self.last_forward_edge if not before_red_stop else None)
                heading_ok = edge is None or abs(edge.heading_rad) <= math.radians(ALIGN_HEADING_DEG)
                if check_pose is not None and heading_ok:
                    if self.aligned(check_pose):
                        return self.finish("ALIGN_DONE", now, "heading and body centre confirmed before red stop")
                    if self.tries >= ALIGN_FALLBACK_AFTER_TRIES and self.fallback_aligned(check_pose):
                        return self.finish("ALIGN_DONE", now, "heading confirmed within fallback lateral bound")
            if not reliable and self.state == "CENTER_BACK_SETTLE" and self.settled_edge is not None:
                # Avoid aborting on a single-frame dropout at timeout when a reliable pose was seen at rest.
                edge = self.settled_edge
                reliable = True
            if not reliable:
                if self.state == "CENTER_FINAL_CHECK":
                    # The aligned pose was checked at rest before this return with straight steering.
                    if edge is None or abs(edge.heading_rad) <= math.radians(ALIGN_HEADING_DEG):
                        return self.finish("ALIGN_DONE", now, "retained pre-return alignment at tape end")
                    return self.finish("ALIGN_ABORT", now, "heading changed on the straight return")
                if self.state == "CENTER_CHECK":
                    return self.begin_reverse(now, searching=True)
                if edge is not None or not before_red_stop:
                    # Only a short lower edge or the red light is visible after reverse; back up further onto tape.
                    return self.begin_reverse(now, searching=True)
                # Tape lost: straight back to the red light, then stop there.
                self.enter("CENTER_BLIND_FORWARD", now)
                return 0.0, ALIGN_FORWARD_PWM, ALIGN_BLIND_FORWARD_MAX_S
            if green:
                return self.finish("ALIGN_ABORT", now, "alignment changed on the straight return")
            if (self.state == "CENTER_BACK_SETTLE" and not self.turn_back_done
                    and abs(edge.heading_rad) > math.radians(ALIGN_TURN_BACK_DEG)):
                self.turn_back_done = True
                self.turn_back_steer = -math.copysign(ALIGN_TURN_BACK_STEER, edge.heading_rad)
                self.enter("CENTER_TURN_PRESTEER", now)
                return self.turn_back_steer, 0.0, None
            if self.forward_budget > 0 and before_red_stop:
                if (not self.s_turn_done and self.tries == 1
                        and edge.heading_rad < -math.radians(ALIGN_HEADING_DEG)
                        and edge.center_offset_cm > ALIGN_OFFSET_CM):
                    self.s_turn_done = True
                    self.enter("CENTER_S_PRESTEER", now)
                    return ALIGN_S_RIGHT_STEER, 0.0, None
                self.s_turn_done = True
                steer = self.correction_steer(edge)
                self.enter("CENTER_FORWARD", now)
                return steer, ALIGN_FORWARD_PWM, self.forward_budget
            return self.begin_reverse(now, searching=False, edge=edge)

        if self.state == "CENTER_S_PRESTEER":
            if elapsed >= ALIGN_PRESTEER_S:
                total_s = ALIGN_S_RIGHT_S + ALIGN_S_STRAIGHT_S + ALIGN_S_LEFT_MAX_S
                self.enter("CENTER_S_FORWARD", now)
                return ALIGN_S_RIGHT_STEER, ALIGN_FORWARD_PWM, total_s
            return ALIGN_S_RIGHT_STEER, 0.0, None

        if self.state == "CENTER_S_FORWARD":
            total_s = ALIGN_S_RIGHT_S + ALIGN_S_STRAIGHT_S + ALIGN_S_LEFT_MAX_S
            if aligned or elapsed >= total_s or not before_red_stop:
                self.forward_budget = ALIGN_REVERSE_MAX_S if (aligned and before_red_stop) else 0.0
                self.enter("CENTER_CHECK", now)
                return 0.0, 0.0, None
            if elapsed < ALIGN_S_RIGHT_S:
                return ALIGN_S_RIGHT_STEER, ALIGN_FORWARD_PWM, None
            if elapsed < ALIGN_S_RIGHT_S + ALIGN_S_STRAIGHT_S:
                return 0.0, ALIGN_FORWARD_PWM, None
            if edge is None or edge.heading_rad >= -math.radians(ALIGN_S_LEFT_STOP_DEG):
                self.forward_budget = ALIGN_REVERSE_MAX_S if (edge is not None and before_red_stop) else 0.0
                self.enter("CENTER_CHECK", now)
                return 0.0, 0.0, None
            return -ALIGN_FORWARD_STEER_LIMIT, ALIGN_FORWARD_PWM, None

        if self.state == "CENTER_BLIND_FORWARD":
            if not before_red_stop:
                return self.finish("ALIGN_DONE", now, "tape lost: drove straight to the red light")
            if elapsed >= ALIGN_BLIND_FORWARD_MAX_S:
                return self.finish("ALIGN_ABORT", now, "tape lost and red light not reached")
            return 0.0, ALIGN_FORWARD_PWM, None

        if self.state == "CENTER_TURN_PRESTEER":
            if elapsed >= ALIGN_PRESTEER_S:
                self.enter("CENTER_TURN_BACK", now)
                return self.turn_back_steer, -ALIGN_REVERSE_PWM, ALIGN_TURN_BACK_MAX_S
            return self.turn_back_steer, 0.0, None

        if self.state == "CENTER_TURN_BACK":
            self.streak = self.streak + 1 if edge is None else 0     # frames without any tape edge
            # Signed so that reaching (or passing) the heading tolerance ends the turn: steer > 0 fixes
            # negative heading.
            straight = (edge is not None and edge.heading_rad * math.copysign(1.0, self.turn_back_steer)
                        >= -math.radians(ALIGN_HEADING_DEG))
            if straight or self.streak >= ALIGN_FRAMES or elapsed >= ALIGN_TURN_BACK_MAX_S:
                self.forward_budget += min(elapsed, ALIGN_TURN_BACK_MAX_S)
                self.enter("CENTER_BACK_SETTLE", now)
                return 0.0, 0.0, None
            return self.turn_back_steer, -ALIGN_REVERSE_PWM, None

        if self.state == "CENTER_PRESTEER":
            if elapsed >= ALIGN_PRESTEER_S:
                self.enter("CENTER_BACK", now)
                return self.reverse_steer, -ALIGN_REVERSE_PWM, self.reverse_limit_s()
            return self.reverse_steer, 0.0, None

        if self.state == "CENTER_BACK":
            reverse_max = self.reverse_limit_s()
            self.streak = self.streak + 1 if reliable else 0
            if self.searching:
                ready = self.streak >= ALIGN_FRAMES
            else:
                ready = elapsed >= ALIGN_REVERSE_MIN_S and self.streak >= ALIGN_FRAMES
            if ready or elapsed >= reverse_max:
                reverse_s = min(elapsed, reverse_max)
                pullback = ALIGN_INITIAL_PULLBACK_S if self.tries == 1 else 0.0
                self.forward_budget = max(0.0, reverse_s - pullback)
                self.enter("CENTER_BACK_SETTLE", now)
                return 0.0, 0.0, None
            return self.reverse_steer, -ALIGN_REVERSE_PWM, None

        if self.state == "CENTER_FORWARD":
            if aligned or elapsed >= self.forward_budget or not before_red_stop:
                self.forward_budget = max(0.0, self.forward_budget - elapsed)
                self.enter("CENTER_CHECK", now)
                return 0.0, 0.0, None
            if reliable:
                return self.correction_steer(edge), ALIGN_FORWARD_PWM, None
            if edge is not None:
                # Near the tape end only a short lower edge remains; continue straightening by heading.
                steer = float(np.clip(3.0 * edge.heading_rad,
                                      -ALIGN_FORWARD_STEER_LIMIT, ALIGN_FORWARD_STEER_LIMIT))
                return steer, ALIGN_FORWARD_PWM, None
            # The 2 cm dark gap before the red light has no tape edge; pause and re-check instead of aborting.
            self.forward_budget = max(0.0, self.forward_budget - elapsed)
            self.enter("CENTER_CHECK", now)
            return 0.0, 0.0, None

        if self.state == "CENTER_APPROACH":
            drifting = (reliable and not aligned
                        or edge is not None and abs(edge.heading_rad) > math.radians(ALIGN_HEADING_DEG))
            if drifting and green:
                return self.finish("ALIGN_ABORT", now, "alignment changed on the straight return")
            if drifting or green or elapsed >= self.forward_budget or not before_red_stop:
                self.forward_budget = 0.0
                self.enter("CENTER_CHECK" if drifting else "CENTER_FINAL_CHECK", now)
                return 0.0, 0.0, None
            return 0.0, ALIGN_FORWARD_PWM, None

        raise RuntimeError(f"Unexpected alignment state: {self.state}")

    # Weight (0..1) of lateral correction, fading out as the heading error grows.
    @staticmethod
    def _opposing_lateral_weight(heading_rad):
        heading_deg = abs(math.degrees(heading_rad))
        span = ALIGN_LATERAL_ZERO_DEG - ALIGN_LATERAL_FULL_DEG
        return max(0.0, min(1.0, (ALIGN_LATERAL_ZERO_DEG - heading_deg) / span))

    # Forward steering command from an edge (heading first, gentle lateral pull).
    @classmethod
    def correction_steer(cls, edge):
        # Prioritize heading alignment whenever the left tape edge is visible; keep lateral pull gentle so
        # forward passes do not twist an already-straight car back to the right while chasing the tape centre.
        heading = 3.0 * edge.heading_rad
        lateral = float(np.clip(0.08 * edge.center_offset_cm, -ALIGN_LATERAL_STEER_MAX, ALIGN_LATERAL_STEER_MAX))
        if heading * lateral < 0:
            lateral *= cls._opposing_lateral_weight(edge.heading_rad)
        return float(np.clip(heading + lateral, -ALIGN_FORWARD_STEER_LIMIT, ALIGN_FORWARD_STEER_LIMIT))

    # Reverse steering command from an edge (signs flipped for reversing).
    @classmethod
    def reverse_correction_steer(cls, edge):
        # In reverse, positive (right) steering swings the nose left (reducing negative heading);
        # keep reverse lateral steering gentle so an already-straight heading is not twisted past +/-5 deg.
        heading = -3.0 * edge.heading_rad
        lateral = float(np.clip(-0.06 * edge.center_offset_cm, -0.15, 0.15))
        if heading * lateral < 0:
            lateral *= cls._opposing_lateral_weight(edge.heading_rad)
        return float(np.clip(heading + lateral, -ALIGN_REVERSE_STEER_LIMIT, ALIGN_REVERSE_STEER_LIMIT))


# =====================================================================
# 3. Controller
# =====================================================================

# Optional (--recover-line) recovery when the tape is lost: stop, pre-steer toward the
# side where the tape was last seen, then pulse until the line is confirmed again.
class LineRecovery:
    # Start in FOLLOW with no recorded tape sighting.
    def __init__(self):
        self.state = "FOLLOW"
        self.last_seen = None
        self.attempts = 0
        self.steer = 0.0
        self.since = 0.0
        self.streak = 0
        self.clipped_streak = 0
        self.reason = ""

    # Switch to a new recovery state and reset its counters.
    def enter(self, state, now):
        self.state, self.since, self.streak, self.clipped_streak = state, now, 0, 0

    # Begin recovery if the tape was seen recently with a clear side offset.
    def start(self, now):
        if self.state != "FOLLOW" or self.last_seen is None:
            return False
        seen_at, offset = self.last_seen
        # An offset inside the follow deadband does not give a reliable search direction.
        threshold = FOLLOW_LATERAL_DEADBAND * CAMERA_HEIGHT_MM * math.tan(math.radians(CAMERA_HFOV_DEG / 2))
        if now - seen_at > ALIGN_LOOKBACK_S or abs(offset) <= threshold:
            return False
        self.last_seen = None  # Another recovery requires a fresh sighting during forward tracking.
        self.reason = ""
        self.steer = -math.copysign(RECOVERY_STEER, offset)
        self.enter("RECOVERY_STOP", now)
        return True

    def step(self, now, full_line, signal_seen, clipped_line=False):
        """Return steering, signed duty and an optional bounded reverse pulse."""
        if self.state in ("RECOVERY_FAILED", "RECOVERY_SIGNAL"):
            return 0.0, 0.0, None
        if signal_seen:
            self.reason = "traffic signal during recovery"
            self.enter("RECOVERY_SIGNAL", now)
            return 0.0, 0.0, None

        elapsed = now - self.since
        self.streak = self.streak + 1 if full_line else 0
        self.clipped_streak = self.clipped_streak + 1 if (full_line or clipped_line) else 0
        confirmed = self.streak >= FOLLOW_CONFIRM_FRAMES
        if self.state == "RECOVERY_STOP":
            if elapsed >= ALIGN_SETTLE_S:
                if confirmed:
                    self.enter("FOLLOW", now)
                    return 0.0, 0.0, None
                self.enter("RECOVERY_PRESTEER", now)
                return self.steer, 0.0, None
            return 0.0, 0.0, None

        if self.state == "RECOVERY_PRESTEER":
            if confirmed:
                self.enter("FOLLOW", now)
                return 0.0, 0.0, None
            if elapsed >= ALIGN_PRESTEER_S:
                self.attempts += 1
                self.enter("RECOVERY_BACK", now)
                return self.steer, -ALIGN_REVERSE_PWM, ALIGN_REVERSE_MAX_S
            return self.steer, 0.0, None

        if self.state == "RECOVERY_BACK":
            # Stop on the first reliable sighting so the car can settle before it passes the tape.
            if full_line or elapsed >= ALIGN_REVERSE_MAX_S:
                self.reason = "line seen during reverse" if full_line else "reverse pulse expired"
                self.enter("RECOVERY_SETTLE", now)
                return 0.0, 0.0, None
            return self.steer, -ALIGN_REVERSE_PWM, None

        if self.state == "RECOVERY_SETTLE":
            if elapsed < ALIGN_SETTLE_S:
                self.streak = 0
                self.clipped_streak = 0
                return 0.0, 0.0, None
            if confirmed:
                self.reason = "line confirmed after reverse"
                self.enter("FOLLOW", now)
            elif self.clipped_streak >= ALIGN_FRAMES:
                self.reason = "clipped line confirmed after reverse"
                self.enter("FOLLOW", now)
            elif elapsed >= ALIGN_SETTLE_S + RECOVERY_RECHECK_S:
                self.reason = "line not confirmed after reverse"
                self.enter("RECOVERY_FAILED", now)
            return 0.0, 0.0, None

        raise RuntimeError(f"Unexpected recovery state: {self.state}")


# Shrink |value| by threshold (zero inside the deadband), keeping the sign.
def remove_deadband(value, threshold):
    return math.copysign(max(0.0, abs(value) - threshold), value)


# PD line follower on lateral error e_y and heading error e_psi with a steering rate limit.
class LineController:
    # Create the controller in its reset state.
    def __init__(self):
        self.reset()

    # Forget the previous error and steering (used after the line was lost).
    def reset(self):
        self.prev_e_y = None
        self.prev_steer = 0.0

    # Move the steering toward `target`, limited by FOLLOW_STEER_RATE.
    def follow_target(self, target, dt):
        step_limit = FOLLOW_STEER_RATE * min(max(dt, 0.0), 0.05)
        self.prev_steer += float(np.clip(target - self.prev_steer, -step_limit, step_limit))
        return self.prev_steer

    # Steering from the current errors: deadbanded P terms plus D on the lateral error.
    def update(self, e_y, e_psi, dt):
        d = 0.0 if self.prev_e_y is None or dt <= 0 else (e_y - self.prev_e_y) / dt
        self.prev_e_y = e_y
        lateral = K_Y * remove_deadband(e_y, FOLLOW_LATERAL_DEADBAND)
        heading = K_PSI * remove_deadband(e_psi, math.radians(FOLLOW_HEADING_DEADBAND_DEG))
        if lateral * heading < 0:
            # Blend into lateral recovery instead of letting heading steer away from the tape.
            blend = min(1.0, (abs(e_y) - FOLLOW_LATERAL_DEADBAND)
                        / (FOLLOW_RECOVERY_OFFSET - FOLLOW_LATERAL_DEADBAND))
            capped_heading = min(abs(heading), FOLLOW_OPPOSING_HEADING_RATIO * abs(lateral))
            heading = math.copysign((1.0 - blend) * abs(heading) + blend * capped_heading, heading)
        target = np.clip(lateral + heading + K_D * d, -FOLLOW_STEER_LIMIT, FOLLOW_STEER_LIMIT)
        return self.follow_target(target, dt)


# Optional (--curve-follow) geometric steering from the fitted tape curvature.
@dataclass(frozen=True)
class CurveSteering:
    wheelbase_m: float
    front_from_rear_m: float
    left_calibration: Optional[Tuple[float, float]] = None  # Servo degrees, rear-axle radius in metres.

    def wheel_angle(self, path):
        """Return the bicycle front-wheel angle (right positive) to reach the visible target."""
        f, y = path.preview_forward_m, path.preview_right_m
        # The body front and target must lie on the same circle about (0, radius)
        # in rear-axle coordinates. Expand (front_from_rear + f)^2 - front_from_rear^2.
        return math.atan2(2 * self.wheelbase_m * y, f * (2 * self.front_from_rear_m + f) + y * y)

    def soften_straight(self, path, wheel_angle, clipped):
        """Dampen small corrections on near-straight tape with a full forward view."""
        preview_mm = LENS_AHEAD_OF_BODY_MM + 0.9 * CAMERA_HALF_GROUND_DEPTH_MM
        if clipped or path.curvature_inv_m is None or path.preview_forward_m * 1000 < preview_mm:
            return wheel_angle
        # A tape turn over the visible ground span progressively restores the original response.
        curvature_limit = math.radians(2 * FOLLOW_HEADING_DEADBAND_DEG) / (2 * CAMERA_HALF_GROUND_DEPTH_MM / 1000)
        curvature_weight = max(0.0, 1.0 - abs(path.curvature_inv_m) / curvature_limit)
        offset_weight = max(0.0, 1.0 - abs(path.front_offset_m) * 1000 / TAPE_WIDTH_MM)
        heading_deg = abs(math.degrees(math.atan2(path.preview_right_m - path.front_offset_m,
                                                  path.preview_forward_m)))
        heading_span = max(1e-6, STRAIGHT_HEADING_MAX_DEG - FOLLOW_HEADING_DEADBAND_DEG)
        heading_weight = max(0.0, min(1.0, (STRAIGHT_HEADING_MAX_DEG - heading_deg) / heading_span))
        wheel_half = CURVE_EXIT_ARM_WHEEL_DEG / 2
        wheel_weight = max(0.0, min(1.0, (CURVE_EXIT_ARM_WHEEL_DEG - abs(math.degrees(wheel_angle))) / wheel_half))
        weight = curvature_weight * offset_weight * heading_weight * wheel_weight
        softened = STRAIGHT_WHEEL_GAIN * remove_deadband(wheel_angle, math.radians(STRAIGHT_WHEEL_DEADBAND_DEG))
        return wheel_angle + weight * (softened - wheel_angle)

    def widen_corner(self, path, wheel_angle, clipped, after_recovery=False):
        """Take a slightly wider arc toward the outside of moderate bends with open preview."""
        preview_ratio = CURVE_POST_RECOVERY_PREVIEW_RATIO if after_recovery else 0.7
        outside_offset_mm = CURVE_POST_RECOVERY_OUTSIDE_OFFSET_MM if after_recovery else CURVE_OUTSIDE_OFFSET_MM
        max_trim = CURVE_POST_RECOVERY_MAX_TRIM if after_recovery else CURVE_WIDEN_MAX_TRIM
        preview_mm = LENS_AHEAD_OF_BODY_MM + preview_ratio * CAMERA_HALF_GROUND_DEPTH_MM
        wheel_deg = abs(math.degrees(wheel_angle))
        if (clipped or path.curvature_inv_m is None or path.preview_forward_m * 1000 < preview_mm
                or wheel_deg <= CURVE_WIDEN_MIN_WHEEL_DEG):
            return wheel_angle
        direction = math.copysign(1.0, wheel_angle)
        outside_pos_mm = direction * path.front_offset_m * 1000
        if outside_pos_mm >= outside_offset_mm:
            return wheel_angle
        wheel_weight = min(1.0, (wheel_deg - CURVE_WIDEN_MIN_WHEEL_DEG)
                           / max(1e-6, CURVE_WIDEN_FULL_WHEEL_DEG - CURVE_WIDEN_MIN_WHEEL_DEG))
        same_dir_curv = max(0.0, path.curvature_inv_m * direction)
        curv_weight = max(0.0, min(1.0, (CURVE_WIDEN_CURVATURE_MAX - same_dir_curv)
                                   / max(1e-6, CURVE_WIDEN_CURVATURE_MAX - CURVE_WIDEN_CURVATURE_START)))
        weight = wheel_weight * curv_weight
        if weight <= 0.0:
            return wheel_angle
        f = path.preview_forward_m
        shifted_y = path.preview_right_m - direction * (weight * outside_offset_mm / 1000)
        widened = math.atan2(2 * self.wheelbase_m * shifted_y, f * (2 * self.front_from_rear_m + f) + shifted_y * shifted_y)
        if abs(widened) >= abs(wheel_angle) and widened * wheel_angle > 0:
            return wheel_angle
        min_keep = (1.0 - max_trim) * abs(wheel_angle)
        kept = max(min_keep, widened * direction)
        return math.copysign(kept, wheel_angle)

    # (wheel angle, steer command) points from the measured turning radii.
    def calibration_points(self):
        wheel_angles = [-math.atan2(self.wheelbase_m, LEFT_TEST_RADIUS_M), 0.0,
                        math.atan2(self.wheelbase_m, RIGHT_TEST_RADIUS_M)]
        commands = [-FOLLOW_STEER_LIMIT, 0.0, FOLLOW_STEER_LIMIT]
        if self.left_calibration is not None:
            servo_angle, radius = self.left_calibration
            wheel_angles.insert(0, -math.atan2(self.wheelbase_m, radius))
            commands.insert(0, (servo_angle - SERVO_CENTER) / (STEER_DIR * STEER_RANGE))
        return wheel_angles, commands

    # Steer command for a wheel angle; also reports whether it had to be limited.
    def steer_for_angle(self, wheel_angle):
        angles, commands = self.calibration_points()
        steer = float(np.interp(wheel_angle, angles, commands))
        limited = not angles[0] <= wheel_angle <= angles[-1]
        return steer, limited

    # Wheel angle for a servo angle (inverse of steer_for_angle).
    def angle_for_servo(self, servo_angle):
        steer = (servo_angle - SERVO_CENTER) / (STEER_DIR * STEER_RANGE)
        angles, commands = self.calibration_points()
        return float(np.interp(steer, commands, angles))


# Eases off the steering when the tape straightens after a bend (curve follow mode).
class CurveExitAssist:
    # Create the assist in its reset state.
    def __init__(self):
        self.reset()

    # Forget the current bend.
    def reset(self):
        self.bend_at = None
        self.direction = 0
        self.peak_wheel = 0.0
        self.exit_streak = 0

    def trim(self, now, path, wheel_angle, clipped):
        """Ease the old steering direction as the path opens out and the request falls."""
        if clipped:
            self.reset()
            return 0.0
        if self.bend_at is None or now - self.bend_at > CURVE_EXIT_WINDOW_S:
            self.reset()

        open_preview_m = (LENS_AHEAD_OF_BODY_MM + CAMERA_HALF_GROUND_DEPTH_MM / 2) / 1000
        bend_threshold = math.radians(FOLLOW_HEADING_DEADBAND_DEG) / (2 * CAMERA_HALF_GROUND_DEPTH_MM / 1000)
        open_preview = path.preview_forward_m >= open_preview_m
        curvature = path.curvature_inv_m
        direction = math.copysign(1, wheel_angle)
        still_turning = curvature is not None and curvature * direction >= bend_threshold
        if abs(wheel_angle) >= math.radians(CURVE_EXIT_ARM_WHEEL_DEG) and (not open_preview or still_turning):
            if direction != self.direction:
                self.peak_wheel = 0.0
            self.peak_wheel = max(self.peak_wheel, abs(wheel_angle))
            self.bend_at, self.direction, self.exit_streak = now, direction, 0
            return 0.0

        depth_m = CAMERA_HEIGHT_MM / 1000 * math.tan(math.radians(CAMERA_HFOV_DEG / 2))
        offset = path.front_offset_m * direction
        straight_threshold = bend_threshold / 2
        if (self.bend_at is None or not open_preview or curvature is None or wheel_angle * self.direction <= 0
                or curvature * direction >= straight_threshold
                or abs(wheel_angle) > CURVE_EXIT_RELEASE_RATIO * self.peak_wheel
                or not -FOLLOW_RECOVERY_OFFSET * depth_m <= offset <= FOLLOW_LATERAL_DEADBAND * depth_m):
            self.exit_streak = 0
            return 0.0

        self.exit_streak += 1
        if self.exit_streak < FOLLOW_CONFIRM_FRAMES:
            return 0.0
        straight_weight = 1.0 - max(0.0, curvature * direction) / straight_threshold
        time_weight = min(1.0, 2.0 * (1.0 - (now - self.bend_at) / CURVE_EXIT_WINDOW_S))
        return CURVE_EXIT_MAX_TRIM * straight_weight * time_weight


def wheels_along_tape(last_heading, now, curve_steering):
    """Steer that turns the front wheels toward the tape (half its heading, capped), or None."""
    if last_heading is None or curve_steering is None or now - last_heading[0] > STOP_HEADING_MAX_AGE_S:
        return None
    limit = math.radians(STOP_WHEEL_MAX_DEG)
    wheel = float(np.clip(STOP_WHEEL_SCALE * last_heading[1], -limit, limit))
    steer, _ = curve_steering.steer_for_angle(wheel)
    return float(np.clip(steer, -FOLLOW_STEER_LIMIT, FOLLOW_STEER_LIMIT))


# Motor speed for a steer command: SPEED_STRAIGHT at 0, SPEED_CURVE at full lock.
def speed_for(steer):
    return SPEED_STRAIGHT - (SPEED_STRAIGHT - SPEED_CURVE) * min(abs(steer), 1.0)

# =====================================================================
# 4. Hardware (GPIO is not imported in dry mode)
# =====================================================================

def motor_duty(speed, duty_scale):
    """PWM duty (0..100) for a signed 12 V-equivalent speed."""
    return float(min(100.0, abs(speed) * duty_scale))


def supply_duty_scale(battery_v):
    """Motor duty factor for this supply: same mean voltage as at TUNED_V, trimmed above it."""
    trim = float(np.interp(battery_v, [v for v, _ in SUPPLY_TRIM], [k for _, k in SUPPLY_TRIM]))
    return TUNED_V / battery_v * trim


# Motor (PWM + direction pin) and steering servo through RPi.GPIO; does nothing in dry mode.
class Car:
    # Open the motor and servo PWM outputs (skipped when dry).
    def __init__(self, dry, duty_scale=1.0):
        self.dry = dry
        self.duty_scale = duty_scale    # TUNED_V / supply; the racing hand-off sets 1.0
        self.angle = None
        self.speed = 0.0
        self.motor_lock = threading.Lock()
        self.motor_timer = None
        if dry:
            return
        import RPi.GPIO as GPIO
        self.GPIO = GPIO
        GPIO.setmode(GPIO.BCM)
        GPIO.setup([DIR_PIN, PWM_PIN, SERVO_PIN], GPIO.OUT, initial=GPIO.LOW)
        self.motor = GPIO.PWM(PWM_PIN, MOTOR_FREQ)
        self.servo = GPIO.PWM(SERVO_PIN, SERVO_FREQ)
        self.motor.start(0)
        self.servo.start(0)

    # Set the servo for a normalized steer command; returns the servo angle.
    def steer(self, steer):
        angle = SERVO_CENTER + STEER_DIR * STEER_RANGE * steer
        angle = max(SERVO_LIMIT[0], min(SERVO_LIMIT[1], angle))
        if self.angle is not None and abs(angle - self.angle) < SERVO_DEADBAND:
            return self.angle
        self.angle = angle
        if not self.dry:
            # same conversion as Lab 9 set_servo_angle(), applied immediately without sleep(0.1)
            duty = SERVO_MIN_DUTY + angle * (SERVO_MAX_DUTY - SERVO_MIN_DUTY) / 180.0
            self.servo.ChangeDutyCycle(duty)
        return angle

    # Set signed motor speed; with pulse_s the motor stops again after that time.
    def drive(self, speed, pulse_s=None):
        with self.motor_lock:
            if self.motor_timer is not None:
                self.motor_timer.cancel()
                self.motor_timer = None
            self.speed = float(np.clip(speed, -100, 100))
            if self.dry:
                return
            if self.speed:
                self.GPIO.output(DIR_PIN, self.GPIO.HIGH if self.speed > 0 else self.GPIO.LOW)
            self.motor.ChangeDutyCycle(motor_duty(self.speed, self.duty_scale))
            if self.speed and pulse_s is not None:
                self.motor_timer = threading.Timer(pulse_s, self.end_pulse)
                self.motor_timer.daemon = True
                self.motor_timer.start()

    # Timer callback that stops a timed motor pulse.
    def end_pulse(self):
        with self.motor_lock:
            if self.motor_timer is threading.current_thread():
                self.motor.ChangeDutyCycle(0)
                self.speed = 0.0
                self.motor_timer = None

    # Stop the motor and servo and release the GPIO pins.
    def close(self):
        if self.dry:
            return
        self.drive(0)
        self.motor.stop()
        self.servo.stop()
        self.GPIO.cleanup()


# =====================================================================
# 5. Image input (Pi camera / image folder)
# =====================================================================

# Raspberry Pi camera (Picamera2) delivering 640x480 BGR frames.
class PiCam:
    # Configure and start the camera.
    def __init__(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_preview_configuration(
            main={"size": (640, 480), "format": "RGB888"},     # BGR array for OpenCV
            controls={"FrameDurationLimits": (FRAME_US, FRAME_US)}))
        self.cam.start()
        time.sleep(0.5)                                       # let exposure settle

    # Capture one frame.
    def read(self):
        return self.cam.capture_array()

    # Stop and close the camera.
    def close(self):
        self.cam.stop()
        self.cam.close()


# Offline frame source: reads saved images from a folder in name order.
class ImageFolder:
    # Collect the image files of the folder.
    def __init__(self, folder):
        exts = {".png", ".jpg", ".jpeg"}
        self.files = sorted(p for p in Path(folder).iterdir() if p.suffix.lower() in exts)
        self.i = 0
        self.name = ""

    # Next decodable image, or None at the end.
    def read(self):
        while self.i < len(self.files):
            f = self.files[self.i]
            self.i += 1
            img = cv2.imdecode(np.fromfile(str(f), np.uint8), cv2.IMREAD_COLOR)  # handles non-ASCII paths
            if img is not None:
                self.name = f.name
                return img
        return None

    # Nothing to release.
    def close(self):
        pass

# =====================================================================
# 6. Debug image
# =====================================================================

# Debug image: line mask, fitted line, light boxes and the current command drawn on the frame.
def annotate(small, line, light, state, steer, angle, speed, path=None, alignment_edge=None):
    s = 4
    vis = cv2.resize(small, (PROC_W * s, PROC_H * s), interpolation=cv2.INTER_NEAREST)
    overlay = vis.copy()
    overlay[cv2.resize(line["mask"], (PROC_W * s, PROC_H * s),
                       interpolation=cv2.INTER_NEAREST) > 0] = (255, 0, 255)
    vis = cv2.addWeighted(vis, 0.6, overlay, 0.4, 0)
    cx = int(((PROC_W - 1) / 2 + CAM_X_OFFSET * PROC_W / 2) * s)
    cv2.line(vis, (cx, 0), (cx, PROC_H * s), (0, 255, 255), 1)
    if line["found"]:
        for y, x in zip(line["rows"][::3], line["xs"][::3]):
            cv2.circle(vis, (int(x * s), int(y * s)), 3, (0, 255, 0), -1)
        if path is None:
            a, b = line["a"], line["b"]
            p1 = (int(b * s), 0)
            p2 = (int((a * (PROC_H - 1) + b) * s), (PROC_H - 1) * s)
            cv2.line(vis, p1, p2, (0, 0, 255), 2)
        else:
            points = np.rint(s * np.column_stack((path.fitted_columns, line["rows"]))).astype(np.int32)
            cv2.polylines(vis, [points], False, (0, 0, 255), 2)
            cv2.circle(vis, tuple(points[0]), 5, (255, 255, 0), -1)
        txt = (f"front offset={line['lateral_mm']:+.1f}mm "
               f"e_psi={math.degrees(line['e_psi']):+.1f}deg")
        if line["edge"]:
            txt += f" clipped {line['edge']}"
    else:
        txt = "no line"
    if alignment_edge is not None and state.startswith("CENTER_"):
        top = tuple(s * value for value in alignment_edge.top)
        bottom = tuple(s * value for value in alignment_edge.bottom)
        cv2.line(vis, top, bottom, (255, 255, 0), 2)
        txt = f"left edge={math.degrees(alignment_edge.heading_rad):+.1f}deg"
    lines = [f"{state}  steer={steer:+.2f} angle={angle:.0f} speed={speed:.0f}", txt,
             f"red={light['red']:.3f}({light['red_bot']:.2f}) "
             f"green={light['green']:.3f}({light['green_bot']:.2f})"]
    cv2.rectangle(vis, (0, 0), (PROC_W * s, 8 + 24 * len(lines)), (0, 0, 0), -1)
    for i, t in enumerate(lines):
        cv2.putText(vis, t, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return vis

# =====================================================================
# 7. Main loop (states: START -> FOLLOW -> STOP -> GO)
# =====================================================================

def main(argv=None, on_green=None):
    """argv: options (default sys.argv). on_green(car, dry, tape_heading_rad): racing hand-off on green."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true", help="do not drive the motors (calibration)")
    ap.add_argument("--images", help="offline test on an image folder instead of the camera (implies --dry)")
    ap.add_argument("--camera-orientation", choices=("normal", "mirror-x", "rotate-180"),
                    help="transform before detection (default: rotate-180 for the camera, normal for --images)")
    ap.add_argument("--show", action="store_true", help="show a debug window (slows the loop)")
    ap.add_argument("--save-every", type=int, default=0, help="save an annotated image every N frames")
    ap.add_argument("--no-light", action="store_true", help="ignore the traffic light (line tracing only)")
    ap.add_argument("--no-wait", action="store_true", help="start immediately without Enter")
    ap.add_argument("--battery-v", type=float, default=14.0,
                    help=f"motor supply (V), default 14; speeds are tuned at {TUNED_V:g} V and scaled by "
                         f"{TUNED_V:g}/V and the SUPPLY_TRIM factor (12 = no scaling)")
    ap.add_argument("--wait-green", action="store_true",
                    help="no line following: wait at the light (wheels centred, motor off) and go on green "
                         "(course-only start; with on_green the car is handed to racing at once)")
    ap.add_argument("--start-straight-s", type=float,
                    help=f"after centring the wheels for {START_SETTLE_S:g} s, drive straight this long before "
                         f"line following (default {START_STRAIGHT_S:g} on the car, 0 for --images; 0 = off)")
    ap.add_argument("--curve-follow", action="store_true", help="aim the body front along the fitted tape path")
    ap.add_argument("--recover-line", action="store_true",
                    help="practice with clear space behind the car: allow one short reverse per tape loss")
    ap.add_argument("--lens-to-rear-axle-mm", type=float,
                    help="measured horizontal lens-to-rear-axle distance for --curve-follow")
    ap.add_argument("--left-calibration", nargs=2, type=float, metavar=("SERVO_DEG", "RADIUS_MM"),
                    help="optional tighter left steering point: servo angle and measured rear-axle circle radius")
    ap.add_argument("--center", "--center-right-back", dest="center", action="store_true",
                    help="align heading and body centre from the left tape edge after stopping for red")
    ap.add_argument("--center-body-distance-cm", type=float, default=LENS_TO_BODY_CENTER_CM,
                    help="horizontal distance from the lens back to the vehicle centre")
    args = ap.parse_args(argv)
    if not math.isfinite(args.center_body_distance_cm) or args.center_body_distance_cm <= 0:
        ap.error("--center-body-distance-cm must be positive")
    if not BATTERY_V_RANGE[0] <= args.battery_v <= BATTERY_V_RANGE[1]:
        ap.error("--battery-v must be within %g..%g V" % BATTERY_V_RANGE)
    if args.center and args.no_light:
        ap.error("--center requires the traffic-light stage")

    offline = args.images is not None
    start_straight_s = args.start_straight_s
    if start_straight_s is None:
        start_straight_s = 0.0 if offline else START_STRAIGHT_S
    if not 0 <= start_straight_s <= 2:
        ap.error("--start-straight-s must be 0..2 s")
    if args.wait_green and args.no_light:
        ap.error("--wait-green needs the traffic light")
    camera_orientation = args.camera_orientation or ("normal" if offline else "rotate-180")
    dry = args.dry or offline
    curve_steering = None
    left_calibration = None
    if args.left_calibration is not None:
        if not args.curve_follow or args.lens_to_rear_axle_mm is None:
            ap.error("--left-calibration requires --curve-follow and --lens-to-rear-axle-mm")
        servo_angle, radius_mm = args.left_calibration
        baseline_servo = SERVO_CENTER - STEER_DIR * STEER_RANGE * FOLLOW_STEER_LIMIT
        steer = (servo_angle - SERVO_CENTER) / (STEER_DIR * STEER_RANGE)
        if (not SERVO_LIMIT[0] <= servo_angle <= SERVO_LIMIT[1] or steer >= -FOLLOW_STEER_LIMIT
                or not 0 < radius_mm < LEFT_TEST_RADIUS_M * 1000):
            ap.error(f"--left-calibration needs an allowed servo angle farther left than {baseline_servo:g} deg "
                     f"and a measured rear-axle radius below {LEFT_TEST_RADIUS_M * 1000:g} mm")
        left_calibration = (servo_angle, radius_mm / 1000)
    if args.lens_to_rear_axle_mm is not None:
        if not args.curve_follow:
            ap.error("--lens-to-rear-axle-mm requires --curve-follow")
        from racing.fusion.params import VehicleParams

        vehicle = VehicleParams()
        rear_to_front_m = (args.lens_to_rear_axle_mm - LENS_AHEAD_OF_BODY_MM) / 1000
        if vehicle.wheelbase_m is None or not vehicle.wheelbase_m <= rear_to_front_m <= vehicle.length_m:
            ap.error("check --lens-to-rear-axle-mm: the axles must lie between the front and rear of the body")
        curve_steering = CurveSteering(vehicle.wheelbase_m, rear_to_front_m, left_calibration)
    elif args.curve_follow and not dry:
        ap.error("--curve-follow requires a measured --lens-to-rear-axle-mm for driving")
    use_light = USE_LIGHT and not args.no_light
    print(f"Lens height: {CAMERA_HEIGHT_MM:g} mm; lens ahead of body: "
          f"{LENS_AHEAD_OF_BODY_MM:g} mm; body front row: "
          f"{front_reference_row(PROC_H):.1f} (image rows 0 to {PROC_H - 1})")
    print(f"Camera orientation: {camera_orientation}")
    if args.curve_follow:
        if curve_steering is None:
            print("Curve following: path diagnostics only; no lens-to-rear-axle measurement supplied")
        else:
            print(f"Curve following: lens to rear axle {args.lens_to_rear_axle_mm:g} mm")
            if left_calibration is not None:
                print(f"Left calibration: servo {left_calibration[0]:g} deg, "
                      f"rear-axle radius {left_calibration[1] * 1000:g} mm")

    run_dir = Path(__file__).resolve().parent / "logs" / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    log_f = open(run_dir / "log.csv", "w", newline="", buffering=1)
    log = csv.writer(log_f)
    log.writerow(["t", "frame", "state", "found", "e_y", "e_psi_deg", "steer", "angle",
                  "speed", "red", "red_bot", "green", "green_bot", "proc_ms", "loop_ms", "edge", "front_offset_mm", "center_offset_cm", "center_heading_deg",
                  "left_cm", "right_cm", "align_state", "align_tries", "align_reason", "camera_orientation",
                  "path_curvature_inv_m", "path_front_offset_mm", "target_ahead_of_front_mm", "target_right_mm",
                  "requested_wheel_deg", "estimated_command_wheel_deg", "steering_limited",
                  "recovery_attempted", "recovery_reason", "curve_exit_trim_deg", "recovery_attempts",
                  "straight_trim_deg"])

    src = ImageFolder(args.images) if offline else PiCam()
    car = Car(dry, supply_duty_scale(args.battery_v))
    print(f"Supply {args.battery_v:g} V: motor duty x {car.duty_scale:.3f} (speeds tuned at {TUNED_V:g} V)")
    ctrl = LineController()
    curve_exit = CurveExitAssist()

    state = "START" if start_straight_s > 0 else "FOLLOW"
    if args.wait_green:
        state = "STOP"                   # placed at the light, aligned: only wait for green
        print("waiting for green (no line following)")
    red_cnt = green_cnt = 0
    red_stop_cnt = 0
    last_heading = None                  # (time, tape heading rad) from the left tape edge
    stop_steer = None
    stop_heading = None                  # tape heading at the red stop, handed to racing
    steer = 0.0
    line_streak = 0
    t_prev = None
    sim_t = 0.0
    go_t = None
    frame_i = 0
    alignment = TapeAlignment() if args.center else None
    wheels_at_tape = on_green is not None and alignment is None   # racing after, no alignment maneuver
    recovery = LineRecovery() if args.recover_line else None
    last_command_speed = 0.0
    hand_off = False

    try:
        if not offline and not dry and not args.no_wait:
            input("Press Enter to start (Ctrl+C to stop) ")
        t_start = time.monotonic()

        while True:
            loop_t0 = time.perf_counter()
            frame = src.read()
            if frame is None:
                break
            if offline:
                sim_t += 1 / 30
                now = sim_t
            else:
                now = time.monotonic() - t_start
            dt = 0.0 if t_prev is None else now - t_prev
            t_prev = now
            if now > MAX_RUN_S:
                print("MAX_RUN_S exceeded -> stop")
                break

            # ---- Perception ----
            p0 = time.perf_counter()
            small = cv2.resize(frame, (PROC_W, PROC_H), interpolation=cv2.INTER_AREA)
            if camera_orientation == "mirror-x":
                small = cv2.flip(small, 1)
            elif camera_orientation == "rotate-180":
                small = cv2.rotate(small, cv2.ROTATE_180)
            light = detect_light(small) if use_light else {
                "red": 0.0, "green": 0.0, "red_bot": -1.0, "green_bot": -1.0, "color_mask": None}
            line = detect_line(small, light["color_mask"])
            alignment_edge = (detect_alignment_edge(small, light["color_mask"], args.center_body_distance_cm)
                              if ((alignment is not None or wheels_at_tape)
                                  and (state == "FOLLOW" or state.startswith("CENTER_")))
                              else None)
            heading = alignment_edge.heading_rad if alignment_edge is not None else None
            if heading is not None and state == "FOLLOW":
                last_heading = (now, heading)
            proc_ms = (time.perf_counter() - p0) * 1e3

            red_cnt = red_cnt + 1 if light["red"] >= LIGHT_MIN_FRAC else 0
            red_stop_cnt = red_stop_cnt + 1 if light["red"] >= RED_STOP_FRAC else 0
            green_cnt = green_cnt + 1 if light["green"] >= LIGHT_MIN_FRAC else 0
            signal_seen = red_stop_cnt > 0 or green_cnt > 0

            pulse_s = None
            path = None
            requested_wheel = None
            steering_limited = None
            exit_trim_deg = None
            straight_trim_deg = None

            # ---- State transitions ----
            recovering = state.startswith("RECOVERY_") and state != "RECOVERY_FAILED"
            if state == "START":
                if now >= START_SETTLE_S + start_straight_s:
                    state = "FOLLOW"
                    print(f"[{now:5.2f}s] start straight done -> FOLLOW")
            elif state == "FOLLOW" or recovering:
                if red_stop_cnt >= LIGHT_CONFIRM and light["red_bot"] >= STOP_ROW:
                    state = "STOP"
                    print(f"[{now:5.2f}s] red light -> STOP")
                    stop_heading = (last_heading[1] if last_heading is not None
                                    and now - last_heading[0] <= STOP_HEADING_MAX_AGE_S else None)
                    if wheels_at_tape:
                        stop_steer = wheels_along_tape(last_heading, now, curve_steering)
                        if stop_steer is not None:
                            print(f"[{now:5.2f}s] wheels toward the tape: heading "
                                  f"{math.degrees(last_heading[1]):+.1f} deg, steer {stop_steer:+.2f}")
                    if alignment is not None:
                        stop_time = now if offline else time.monotonic() - t_start
                        alignment.start(stop_time, light["red_bot"])
                        state = alignment.state
                elif state == "FOLLOW" and green_cnt >= LIGHT_CONFIRM and light["green_bot"] >= STOP_ROW:
                    state, go_t = "GO", now
                    stop_heading = (last_heading[1] if last_heading is not None
                                    and now - last_heading[0] <= STOP_HEADING_MAX_AGE_S else None)
                    print(f"[{now:5.2f}s] green light (already green on arrival) -> GO")
            elif state in ("STOP", "ALIGN_ABORT") and green_cnt >= (WAIT_GREEN_CONFIRM if args.wait_green
                                                                     else LIGHT_CONFIRM):
                state, go_t = "GO", now
                print(f"[{now:5.2f}s] green light -> GO")

            # ---- Control per state ----
            if state.startswith("CENTER_"):
                old_state = state
                if not offline:
                    now = time.monotonic() - t_start
                steer, speed, pulse_s = alignment.step(
                    now, alignment_edge, green_cnt >= LIGHT_CONFIRM and red_cnt == 0,
                    light["red_bot"] if light["red"] >= ALIGN_RED_FRAC else -1.0)
                state = alignment.state
                if state == "ALIGN_DONE":
                    print(f"[{now:5.2f}s] {alignment.reason} -> STOP")
                    state = "STOP"
                    green_cnt = 0
                elif state == "ALIGN_ABORT":
                    print(f"[{now:5.2f}s] Alignment stopped: {alignment.reason}")
                elif state != old_state:
                    print(f"[{now:5.2f}s] {state}, attempt {alignment.tries}")
            elif state.startswith("RECOVERY_"):
                old_state = state
                if args.curve_follow:
                    path = fit_visible_path(line)
                valid_path = not args.curve_follow or path is not None
                full_line = line["found"] and not line["edge"] and valid_path
                clipped_line = line["found"] and bool(line["edge"]) and valid_path
                recovery_now = now if offline else time.monotonic() - t_start
                steer, speed, pulse_s = recovery.step(recovery_now, full_line, signal_seen,
                                                      clipped_line=clipped_line)
                state = recovery.state
                if state == "FOLLOW":
                    line_streak = FOLLOW_CONFIRM_FRAMES
                if state != old_state:
                    print(f"[{now:5.2f}s] {old_state} -> {state} {recovery.reason}".rstrip())
            elif state == "FOLLOW":
                if args.curve_follow:
                    path = fit_visible_path(line)
                if not line["found"] or (args.curve_follow and path is None):
                    line_streak = 0
                elif not line["edge"]:
                    line_streak += 1
                elif line_streak < FOLLOW_CONFIRM_FRAMES:
                    line_streak = 0  # Clipped tape may only sustain confirmed tracking.
                if line_streak >= FOLLOW_CONFIRM_FRAMES and curve_steering is not None:
                    requested_wheel = curve_steering.wheel_angle(path)
                    target_steer, steering_limited = curve_steering.steer_for_angle(requested_wheel)
                    trim = curve_exit.trim(now, path, requested_wheel, bool(line["edge"]))
                    speed_cap = SPEED_STRAIGHT
                    exit_trim_deg = straight_trim_deg = 0.0
                    if not steering_limited:
                        exit_wheel = requested_wheel * (1 - trim)
                        straight_wheel = curve_steering.soften_straight(path, requested_wheel, bool(line["edge"]))
                        after_recovery = recovery is not None and recovery.attempts > 0
                        widen_wheel = curve_steering.widen_corner(
                            path, requested_wheel, bool(line["edge"]), after_recovery=after_recovery)
                        # Use the strongest single easing so straight, exit, and wider-corner trims do not compound.
                        wheel_target = min((exit_wheel, straight_wheel, widen_wheel), key=abs)
                        if wheel_target is straight_wheel:
                            straight_trim_deg = math.degrees(abs(requested_wheel - straight_wheel))
                        elif wheel_target is exit_wheel:
                            exit_trim_deg = math.degrees(abs(requested_wheel - exit_wheel))
                        if wheel_target != requested_wheel:
                            speed_cap = speed_for(target_steer)
                            target_steer, _ = curve_steering.steer_for_angle(wheel_target)
                    steer = ctrl.follow_target(target_steer, dt)
                    tight_turn = abs(path.curve_turn_rad) > math.radians(FOLLOW_HEADING_DEADBAND_DEG)
                    speed = SPEED_CURVE if line["edge"] or tight_turn or steering_limited else min(speed_cap, speed_for(steer))
                elif line_streak >= FOLLOW_CONFIRM_FRAMES and not args.curve_follow:
                    steer = ctrl.update(line["e_y"], line["e_psi"], dt)
                    speed = SPEED_CURVE if line["edge"] else speed_for(steer)
                else:
                    ctrl.reset()
                    curve_exit.reset()
                    steer, speed = 0.0, 0.0
                if red_stop_cnt > 0:
                    speed = 0.0          # first red frame: coast while the stop is confirmed
                if recovery is not None:
                    if speed > 0 and not line["edge"]:
                        offset = path.front_offset_m * 1000 if path is not None else line["lateral_mm"]
                        recovery.last_seen = (now, offset)
                    elif not line["found"] and last_command_speed > 0 and not signal_seen:
                        recovery_now = now if offline else time.monotonic() - t_start
                        if recovery.start(recovery_now):
                            state = recovery.state
                            print(f"[{now:5.2f}s] line lost -> {state}")
            elif state in ("STOP", "ALIGN_ABORT"):
                speed = 0.0
                if stop_steer is not None:
                    steer = stop_steer
            elif state == "START":
                # Wheels straight first, then a short blind straight off the start line.
                steer = 0.0
                speed = 0.0 if now < START_SETTLE_S else SPEED_START
                # Count tape frames meanwhile so FOLLOW can take over on its first frame.
                if line["found"] and not line["edge"] and (not args.curve_follow or fit_visible_path(line) is not None):
                    line_streak += 1
                else:
                    line_streak = 0
            elif state == "GO" and on_green is not None:  # racing after: no blind sprint, motor stopped
                car.drive(0)
                print(f"[{now:5.2f}s] hand-off to racing")
                hand_off = True
                break
            else:  # GO
                steer, speed = 0.0, SPEED_GO
                if now - go_t > GO_DRIVE_S:
                    print("GO phase finished (hand-off point to racing code)")
                    hand_off = on_green is not None
                    break

            if speed == 0:
                car.drive(0)
            angle = car.steer(steer)
            if speed and (pulse_s is not None or speed != last_command_speed):
                car.drive(speed, pulse_s=pulse_s)
                if pulse_s is not None and not offline:
                    maneuver = recovery if state == "RECOVERY_BACK" else alignment
                    maneuver.since = time.monotonic() - t_start
            last_command_speed = speed

            # ---- Logging ----
            loop_ms = (time.perf_counter() - loop_t0) * 1e3
            log.writerow([f"{now:.3f}", src.name if offline else frame_i, state,
                          int(line["found"]),
                          f"{line['e_y']:.3f}" if line["found"] else "",
                          f"{math.degrees(line['e_psi']):.1f}" if line["found"] else "",
                          f"{steer:.3f}", f"{angle:.1f}", f"{speed:.1f}",
                          f"{light['red']:.3f}", f"{light['red_bot']:.2f}",
                          f"{light['green']:.3f}", f"{light['green_bot']:.2f}",
                          f"{proc_ms:.1f}", f"{loop_ms:.1f}",
                          line.get("edge", ""),
                          f"{line['lateral_mm']:.2f}" if line["found"] else "",
                          f"{alignment_edge.center_offset_cm:.2f}"
                          if alignment_edge is not None and alignment_edge.center_offset_cm is not None else "",
                          f"{math.degrees(heading):.2f}" if heading is not None else "",
                          "", "",  # Retain the old sonar columns for CSV readers.
                          alignment.state if alignment is not None else "",
                          alignment.tries if alignment is not None else "",
                          alignment.reason if alignment is not None else "",
                          camera_orientation,
                          f"{path.curvature_inv_m:.3f}" if path is not None and path.curvature_inv_m is not None else "",
                          f"{path.front_offset_m * 1000:.2f}" if path is not None else "",
                          f"{path.preview_forward_m * 1000:.2f}" if path is not None else "",
                          f"{path.preview_right_m * 1000:.2f}" if path is not None else "",
                          f"{math.degrees(requested_wheel):.2f}" if requested_wheel is not None else "",
                          f"{math.degrees(curve_steering.angle_for_servo(angle)):.2f}"
                          if requested_wheel is not None else "",
                          int(steering_limited) if steering_limited is not None else "",
                          int(recovery.attempts > 0) if recovery is not None else "",
                          recovery.reason if recovery is not None else "",
                          f"{exit_trim_deg:.2f}" if exit_trim_deg is not None else "",
                          recovery.attempts if recovery is not None else "",
                          f"{straight_trim_deg:.2f}" if straight_trim_deg is not None else ""])
            if dry and frame_i % 5 == 0:
                ey = f"{line['e_y']:+.2f}" if line["found"] else "  -  "
                mm = f"{line['lateral_mm']:+.1f}mm" if line["found"] else "--"
                ep = f"{math.degrees(line['e_psi']):+5.1f}" if line["found"] else "  -  "
                print(f"{state:6s} e_y={ey} front_offset={mm} e_psi={ep}deg steer={steer:+.2f} "
                      f"angle={angle:5.1f} red={light['red']:.3f}({light['red_bot']:+.2f}) "
                      f"green={light['green']:.3f}({light['green_bot']:+.2f}) "
                      f"proc={proc_ms:4.1f}ms loop={loop_ms:5.1f}ms")

            if args.save_every and frame_i % args.save_every == 0:
                vis = annotate(small, line, light, state, steer, angle, speed, path, alignment_edge)
                name = Path(src.name).stem if offline else f"{frame_i:05d}"
                cv2.imwrite(str(run_dir / f"{name}.jpg"), vis)
            if args.show:
                cv2.imshow("line_tracing", annotate(small, line, light, state, steer, angle, speed, path, alignment_edge))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            frame_i += 1

        if hand_off:
            if not args.wait_green:      # --wait-green: stopping the camera delays the start; closed at the end
                src.close()
                src = None
            if args.show:
                cv2.destroyAllWindows()
            log_f.flush()
            on_green(car, dry, stop_heading)
    except KeyboardInterrupt:
        print("\nCtrl+C -> stop")
    finally:
        car.drive(0)
        car.close()
        if src is not None:
            src.close()
        log_f.close()
        if args.show:
            cv2.destroyAllWindows()
        print(f"log: {run_dir}")


if __name__ == "__main__":
    main()
