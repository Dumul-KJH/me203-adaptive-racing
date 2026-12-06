#!/usr/bin/env python3
"""ME203 white-line tracking for a low, forward-looking Raspberry Pi camera.

Set the measured vehicle dimensions below and run this file without flags.
Use --dry --show to check the overlay without enabling motor outputs.
Distances are measured forward from the lens. Positive tilt points down.
Offline images are upright by default. Use --images-raw for upside-down captures.
"""

import argparse
import csv
import math
import sys
import tempfile
import time
from pathlib import Path

# Run as a plain script (python line_tracing_low_mount.py inside racing/course),
# the repository root is not on the import path and the ultrasonics (which use
# racing.fusion) failed with "No module named 'racing'" (12/04). Add it.
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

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
SERVO_CENTER = 94                # [CALIB] servo angle at which the wheels are actually straight (90 -> 94, 12/03: drove straight)
STEER_RANGE = 45                 # servo deflection from centre at steer = +/-1
STEER_DIR = +1                   # [CALIB] set to -1 if the car steers the wrong way
SERVO_DEADBAND = 0.5             # ignore smaller angle changes (reduces servo jitter)

# ---- Control gains ----
K_Y = 0.85                       # [CALIB] lateral error gain (0.6 -> 0.8: under-steered in curve, 11/24; -> 1.6, 12/03 real course; -> 1.0, 12/03: weaved on the long straight; -> 0.85, log 61f79c37: weave grew to +-1.6 cm on the straight and the bend began mid-swing)
K_PSI = 1.5                      # [CALIB] heading error gain (error in rad) (0.8 -> 1.5 -> 2.5, 11/24: still under-steered; -> 1.8, 12/02: turned too early in corners; -> 1.5, 12/03: ran inside the bend, 1.5 tracked within 0.8 cm)
K_D = 0.0                        # [CALIB] add ~0.05-0.2 only if oscillation remains
# [CALIB] The camera sees the line ahead of the car body, so a corner seen now
# reaches the front wheels a little later. The heading term uses the heading
# measured this many seconds ago (the lateral term is not delayed).
# Roughly: (distance from the look-ahead window to the front axle) / speed.
# 0 = no delay. Too large: turns too late or weaves on straights.
# 0.05 -> 0, 12/03: the heading term damps the weave, delaying it made the
# long straight weave (camera now on the body front, about at the front axle).
HEADING_DELAY_S = 0.0
# [CALIB] Largest change of the steering command per second while following
# the line (steer is -1..1). Makes the car turn in gradually instead of in
# one jump. 4.5 = from straight to steer 0.5 in about 0.11 s. 0 = no limit.
# Too small: turns too late in tight corners.
# 3.0 -> 4.5, 12/02: the 12/02 log shows the limit active for the whole
# 0.3 s turn-in; the error built up meanwhile and the car then went to full lock.
MAX_STEER_RATE = 4.5
# [CALIB] Corner cutting. The camera is about 24 cm ahead of the rear axle, so
# when the camera stays on the line in a corner the rear of the car cuts inside.
# While steering, the controller aims to keep the camera this many cm OUTSIDE
# the line (scaled by the current steering, so 0 on straights and the full
# value at full lock). This makes the car turn in a little later and run a
# wider arc, closer to the line. The near look-ahead row only sees about
# +/-3.5 cm, so keep this below about 3. 0 = off (old behaviour).
# 2.0 -> 0.0, 12/03: on the test mat's sharp 90 deg bend the car under-steered
# and lost the line; keep it off unless a gentler course needs it.
# 0.0 -> 2.0, 12/04 (log e7261176, video b03af429): after the near-level
# remount (near look-ahead 6 cm) the car cut the inside of the left bend: the
# line stayed +1 to +1.9 cm to the right of the camera at -30 to -47 deg
# heading and steering -0.5 to -1.0, and the rear ran further inside. With
# steering ~-0.65 a 2.0 cm setting moves the aim ~1.3 cm outwards, so the
# camera runs just outside the line. The near row now sees about +/-3.1 cm.
# If the car loses the line in the sharpest bend, try --curve-outside-cm 1.0.
# 2.0 -> 2.5, 12/04: right rear wheel stayed in but only just; a little wider.
# At full lock the aim (2.5 cm) is close to the edge of the near row (~3.1 cm).
# 2.5 -> 2.85, 12/04 field runs: chosen on the car (3.0 turned too little).
# 12/06: retest 3.00 after the 2.95 trial for a slightly wider arc.
CURVE_OUTSIDE_CM = 3.00
# [CALIB] Approach right of the line (12/04, user idea after log a02e0d72).
# The rear axle cuts inside the last left bend and arrives 5-9 cm left of
# the line at the light, which the centring moves only partly undo. So keep
# the camera this many cm to the RIGHT of the line everywhere (wanted line
# position = CURVE_OUTSIDE_CM * steering - APPROACH_RIGHT_CM), so the car
# enters the bend from further right. The sum is limited to TARGET_MAX_CM
# because the near row only sees about +-3.1 cm (log a02e0d72: the line was
# still found at -2.7 cm). Note: in a RIGHT bend this reduces the outside
# offset. 0 = off.
# 12/05: 0 again with the alignment dropped (it was for the alignment;
# CURVE_OUTSIDE_CM 2.85 was tuned on the car without it).
APPROACH_RIGHT_CM = 0.0
TARGET_MAX_CM = 2.7
CURVE_PREVIEW_FULL_KAPPA = 0.035  # cm^-1 at full normalized curvature
CURVE_PREVIEW_MAX_ADJUST_CM = 0.40
CURVE_PREVIEW_FILTER_S = 0.12
CURVE_ENTRY_HEADING_DEG = 6.0
CURVE_ENTRY_MIN_KAPPA = 0.012      # cm^-1
CURVE_ENTRY_CONFIRM = 3
CURVE_EXIT_HEADING_DEG = 3.5
CURVE_EXIT_CONFIRM = 4
CURVE_LOCK_LOST_MAX_S = 0.55       # keep the same bend through a brief tape dropout
# [CALIB] Lost line in a corner. The camera only sees about 6-15 cm ahead, so
# in a sharp bend the line can leave the image before the car has turned
# enough (12/03 video). Instead of stopping at once, keep turning at full
# steering towards the side where the line was last going, for at most this
# many seconds, and resume normal following as soon as the line is seen again.
# It only searches if the line was clearly turning away (LOST_MIN_*), so at
# the end of a straight tape the car still stops at once. 0 = off (stop at once).
LOST_TURN_S = 1.0                # 0.6 -> 1.0, 12/03 field runs
# Keep searching past LOST_TURN_S while the line is already back in the image
# but still cut by the image side (not usable yet), up to this total time.
# Log 61f79c37: the line came back at the side 1.0 s after it was lost and
# the search gave up 0.3 s later, so the car stopped in the bend.
LOST_MAX_S = 2.5
# Short detection dropouts: keep the last steering for this long before the
# full-lock search (log 7c4c5206: on the straight the line was missed for 1-7
# frames at a time; each miss gave full lock, which made the car weave, or a
# stop when no search side was known).
LOST_HOLD_S = 0.2
LOST_MIN_HEADING_DEG = 5.0       # last heading at least this, or ...
LOST_MIN_LATERAL_CM = 1.5        # ... last lateral offset at least this
LOST_EDGE_FRACTION = 0.6         # line last seen this close to the near-row image edge
                                 # (fraction of the visible half width): search towards
                                 # that edge, even if the heading points the other way

# ---- Speed (motor PWM duty %) ----
SPEED_STRAIGHT = 34              # [CALIB] at zero steering
SPEED_CURVE = 30                 # [CALIB] at full steering (30% drove fine in Lab 9)
SPEED_GO = 40                    # speed when leaving on green

# ---- Camera geometry and line detection ----
PROC_W, PROC_H = 320, 240
# 12/03 (later): camera moved back onto the body front (it was 3 cm ahead of it).
# 12/04 final hardware: lens 4.2 cm below the deck, deck 6.7 cm above the floor.
CAMERA_HEIGHT_CM = 2.5           # floor to centre of lens (1.9 -> 2.4 12/03 -> 2.5 12/04 measured)
# Down from horizontal. 13.7 deg came from the closest visible point (3.5 cm
# ahead of the body front at 2.4 cm height). 12/03 dry-run images on a
# straight tape gave a different answer: the tape width in the image at
# three rows (231 / 138 / 84 px at rows 201 / 94 / 43) only fits a flat
# strip of constant width with about 28 deg (27.8 with VFOV 41.4; the fit
# does not depend on the tape width). Then the closest visible point is
# 2.1 cm ahead of the lens, so either the camera tilted further or the lens
# sits ~1.4 cm ahead of the body front. With 13.7 the "4.5 / 15 cm" rows
# were really ~2.6 / 5.6 cm ahead.
# 12/04 final hardware (camera bracket), upright 640x480 preview of a straight
# 2 cm strip with a cross strip, plus tape measurements:
# - vanishing point of the strip edges at row 107-113 of 480 -> 11.3-11.8 deg
#   (with the official VFOV 41.4 deg);
# - cross strip near edge measured 8.9 cm ahead of the body, seen at row 279.4
#   -> 12.1 deg (the vanishing-point tilt gives 9.2 cm instead);
# - its near edge, measured 5.8 cm long, spans ~409 px -> 6.1 cm at 9.2 cm (ok);
# - strip width over (row - horizon) = 0.82-0.84 = width / height -> 2.4 cm
#   height with the 2.0 cm tape (2.5 cm measured);
# - closest visible ground measured ~3.3 cm ahead of the lens (model: 4.0 cm).
# 11.8 = between the two tilt estimates. (Earlier 12/04 mount: 3.5 deg.)
# Cross strip near edge slope -1.2 deg: roll ~-1 deg or the strip not square,
# not used by the line tracer.
CAMERA_TILT_DEG = 11.8
# Official camera VFOV (HFOV 53.5 deg). Assumes the 640x480 stream uses the
# full sensor; was a 48 deg estimate before 12/03.
CAMERA_VFOV_DEG = 41.4
# Lens offset from the vehicle centre, positive to the right (12/03 measured:
# 7.5 mm left of centre; 12/04 final hardware: 5 mm left of centre).
CAMERA_X_CM = -0.5
# [CALIB] Camera yaw: how many degrees the camera points to the RIGHT of the
# car's straight-ahead direction (negative = to the left). Measure with the car
# placed straight on a straight line and --dry --show: if "heading" is not 0
# there, set this so that it becomes 0. (12/02 log: on the straight before the
# bend the car drifted left while the heading read -1 to -2 deg, so check this
# and SERVO_CENTER.)
# 12/03 remount: car placed straight on a straight line read heading +3.8 deg
# and lateral +0.3 cm; a -3.8 deg yaw explains both (lateral at 4.5 cm:
# 4.5 * tan(3.8 deg) = 0.3 cm), so the car itself was centred.
# 12/03 after the tilt fix (13.7 -> 28 deg): same check read heading -4.2 deg
# and lateral -0.4 cm with -3.8; +0.4 deg gives about 0 for both, so the
# earlier -3.8 only made up for the wrong tilt. Camera is taped on and may
# move a little, so it is assumed straight (0) for now.
CAMERA_YAW_DEG = 0.0
# Look-ahead distances from the lens. NEAR must stay beyond the closest visible
# ground point (12/03 remounted: visible from 3.5 cm ahead of the lens).
# 6.0 -> 4.5, 12/03: see the line closer to the car so it stays in view in sharp bends.
# 4.5 -> 6.0, 12/04: with the 3.5 deg remount the closest visible ground point
# is ~5.4 cm ahead of the lens, so 4.5 cm is outside the image.
# 12/04 final mount (11.8 deg): ground visible from ~4.0 cm; 6 cm kept so the
# bend tuning (CURVE_OUTSIDE_CM, near row sees about +/-3.2 cm) still applies.
NEAR_CM, FAR_CM = 6.0, 15.0
ERROR_SCALE_CM = 5.0             # controller's lateral error unit
SAT_MAX = 90
# Tape/floor split: Otsu threshold, accepted only if the mean of the bright
# pixels is at least this much above the mean of the dark ones.
# 12/03 dry run: the tape filled about half of the search band, so the old
# rule "median + 30" took the tape itself as the floor (median ~200,
# threshold ~230, above most of the tape) and the line was found in ~10 %
# of the frames. --min-contrast changes this value.
MIN_CONTRAST = 30
LINE_WIDTH_CM = 2.0
# In a sharp bend the line can leave the image at the side before it reaches
# the far look-ahead row (12/03 log: lost at about -37 deg heading). Such a
# line is still used if it reaches at least this far beyond NEAR_CM; the
# heading is then measured up to the highest visible point instead of FAR_CM.
PARTIAL_MIN_CM = 2.0

# ---- Traffic light and reverse alignment ----
STOP_ROW = 0.95                 # backup stop: bottom edge of a red/green area in the bottom 5% of the image
# Main stop: the line ends in front of the light after a ~25 cm straight
# (12/03). Stop when the visible end of the line is this close to the lens.
# 12/03 run: floor reflections of the light were taken as the line and made
# red_bot reach the bottom of the image only right at the light.
# [CALIB] Must be more than NEAR_CM + PARTIAL_MIN_CM (8 cm) and at most FAR_CM.
# The car coasts a little after stopping (not measured yet); the body front
# is at the lens since the 12/03 remount, so check where it really stops.
# 12/03: 10 -> 11 cm, stop about 1 cm earlier for safety (light region).
STOP_END_CM = 11.0
# Reverse alignment after the first stop. Off: the TA may remove the wall and
# switch to green as soon as the car stops, so the car aligns by following the
# straight line before the stop instead (docs/RULES.md).
REVERSE_ALIGN = False
ALIGN_BAD_FRAMES = 3            # consecutive implausible frames before reverse alignment gives up

# ---- Centring between the side walls at the light (12/03) ----
# Walls the side ultrasonics can reach exist only next to the light, so the
# car centres with short back-and-forth moves instead of one long reverse:
# reverse a little steering the rear axle towards the centre, then drive
# forward to the line end again, and repeat. This happens before the final
# stop (the TA may switch to green as soon as the car stops).
# Side sensor pins are the existing wiring in racing/fusion/params.py.
# 12/05: alignment dropped by team decision; the car stops at the line end
# and waits for green. --center turns the centring moves back on.
CENTER_ALIGN = False
# Read and log all ultrasonics (left, right, front) every frame, not only near
# the light (12/03: wanted in the log). Costs a few ms per frame.
LOG_SONAR = True
# Corridor at the light: left wall to tape left edge 12.5 cm, right wall to
# tape right edge 14.5 cm (user, ruler, 12/04): the corridor centre is 1 cm
# right of the tape centre. Line-based centring aims there.
CORRIDOR_RIGHT_OF_LINE_CM = 1.0
SIDE_SENSOR_BEHIND_LENS_CM = 3.0  # side sensors 30 mm behind the body front (params.py); lens on the body front (12/03)
# [CALIB] Side sensor bias, cm: (right - left)/2 read with the car placed
# exactly at the corridor centre (measure with a ruler, not on the line: the
# line is only roughly central, 12/03). Corrects unequal sensor mounting;
# 0 until measured.
SIDE_SONAR_BIAS_CM = 0.0
CENTER_SIDE_MAX_CM = 25.0         # [CALIB] a side reading beyond this is not the wall next to the light
CENTER_SIDE_MIN_CM = 2.5          # stop the move if a side gets closer than this
CENTER_TOL_CM = 0.8               # [CALIB] centred when the rear axle is within this of the centre ...
CENTER_HEADING_TOL_DEG = 3.0      # ... and the heading within this
CENTER_TRIES = 3                  # [CALIB] back-and-forth moves at most
# Reverse until the line end is this far ahead of the lens again (stop point
# is ~7-10 cm), i.e. about 4-6 cm back. Log 7c4c5206: reversing at 30 % ran
# at ~60 cm/s and lost the side walls after ~0.45 s, so use distance, not time.
# 12/04 log 70011f27 + video: the car arrives from the left bend with its nose
# ~15 deg to the right of the line and the three moves did not change that:
# each reverse was ~5 cm at steering 0.45 (~3 deg of turn) and the forward
# move steered right again towards the line. Now heading first: a longer
# reverse at up to 0.8 steering against the heading error (rear swings away
# from the near left wall), then a forward move that mainly keeps the heading.
CENTER_BACK_END_CM = 15.0         # [CALIB] 13 -> 15, 12/04
CENTER_BACK_MAX_S = 0.45          # safety limit per reverse (0.35 -> 0.45, 12/04; the car coasts after it)
# Test mode: use a short right-steered reverse with room for the car to coast.
CENTER_RIGHT_BACK_STEER = 0.75    # maximum steering magnitude in the tape-centering trial
CENTER_RIGHT_BACK_STEER_S = 0.12
CENTER_RIGHT_BACK_MIN_S = 0.20     # minimum powered reverse before tape can end the move
CENTER_RIGHT_BACK_MAX_S = 0.35
CENTER_RIGHT_BACK_MIN_SIDE_CM = 4.5
CENTER_RIGHT_BACK_MAX_HEADING_DEG = 15.0  # reject steep features near the light
CENTER_RIGHT_BACK_LINE_CONFIRM = 3  # consecutive usable frames needed to end the reverse
CENTER_TAPE_CONFIRM = 3
CENTER_TAPE_CHECK_S = 0.18        # time to confirm the tape after settling
CENTER_TAPE_START_POSE_AGE_S = 0.50
CENTER_TAPE_APPROACH_LOOKBACK_S = 0.25  # how far before the stop to look for a usable pose
CENTER_FWD_REACQUIRE_S = 0.14      # maximum time since the tape was last seen
CENTER_FWD_REACQUIRE_STEER = 0.22
CENTER_FWD_REACQUIRE_MIN_CM = 7.0  # clearance on the side the car is turning toward
CENTER_HEADING_FIRST_DEG = 5.0    # reverse corrects only the heading while it is off by more than this
CENTER_FWD_K_Y = 0.3              # forward move: lateral gain (line following uses K_Y 0.85)
CENTER_PWM = 34                   # [CALIB] motor % forward in a centring move (34 starts the car from rest at the start line)
CENTER_K_Y = 0.13                 # reverse steering per cm of rear-axle offset (as REVERSE)
CENTER_K_PSI = 4.0                # reverse steering per rad of heading (2.2 -> 4.0, 12/04: 15 deg -> 1.0)
CENTER_STEER_LIMIT = 0.8         # 0.6 -> 0.45 (12/03: swung +2.6 -> -6.9 cm) -> 0.8 (12/04, heading first)
# Forward part of a centring move. 12/03 log 727ea107: full lock (-1.0) swung
# the camera off the line sideways within 0.2 s; it was taken as "passed the
# line end" and the car stopped about 11 cm before the end, still at -12 deg.
CENTER_FWD_STEER_LIMIT = 0.45
# Speed estimate used only to creep to the line end after the line is lost
# sideways (log 727ea107: end 15.2 -> 9.0 cm in 0.19 s at 30 % = 33 cm/s).
CENTER_CREEP_CM_S = 35.0
# [CALIB] Stand still this long before each reverse and each forward move.
# Log 601bb17e: without it the car kept rolling the old way for ~0.15 s
# after every direction change (line end 8.2 -> 6.9 cm while "reversing",
# 8.4 -> 11.4 cm while "driving forward"), so most of each move went the
# wrong way and the steering made the heading worse (-11 -> -20 deg).
CENTER_PAUSE_S = 0.25
# 12/04 log d7d87796: the car keeps rolling for most of a pause (reverse
# command 0.35 s, then the line end went 10 -> 14 cm during the following
# pause), so the wheels must keep the steering of the move the car is still
# coasting in: the reverse steering in the pause after reversing, straight in
# the pause before reversing (was: already the reverse steering while the car
# still rolled forward, which turned it the wrong way).
# Heading is only taken from frames whose visible line reaches at least this
# far (cm ahead of the lens). Closer to the line end the line is a few cm long
# and the heading jumped from -15 to +10 deg (same log), which reversed the
# reverse steering.
CENTER_PSI_MIN_END_CM = 12.0
# Re-approach (12/04, log 78ff40da + video + ruler). The heading-first
# reverse straightened the car (~25 deg -> ~5 deg), but the left side touched
# the short wall (right gap 16.5 cm): a car that is straightened in place ends
# up where its rear axle was, and the rear axle arrives ~21*sin(25 deg) = 9 cm
# inside (left of) the line after the left bend. The forward move then could
# not see the line (camera ~7 cm off, near row only ~+-3.3 cm wide).
# So after the heading-first reverse, keep reversing straight, then follow the
# line again (normal line controller) over the straight so the rear axle
# trails in behind the camera, and arrive again. Space behind the stop is free
# (user, 12/04).
REAPPROACH = True
REAPPROACH_BACK_S = 0.30          # [CALIB] straight reverse after the heading-first reverse (estimate: ~10-15 cm more)
REAPPROACH_KICK_S = 0.30          # first part of the re-approach at CENTER_PWM (30 % may not start from rest)
REAPPROACH_SEEK_STEER = 0.3       # [CALIB] line not visible yet: turn this much towards where it was
REAPPROACH_LOST_MAX_S = 0.6       # line not found this long in the re-approach: stop (final)
REAPPROACH_TRIES = 2              # [CALIB] re-approaches at most
REAPPROACH_TOL_CM = 2.0           # [CALIB] good enough: rear axle within this of the line ...
REAPPROACH_HEADING_TOL_DEG = 6.0  # ... and the heading within this
# [CALIB] Extra forward drive after the final stop decision (the car is still
# moving then). 12/03: the car stopped a little short of the light; 3-5 cm
# more was wanted. 0.12 s at ~33 cm/s is about 4 cm. 0 turns it off.
# 12/03 later: turned off again (not wanted), the stop is set by STOP_END_CM.
FINAL_ADVANCE_S = 0.0
FINAL_ADVANCE_PWM = 34
SONAR_MAX_AGE_S = 0.15
LIGHT_MIN_FRAC = 0.001          # area of one connected colour region
LIGHT_CONFIRM = 2
STOP_SETTLE_S = 0.30
# Safer GO (12/04). Since the near-level remount the camera sees the whole
# room, and any green thing in it (chair, shirt, door sign) used to count as
# the green light. Now, at the final stop, green only starts the car if
#   1. red is not seen in the same frame (as before),
#   2. it is new: not where green was already seen while the light was red
#      (that is background), and
#   3. it is where red was seen (red pixels grown by GREEN_NEAR_PX) for
#      GO_CONFIRM frames in a row, or, anywhere else, without a break for
#      GREEN_ELSEWHERE_S (in case the green lamp sits further from the red one).
GO_CONFIRM = 4                   # [CALIB] frames (~0.13 s at 30 fps)
GREEN_NEAR_PX = 25               # [CALIB] processed-image px (320x240) around red pixels
GREEN_ELSEWHERE_S = 1.0          # [CALIB] new green away from the red light: GO after this long
GREEN_BG_OVERLAP = 0.5           # region counted as background above this overlap share
_NEAR_KERNEL = np.ones((2 * GREEN_NEAR_PX + 1, 2 * GREEN_NEAR_PX + 1), np.uint8)
_BG_KERNEL = np.ones((5, 5), np.uint8)
TRACK_WIDTH_CM = 35.0

# Measure horizontally with the car on level ground. Replace None with cm values.
VEHICLE_WIDTH_CM = 15.0           # widest part of the car, including wheels (measured 12/02)
# 12/03 remount: lens moved 3 cm back onto the body front, so the 12/02
# values (24.0 / 28.0, lens 3 cm ahead of the body front) are reduced by 3 cm.
LENS_TO_REAR_AXLE_CM = 21.0        # lens to centre of rear axle
LENS_TO_REAR_BUMPER_CM = 25.0      # lens to rearmost part of the car
LENS_TO_FRONT_BUMPER_CM = 5.1      # distance forward of lens, 0 if lens is foremost (front ultrasonic is 5.1 cm ahead of the body front)

WALL_MARGIN_CM = 2.0
REAR_ERROR_TOL_CM = 0.5
HEADING_TOL_DEG = 3.0
ALIGN_CONFIRM = 3
REVERSE_LIMIT_S = 1.0
REVERSE_STEER_LIMIT = 0.45
REVERSE_PWM = 30.0
GO_DRIVE_S = 1.0

# ---- Camera ----
FRAME_US = 33333                 # lock frame time (30 fps) so auto exposure cannot slow the loop in dark spots

# ---- Safety ----
MAX_RUN_S = 60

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

    def largest_region(mask):
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            mask.astype(np.uint8), connectivity=8)
        if count < 2:
            return 0.0, -1.0, None
        index = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        _, y, width, height, area = stats[index]
        if width < 3 or height < 2:
            return 0.0, -1.0, None
        return area / mask.size, (y + height - 1) / (mask.shape[0] - 1), labels == index

    red_area, red_bottom, _ = largest_region(red)
    green_area, green_bottom, green_region = largest_region(green)
    return {
        "red": red_area, "green": green_area,
        "red_bot": red_bottom, "green_bot": green_bottom,
        "color_mask": (red | green).astype(np.uint8),
        "red_mask": red.astype(np.uint8),        # all red pixels
        "green_mask": green.astype(np.uint8),    # all green pixels
        "green_region": green_region,            # largest green region (bool) or None
    }


class GroundView:
    def __init__(self, args):
        self.height = args.height_cm
        self.offset = args.camera_x_cm
        self.yaw_tan = math.tan(math.radians(getattr(args, "camera_yaw_deg", 0.0)))
        self.near = args.near_cm
        self.far = args.far_cm
        pitch = math.radians(args.tilt_deg)
        self.sin_pitch, self.cos_pitch = math.sin(pitch), math.cos(pitch)
        self.cx, self.cy = (PROC_W - 1) / 2, (PROC_H - 1) / 2
        self.focal = (PROC_H / 2) / math.tan(math.radians(args.vfov_deg) / 2)
        self.near_row = self.row_at(self.near)
        self.far_row = self.row_at(self.far)
        self.min_top_row = self.row_at(min(self.near + PARTIAL_MIN_CM, self.far))
        if not 2 <= self.far_row < self.near_row - 6 or self.near_row > PROC_H - 3:
            raise ValueError("Near/far rows are outside the image or too close together. "
                             "Adjust --near-cm, --far-cm or camera geometry.")
        self.top = max(0, math.floor(self.far_row) - 3)
        self.bottom = min(PROC_H - 1, math.ceil(self.near_row) + 3)

    def depth_at(self, distance):
        return distance * self.cos_pitch + self.height * self.sin_pitch

    def row_at(self, distance):
        down = self.height * self.cos_pitch - distance * self.sin_pitch
        return self.cy + self.focal * down / self.depth_at(distance)

    def distance_at(self, rows):
        down_per_depth = (rows - self.cy) / self.focal
        return self.height * (self.cos_pitch - down_per_depth * self.sin_pitch) / (
            self.sin_pitch + down_per_depth * self.cos_pitch)

    def lateral_at(self, column, distance):
        # Small-angle yaw correction: a camera turned right sees the line further left.
        return (self.offset + (column - self.cx) * self.depth_at(distance) / self.focal
                + distance * self.yaw_tan)


def detect_line(small, view, color_mask=None, min_contrast=None):
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    region = gray[view.top:view.bottom + 1]
    otsu, _ = cv2.threshold(region, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    median = float(np.median(region))
    if min_contrast is None:
        min_contrast = MIN_CONTRAST
    bright = region >= otsu
    separation = (float(region[bright].mean()) - float(region[~bright].mean())
                  if bright.any() and (~bright).any() else 0.0)
    threshold = float(otsu) if separation >= min_contrast else 256.0   # 256: nothing passes
    mask = ((gray >= threshold) & (hsv[..., 1] <= SAT_MAX)).astype(np.uint8)
    mask[:view.top] = 0
    mask[view.bottom + 1:] = 0
    if color_mask is not None and color_mask.any():
        mask[cv2.dilate(color_mask, np.ones((5, 5), np.uint8)) > 0] = 0

    # "why": reason the largest bright region was not used (for the log).
    out = {"found": False, "mask": mask, "threshold": float(threshold), "median": median,
           "why": ("low contrast" if threshold > 255 else "no bright pixels") if not mask.any() else ""}
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)

    def reject(reason):
        if not out["why"]:
            out["why"] = reason

    for k in np.argsort(stats[1:, cv2.CC_STAT_AREA])[::-1] + 1:
        if stats[k, cv2.CC_STAT_HEIGHT] < view.near_row - view.min_top_row - 4:
            reject(f"too short ({stats[k, cv2.CC_STAT_HEIGHT]} px)")
            continue
        component = labels == k
        widths = component.sum(axis=1)
        rows = np.flatnonzero(widths >= 2)
        # Rows where the line is cut by the image side give a biased centre.
        inner = rows[~(component[rows, 0] | component[rows, PROC_W - 1])]
        if (len(rows) < 6 or len(inner) == 0 or inner[0] > view.min_top_row
                or rows[-1] < view.near_row - 2):
            reject("misses near row" if len(rows) and rows[-1] < view.near_row - 2
                   else "cut by image side")
            continue
        # Far point: the far look-ahead row, or (line leaving the image at the
        # side in a sharp bend) the highest row where the line is fully visible.
        if inner[0] <= view.far_row + 2:
            far_row, far_distance = view.far_row, view.far
        else:
            far_row = float(min(inner[0] + 1, view.min_top_row))
            far_distance = float(view.distance_at(far_row))
        # Limit the width check to the interval between the two ground targets.
        # Rows cut by the image side are too narrow, so measure on the others.
        check_rows = rows[(rows >= far_row) & (rows <= view.near_row)]
        full_rows = np.intersect1d(check_rows, inner)
        if len(full_rows):
            check_rows = full_rows
        px_per_cm = view.focal / view.depth_at(view.distance_at(rows))
        ground_width = widths[check_rows] / px_per_cm[np.searchsorted(rows, check_rows)]
        width_cm = float(np.median(ground_width)) if len(ground_width) else 0.0
        if not 0.3 * LINE_WIDTH_CM <= width_cm <= 2.5 * LINE_WIDTH_CM:
            reject(f"width {width_cm:.1f} cm")
            continue
        xs = component[rows] @ np.arange(PROC_W) / widths[rows]
        # Row cut by one image side: the mean of the visible part is pulled
        # towards the image centre (12/03 dry run: tape centre about 2.4 cm
        # right, measured 1.6 cm). Use the visible inner edge and half the
        # measured tape width instead.
        on_left = component[rows, 0]
        on_right = component[rows, PROC_W - 1]
        first = np.argmax(component[rows], axis=1)
        last = PROC_W - 1 - np.argmax(component[rows, ::-1], axis=1)
        half = 0.5 * width_cm * px_per_cm
        xs = np.where(on_left & ~on_right, last - half + 0.5, xs)
        xs = np.where(on_right & ~on_left, first + half - 0.5, xs)
        # Line end: top of the line inside the image (not cut by the image
        # side or by the top of the search band).
        end_cm = None
        if rows[0] == inner[0] and rows[0] > view.top + 1:
            end_cm = float(view.distance_at(rows[0]))
        near_x, far_x = np.interp([view.near_row, far_row], rows, xs)
        near_lateral = view.lateral_at(near_x, view.near)
        far_lateral = view.lateral_at(far_x, far_distance)
        out.update(found=True, why="", mask=component.astype(np.uint8), rows=rows, xs=xs,
                   near_x=near_x, far_x=far_x, far_row=far_row,
                   partial=far_row != view.far_row, end_cm=end_cm, lateral_cm=near_lateral,
                   e_y=float(np.clip(near_lateral / ERROR_SCALE_CM, -1.5, 1.5)),
                   e_psi=math.atan2(far_lateral - near_lateral, far_distance - view.near))
        break
    return out


def estimate_tape_curvature(line, view):
    """Estimate signed ground-plane curvature in cm^-1 from the visible tape."""
    rows, columns = line["rows"], line["xs"]
    x = view.distance_at(rows)
    mask = line["mask"]
    usable = ((x >= view.near) & (x <= view.far)
              & ~mask[rows, 0].astype(bool) & ~mask[rows, -1].astype(bool))
    x = x[usable]
    if x.size < 8 or np.ptp(x) < 5.0:
        return None
    y = view.lateral_at(columns[usable], x)
    x = x - np.mean(x)
    a, b, c = np.polyfit(x, y, 2)
    residual = y - ((a * x + b) * x + c)
    kappa = float(2 * a / (1 + b * b) ** 1.5)
    if not math.isfinite(kappa) or abs(kappa) > 0.08 or np.std(residual) > 0.20:
        return None
    return kappa


# =====================================================================
# 3. Controller
# =====================================================================

class LineController:
    def __init__(self, k_y=K_Y, k_psi=K_PSI, k_d=K_D, heading_delay_s=HEADING_DELAY_S,
                 max_steer_rate=MAX_STEER_RATE, curve_outside_cm=CURVE_OUTSIDE_CM,
                 approach_right_cm=0.0):
        self.k_y, self.k_psi, self.k_d = k_y, k_psi, k_d
        self.approach_right_cm = approach_right_cm
        self.heading_delay_s = heading_delay_s
        self.max_steer_rate = max_steer_rate
        self.curve_outside_cm = curve_outside_cm
        self.reset()

    def reset(self, keep_curve=False):
        self.prev_e_y = None
        self.t = 0.0
        self.headings = []               # (time, e_psi), oldest first
        self.prev_steer = 0.0            # the main loop steers straight while the line is lost
        self.target_cm = 0.0             # last wanted line position (for the log)
        self.curve_entry_samples = []
        self.curve_exit_frames = 0
        if not keep_curve:
            self.locked_curvature = None
            self.locked_adjustment_cm = 0.0
            self.curve_adjustment_cm = 0.0
        self.raw_steer = 0.0             # last command before the rate limit (for the log)

    def delayed_heading(self, e_psi, dt):
        """Heading measured heading_delay_s ago (the oldest one until enough history)."""
        self.t += max(dt, 0.0)
        self.headings.append((self.t, e_psi))
        cutoff = self.t - self.heading_delay_s
        while len(self.headings) > 1 and self.headings[1][0] <= cutoff:
            self.headings.pop(0)
        return self.headings[0][1]

    def wants_curve_sample(self, e_psi):
        return self.locked_curvature is None and abs(math.degrees(e_psi)) >= CURVE_ENTRY_HEADING_DEG

    def update_curve(self, e_psi, curvature):
        heading_deg = math.degrees(e_psi)
        if self.locked_curvature is not None:
            straight = abs(heading_deg) <= CURVE_EXIT_HEADING_DEG
            other_turn = abs(heading_deg) >= CURVE_ENTRY_HEADING_DEG and e_psi * self.locked_curvature < 0
            self.curve_exit_frames = self.curve_exit_frames + 1 if straight or other_turn else 0
            if self.curve_exit_frames >= CURVE_EXIT_CONFIRM:
                self.locked_curvature = None
                self.locked_adjustment_cm = 0.0
            return

        if (not self.wants_curve_sample(e_psi) or curvature is None
                or abs(curvature) < CURVE_ENTRY_MIN_KAPPA or curvature * e_psi <= 0):
            self.curve_entry_samples.clear()
            return
        if self.curve_entry_samples and self.curve_entry_samples[-1] * curvature < 0:
            self.curve_entry_samples.clear()
        self.curve_entry_samples.append(curvature)
        if len(self.curve_entry_samples) >= CURVE_ENTRY_CONFIRM:
            self.locked_curvature = float(np.median(self.curve_entry_samples))
            bend = float(np.clip(self.locked_curvature / CURVE_PREVIEW_FULL_KAPPA, -1.0, 1.0))
            preview_cm = 0.5 * self.curve_outside_cm * (bend - self.prev_steer)
            self.locked_adjustment_cm = float(np.clip(preview_cm, -CURVE_PREVIEW_MAX_ADJUST_CM,
                                                     CURVE_PREVIEW_MAX_ADJUST_CM))
            self.curve_entry_samples.clear()
            self.curve_exit_frames = 0

    def update(self, e_y, e_psi, dt, curvature=None):
        self.update_curve(e_psi, curvature)
        if self.locked_curvature is None:
            self.curve_adjustment_cm = 0.0
        else:
            sample_dt = max(dt, 0.0)
            alpha = sample_dt / (CURVE_PREVIEW_FILTER_S + sample_dt)
            self.curve_adjustment_cm += alpha * (self.locked_adjustment_cm - self.curve_adjustment_cm)
        target = self.curve_outside_cm * self.prev_steer + self.curve_adjustment_cm - self.approach_right_cm
        self.target_cm = float(np.clip(target, -TARGET_MAX_CM, TARGET_MAX_CM))
        e_y = float(np.clip(e_y - self.target_cm / ERROR_SCALE_CM, -1.5, 1.5))
        d = 0.0 if self.prev_e_y is None or dt <= 0 else (e_y - self.prev_e_y) / dt
        self.prev_e_y = e_y
        steer = self.k_y * e_y + self.k_psi * self.delayed_heading(e_psi, dt) + self.k_d * d
        steer = float(np.clip(steer, -1.0, 1.0))
        self.raw_steer = steer
        if self.max_steer_rate > 0:
            step = self.max_steer_rate * max(dt, 0.0)
            steer = float(np.clip(steer, self.prev_steer - step, self.prev_steer + step))
        self.prev_steer = steer
        return steer


class LostLineSearch:
    """After losing the line, keep turning towards the side where it was last going."""

    def __init__(self, turn_s=LOST_TURN_S, edge_cm=None):
        self.turn_s = turn_s
        self.edge_cm = edge_cm           # None = always prefer the heading sign
        self.direction = 0.0             # +1 = right, -1 = left, 0 = do not search
        self.lost_at = None

    def seen(self, line, target_cm=0.0):
        """target_cm: where the controller wants the line (an intended offset is not a drift)."""
        heading, lateral = line["e_psi"], line["lateral_cm"]
        if self.edge_cm is not None and abs(lateral) >= self.edge_cm:
            # The line left the image through this side (e.g. after cutting a corner).
            self.direction = math.copysign(1.0, lateral)
        elif abs(heading) >= math.radians(LOST_MIN_HEADING_DEG):
            self.direction = math.copysign(1.0, heading)
        elif abs(lateral - target_cm) >= LOST_MIN_LATERAL_CM:
            self.direction = math.copysign(1.0, lateral - target_cm)
        else:
            self.direction = 0.0
        self.lost_at = None

    def steer(self, now, line_near=False):
        """Steering to search with, or None to stop.

        line_near: the line is visible again but not usable yet (cut by the
        image side); the search then continues up to LOST_MAX_S.
        """
        if self.lost_at is None:
            self.lost_at = now
        limit = max(self.turn_s, LOST_MAX_S) if line_near else self.turn_s
        if self.direction == 0.0 or now - self.lost_at >= limit:
            self.direction = 0.0         # give up until the line is seen again
            return None
        return self.direction


def speed_for(steer):
    return SPEED_STRAIGHT - (SPEED_STRAIGHT - SPEED_CURVE) * min(abs(steer), 1.0)

# =====================================================================
# 4. Hardware (GPIO is not imported in dry mode)
# =====================================================================

class Car:
    def __init__(self, dry, center=SERVO_CENTER, steer_range=STEER_RANGE):
        self.dry = dry
        self.center, self.steer_range = center, steer_range
        self.angle = None
        self.speed = 0.0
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

    def steer(self, steer):
        angle = self.center + STEER_DIR * self.steer_range * steer
        angle = max(SERVO_LIMIT[0], min(SERVO_LIMIT[1], angle))
        if self.angle is not None and abs(angle - self.angle) < SERVO_DEADBAND:
            return self.angle
        self.angle = angle
        if not self.dry:
            # same conversion as Lab 9 set_servo_angle(), applied immediately without sleep(0.1)
            duty = SERVO_MIN_DUTY + angle * (SERVO_MAX_DUTY - SERVO_MIN_DUTY) / 180.0
            self.servo.ChangeDutyCycle(duty)
        return angle

    def drive(self, speed):
        self.speed = float(np.clip(speed, -100, 100))
        if self.dry:
            return
        if self.speed:
            self.GPIO.output(DIR_PIN, self.GPIO.HIGH if self.speed > 0 else self.GPIO.LOW)
        self.motor.ChangeDutyCycle(abs(self.speed))

    def close(self):
        if self.dry:
            return
        self.motor.ChangeDutyCycle(0)
        self.motor.stop()
        self.servo.stop()
        # Drop the PWM objects before cleanup: their __del__ calls stop() again,
        # which raised "unknown handle" after cleanup on the Pi (lgpio).
        self.motor = self.servo = None
        self.GPIO.cleanup()

# =====================================================================
# 5. Image input (Pi camera / image folder)
# =====================================================================

class PiCam:
    def __init__(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_preview_configuration(
            main={"size": (640, 480), "format": "RGB888"},     # BGR array for OpenCV
            controls={"FrameDurationLimits": (FRAME_US, FRAME_US)}))
        self.cam.start()
        time.sleep(0.5)                                       # let exposure settle

    def read(self):
        return self.cam.capture_array("main")

    def close(self):
        self.cam.stop()
        self.cam.close()


class ImageFolder:
    def __init__(self, folder):
        exts = {".png", ".jpg", ".jpeg"}
        self.files = sorted(p for p in Path(folder).iterdir() if p.suffix.lower() in exts)
        self.i = 0
        self.name = ""

    def read(self):
        while self.i < len(self.files):
            f = self.files[self.i]
            self.i += 1
            img = cv2.imdecode(np.fromfile(str(f), np.uint8), cv2.IMREAD_COLOR)  # handles non-ASCII paths
            if img is not None:
                self.name = f.name
                return img
        return None

    def close(self):
        pass

# =====================================================================
# 6. Debug image
# =====================================================================

def annotate(small, line, light, view, state, steer, angle, speed):
    vis = small.copy()
    vis[line["mask"] > 0] = (255, 0, 255)
    for distance, row in [(view.near, view.near_row), (view.far, view.far_row)]:
        y = round(row)
        centre = round(view.cx - view.offset * view.focal / view.depth_at(distance))
        cv2.line(vis, (0, y), (PROC_W - 1, y), (0, 255, 255), 1)
        cv2.circle(vis, (centre, y), 4, (0, 255, 255), 1)
    if line["found"]:
        for x, y in [(line["near_x"], view.near_row), (line["far_x"], line["far_row"])]:
            cv2.circle(vis, (round(x), round(y)), 4, (0, 255, 0), -1)
        txt = f"x={line['lateral_cm']:+.1f} cm  heading={math.degrees(line['e_psi']):+.1f} deg"
        if line.get("end_cm") is not None:
            txt += f"  end={line['end_cm']:.1f} cm"
    else:
        txt = f"no line: {line.get('why', '')} (thr {line.get('threshold', 0):.0f}, floor {line.get('median', 0):.0f})"
    s = 2
    vis = cv2.resize(vis, (PROC_W * s, PROC_H * s), interpolation=cv2.INTER_NEAREST)
    if light["stop_row"] is not None:
        stop_y = round(light["stop_row"] * (PROC_H - 1)) * s
        cv2.line(vis, (0, stop_y), (PROC_W * s - 1, stop_y), (0, 165, 255), 2)
    lines = [f"{state}  steer={steer:+.2f} angle={angle:.0f} speed={speed:.0f}", txt,
             f"red={light['red']:.3f}({light['red_bot']:.2f}) "
             f"green={light['green']:.3f}({light['green_bot']:.2f})"]
    cv2.rectangle(vis, (0, 0), (PROC_W * s, 8 + 24 * len(lines)), (0, 0, 0), -1)
    for i, t in enumerate(lines):
        cv2.putText(vis, t, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    return vis

class SideSonar:
    """Ultrasonic distances (cm): left/right for centring at the light, plus
    the front sensor (if its pins are set) for the log.

    Uses racing/fusion/sonar.py and the pins in racing/fusion/params.py.
    Reads one sensor per call so the camera loop is not slowed down much.
    """

    def __init__(self):
        import RPi.GPIO as GPIO
        from racing.fusion.params import HardwareParams
        from racing.fusion.sonar import UltrasonicReader
        GPIO.setmode(GPIO.BCM)
        hw = HardwareParams()
        pins = {"left": hw.left_pins, "right": hw.right_pins}
        if any(pin is None for pair in pins.values() for pin in pair):
            raise ValueError("side ultrasonic pins are not set in racing/fusion/params.py")
        if None not in hw.front_pins:
            pins["front"] = hw.front_pins
        self.reader = UltrasonicReader(GPIO, pins, hw, max_range_m=1.0)
        self.names = tuple(pins)
        self.turn = 0
        self.cm = {name: None for name in self.names}
        self.at = {name: -1e9 for name in self.names}

    def poll(self, names=None):
        """Read the next sensor of ``names`` (default: all, in turn)."""
        from racing.interfaces import RangeStatus
        names = [n for n in (names or self.names) if n in self.names]
        name = names[self.turn % len(names)]
        self.turn += 1
        sample = self.reader.read(name)
        ok = sample.status == RangeStatus.OK
        self.cm[name] = sample.distance_m * 100 if ok else None
        self.at[name] = time.monotonic()

    def fresh(self, names=("left", "right")):
        now = time.monotonic()
        return {name: (self.cm.get(name) if now - self.at.get(name, -1e9) <= SONAR_MAX_AGE_S else None)
                for name in names}

    def latest(self):
        """Last reading of every sensor and its age (for the log)."""
        now = time.monotonic()
        return {name: (self.cm[name], now - self.at[name]) for name in self.names}

    def close(self):
        self.reader.close()


def side_wall_too_close(sides, min_cm):
    return sides is not None and any(d is not None and d < min_cm for d in sides.values())


def wall_centre_cm(sides):
    """Corridor centre relative to the side sensors, + = to the right; None without both walls."""
    if sides is None:
        return None
    left, right = sides.get("left"), sides.get("right")
    if left is None or right is None or max(left, right) > CENTER_SIDE_MAX_CM:
        return None
    return (right - left) / 2 - SIDE_SONAR_BIAS_CM

# =====================================================================
# 7. Stop (centre between the walls first), then wait for green
# =====================================================================

class FinishAlignment:
    def __init__(self, args, view):
        self.args = args
        self.view = view
        self.state = "FOLLOW"
        self.since = 0.0
        self.red_ready = self.green_ready = self.green_seen = self.aligned = 0
        self.end_ready = self.bad = 0
        # Safer GO (see GO_CONFIRM): where red was seen, and where green was
        # already seen while red was on (background), both in processed px.
        self.red_zone = self.green_bg = None
        self.zone_stopped = False
        self.zone_reset = False
        self.go_frames = 0
        self.green_far_since = None
        self.go_why = ""
        self.rear_error = self.clearance = None
        self.tries = self.no_wall = 0
        self.back_s = 0.0
        self.back_started_at = self.fwd_started_at = None
        self.back_line_ready = 0
        self.seen_fwd = False
        self.last_end = None             # line end (cm) when the line was last seen in CENTER_FWD
        self.creep_s = None              # blind creep time left after losing the line sideways
        self.fwd_line_hint = None        # last tape timestamp and body offset in CENTER_FWD
        self.tape_pose = self.tape_reverse_pose = None
        self.tape_aligned_frames = 0
        self.tape_reverse_steer = 0.0
        self.psi = 0.0                   # last camera heading (rad)
        self.centre_rear = None          # corridor (or line) centre at the rear axle, cm, + = right
        self.has_sonar = False
        self.seek_dir = 0.0              # re-approach: side the line is on (+1 = right)
        self.reap_lost = None            # re-approach: time the line was lost

    def wants_sonar(self, line):
        return self.state.startswith("CENTER") or (
            self.state == "FOLLOW" and line["found"] and line.get("end_cm") is not None)

    def _centre(self, line, sides):
        """Update heading and the centre offset at the rear axle; return (centre_rear, source)."""
        end = line.get("end_cm")
        if line["found"] and (end is None or end >= CENTER_PSI_MIN_END_CM):
            self.psi = line["e_psi"]
        slope = math.tan(self.psi)
        wall = wall_centre_cm(sides)
        if wall is not None:
            back = self.args.lens_to_rear_axle_cm - SIDE_SENSOR_BEHIND_LENS_CM
            self.centre_rear = wall - slope * back
            return self.centre_rear, "wall"
        if line["found"]:
            at_lens = line["lateral_cm"] - slope * self.view.near
            self.centre_rear = (at_lens - slope * self.args.lens_to_rear_axle_cm
                                + CORRIDOR_RIGHT_OF_LINE_CM)
            return self.centre_rear, "line"
        return None, None

    def _centred(self):
        return (self.centre_rear is not None and abs(self.centre_rear) <= CENTER_TOL_CM
                and abs(math.degrees(self.psi)) <= CENTER_HEADING_TOL_DEG)

    def _good_enough(self):
        return (self.centre_rear is not None and abs(self.centre_rear) <= REAPPROACH_TOL_CM
                and abs(math.degrees(self.psi)) <= REAPPROACH_HEADING_TOL_DEG)

    def _arrive(self, now):
        """At the line end: centre with another move, or stop for good."""
        self.end_ready = self.back_line_ready = 0
        self.back_started_at = self.fwd_started_at = None
        if self.args.center_right_back:
            self.state, self.since = "CENTER_TAPE_CHECK", now
            self.tape_aligned_frames = 0
            return
        if self.args.center and self.has_sonar and self.args.reapproach:
            if not self._good_enough() and self.tries < REAPPROACH_TRIES:
                self.tries += 1
                self.state, self.since, self.no_wall = "CENTER_BACK", now, 0
                # The line is on this side of the rear axle (+ = right): look
                # for it there if it is out of view after reversing.
                self.seek_dir = (math.copysign(1.0, self.centre_rear)
                                 if self.centre_rear else 0.0)
                print(f"[{now:5.2f}s] re-approach {self.tries}: rear offset "
                      f"{self.centre_rear if self.centre_rear is not None else float('nan'):+.1f} cm, "
                      f"heading {math.degrees(self.psi):+.1f} deg")
            else:
                self._final(now)
            return
        if self.args.center and self.has_sonar and not self._centred() and self.tries < CENTER_TRIES:
            self.tries += 1
            self.state, self.since, self.no_wall = "CENTER_BACK", now, 0
            print(f"[{now:5.2f}s] centring move {self.tries}: rear offset "
                  f"{self.centre_rear if self.centre_rear is not None else float('nan'):+.1f} cm, "
                  f"heading {math.degrees(self.psi):+.1f} deg")
        else:
            self._final(now)

    def _observe_tape_pose(self, now, line):
        self.tape_pose = None
        if not line["found"]:
            return
        heading = line["e_psi"]
        end = line.get("end_cm")
        if abs(math.degrees(heading)) > CENTER_RIGHT_BACK_MAX_HEADING_DEG or (
                end is not None and end < self.view.near + PARTIAL_MIN_CM + 0.5):
            return
        look_back = self.view.near + self.args.lens_to_body_center_cm
        offset = line["lateral_cm"] - math.tan(heading) * look_back
        self.tape_pose = (offset, heading)
        # The short strip at the light can flip the heading and the projected
        # offset. Use a longer view before the stop or after the car settles.
        if ((end is None or end >= CENTER_PSI_MIN_END_CM)
                and (self.state == "FOLLOW" or (
                    self.state == "CENTER_TAPE_CHECK" and now - self.since >= CENTER_PAUSE_S))):
            self.tape_reverse_pose = (now, offset, heading)

    def _tape_is_centered(self):
        return (self.tape_pose is not None and abs(self.tape_pose[0]) <= CENTER_TOL_CM
                and abs(math.degrees(self.tape_pose[1])) <= CENTER_HEADING_TOL_DEG)

    def _tape_abort(self, now, reason):
        print(f"[{now:5.2f}s] tape centring stopped: {reason}")
        self.state = "ALIGN_ABORT"
        return 0.0, 0.0

    def _check_tape_center(self, now, sides):
        elapsed = now - self.since
        if elapsed < CENTER_PAUSE_S:
            return 0.0, 0.0
        if side_wall_too_close(sides, CENTER_RIGHT_BACK_MIN_SIDE_CM):
            return self._tape_abort(now, "side wall too close")
        self.tape_aligned_frames = self.tape_aligned_frames + 1 if self._tape_is_centered() else 0
        if self.tape_aligned_frames >= CENTER_TAPE_CONFIRM:
            offset, heading = self.tape_pose
            print(f"[{now:5.2f}s] tape centred: body offset {offset:+.2f} cm, "
                  f"heading {math.degrees(heading):+.1f} deg")
            self.state, self.since = "SETTLE", now
            return 0.0, 0.0
        if elapsed < CENTER_PAUSE_S + CENTER_TAPE_CHECK_S or self.tape_aligned_frames:
            return 0.0, 0.0
        if self.tries >= CENTER_TRIES:
            return self._tape_abort(now, "body position or heading is still outside tolerance")
        if not self.has_sonar or not sides or any(sides.get(k) is None for k in ("left", "right")):
            return self._tape_abort(now, "side clearance is unavailable")
        if self.tape_reverse_pose is None:
            return self._tape_abort(now, "no usable tape pose for reverse steering")
        measured_at, offset, heading = self.tape_reverse_pose
        from_approach = measured_at < self.since
        if from_approach:
            fresh = (self.tries == 0 and self.since - measured_at <= CENTER_TAPE_APPROACH_LOOKBACK_S
                     and elapsed <= CENTER_TAPE_START_POSE_AGE_S)
        else:
            fresh = (measured_at >= self.since + CENTER_PAUSE_S
                     and now - measured_at <= CENTER_TAPE_START_POSE_AGE_S)
        if not fresh:
            return self._tape_abort(now, "usable tape pose for reverse steering is stale")
        if abs(offset) <= CENTER_TOL_CM and abs(math.degrees(heading)) <= CENTER_HEADING_TOL_DEG:
            return self._tape_abort(now, "the camera could not confirm the centered position")

        # When reversing, steer opposite to the desired motion of the nose.
        if abs(math.degrees(heading)) > CENTER_HEADING_TOL_DEG:
            steer = -CENTER_K_PSI * heading
        else:
            steer = -CENTER_K_Y * offset
        self.tape_reverse_steer = float(np.clip(steer, -CENTER_RIGHT_BACK_STEER, CENTER_RIGHT_BACK_STEER))
        pose_source = "approach" if from_approach else "settled"
        print(f"[{now:5.2f}s] tape reverse using {pose_source} pose at {measured_at:.3f} s, "
              f"body offset {offset:+.2f} cm, heading {math.degrees(heading):+.1f} deg, "
              f"steer {self.tape_reverse_steer:+.3f}")
        self.tries += 1
        # The car has already settled. Keep just the steering pre-position time.
        self.state, self.since = "CENTER_BACK", now - CENTER_PAUSE_S
        return self.tape_reverse_steer, 0.0

    def _back_steer(self):
        if self.args.center_right_back:
            return self.tape_reverse_steer
        steer = -CENTER_K_PSI * self.psi
        if self.centre_rear is not None and abs(math.degrees(self.psi)) <= CENTER_HEADING_FIRST_DEG:
            # Add rear-axle centring once the heading is close.
            steer += CENTER_K_Y * self.centre_rear
        return float(np.clip(steer, -CENTER_STEER_LIMIT, CENTER_STEER_LIMIT))

    def _forward_reacquire_steer(self, now, sides):
        """Briefly aim at the last visible tape if that side still has clearance."""
        if self.fwd_line_hint is None or sides is None:
            return None
        seen_at, lateral_cm = self.fwd_line_hint
        if now - seen_at > CENTER_FWD_REACQUIRE_S or abs(lateral_cm) < 0.5:
            return None
        clearance = sides.get("right" if lateral_cm > 0 else "left")
        if clearance is None or not CENTER_FWD_REACQUIRE_MIN_CM <= clearance <= CENTER_SIDE_MAX_CM:
            return None
        return math.copysign(CENTER_FWD_REACQUIRE_STEER, lateral_cm)

    def _center_forward(self, now, steer):
        if self.args.center_right_back and self.fwd_started_at is None:
            self.fwd_started_at = now
        return steer, CENTER_PWM

    def _light_zones(self, now, light, red_seen, green_seen):
        """Remember where the red light is and which green is background; count GO frames."""
        stopped = self.state == "WAIT_GREEN"
        if stopped != self.zone_stopped:
            # Entered (or left) the final stop: the next red starts a new zone
            # (until then the zone from the approach is kept).
            self.zone_stopped, self.zone_reset = stopped, True
            self.green_bg = None
        red_mask = light.get("red_mask")
        if red_seen and red_mask is not None:
            grown = cv2.dilate(red_mask, _NEAR_KERNEL) > 0
            if stopped and not self.zone_reset and self.red_zone is not None:
                self.red_zone |= grown          # car stands still: collect every red frame
            else:
                self.red_zone = grown           # moving: only the latest position counts
            self.zone_reset = False
            green_mask = light.get("green_mask")
            if stopped and green_mask is not None and green_mask.any():
                seen = cv2.dilate(green_mask, _BG_KERNEL) > 0
                self.green_bg = seen if self.green_bg is None else (self.green_bg | seen)

        region = light.get("green_region")
        new = near = False
        if stopped and green_seen and region is not None:
            size = int(region.sum())
            new = size > 0 and (self.green_bg is None
                                or (region & self.green_bg).sum() <= GREEN_BG_OVERLAP * size)
            near = new and self.red_zone is not None and bool((region & self.red_zone).any())
            if not new and self.go_why != "background":
                print(f"[{now:5.2f}s] green ignored: it was there while the light was red")
                self.go_why = "background"
        self.go_frames = self.go_frames + 1 if near else 0
        if new and not near:
            self.green_far_since = self.green_far_since if self.green_far_since is not None else now
        else:
            self.green_far_since = None
        if near:
            self.go_why = f"new green where the red light was, {self.go_frames} frames"
        elif new:
            self.go_why = f"new green away from the red light for {now - self.green_far_since:.2f} s"

    def _final(self, now):
        """Final stop decided: drive the extra distance first, then settle."""
        if FINAL_ADVANCE_S > 0:
            print(f"[{now:5.2f}s] final stop: {FINAL_ADVANCE_S:.2f} s more forward")
            self.state, self.since = "ADVANCE", now
        else:
            self.state, self.since = "SETTLE", now

    def update(self, now, light, line, sides=None):
        args = self.args
        if args.center_right_back:
            self._observe_tape_pose(now, line)
        if (args.center_right_back and self.state.startswith("CENTER") and line["found"]
                and abs(math.degrees(line["e_psi"])) > CENTER_RIGHT_BACK_MAX_HEADING_DEG):
            line = {"found": False}
        if self.state == "FOLLOW" or self.state.startswith("CENTER"):
            self._centre(line, sides)
        red_seen = light["red"] >= args.light_min_frac
        green_seen = light["green"] >= args.light_min_frac and not red_seen
        self.red_ready = self.red_ready + 1 if red_seen and light["red_bot"] >= args.stop_row else 0
        self.green_ready = self.green_ready + 1 if green_seen and light["green_bot"] >= args.stop_row else 0
        self.green_seen = self.green_seen + 1 if green_seen else 0
        self._light_zones(now, light, red_seen, green_seen)
        end = line.get("end_cm") if line["found"] else None
        self.end_ready = self.end_ready + 1 if end is not None and end <= args.stop_end_cm else 0

        if self.state == "FOLLOW" and self.end_ready >= LIGHT_CONFIRM:
            self._arrive(now)
        elif self.state == "FOLLOW" and max(self.red_ready, self.green_ready) >= LIGHT_CONFIRM:
            if args.center_right_back:
                self._arrive(now)
            else:
                self._final(now)     # backup: close to the light without a line end

        if self.state == "CENTER_TAPE_CHECK":
            return self._check_tape_center(now, sides)

        if self.state == "CENTER_BACK":
            elapsed = now - self.since - CENTER_PAUSE_S
            if elapsed < 0:
                # Let the car come to rest first. It still rolls forward here,
                # so keep the wheels straight (see CENTER_PSI_MIN_END_CM).
                return 0.0, 0.0
            back_max_s = CENTER_BACK_MAX_S
            if args.center_right_back:
                elapsed -= CENTER_RIGHT_BACK_STEER_S
                if elapsed < 0:
                    return self._back_steer(), 0.0
                elapsed = now - self.back_started_at if self.back_started_at is not None else 0.0
                back_max_s = CENTER_RIGHT_BACK_MAX_S
            wall = wall_centre_cm(sides)
            self.no_wall = 0 if wall is not None else self.no_wall + 1
            min_side_cm = CENTER_RIGHT_BACK_MIN_SIDE_CM if args.center_right_back else CENTER_SIDE_MIN_CM
            too_close = side_wall_too_close(sides, min_side_cm)
            if args.center_right_back:
                # Require a usable line for several frames before driving forward again.
                line_visible = self.tape_pose is not None and (end is None or end >= CENTER_PSI_MIN_END_CM)
                self.back_line_ready = self.back_line_ready + 1 if line_visible else 0
                done = (elapsed >= CENTER_RIGHT_BACK_MIN_S
                        and self.back_line_ready >= CENTER_RIGHT_BACK_LINE_CONFIRM)
                reason = "line reacquired"
            else:
                far_enough = line["found"] and (end is None or end >= args.center_back_end_cm)
                done = far_enough or (line["found"] and self._centred() and elapsed > 0.1)
                reason = "back far enough" if far_enough else "centred"
            if done or too_close or elapsed >= back_max_s:
                if too_close:
                    reason = "wall too close"
                elif not done:
                    reason = "time limit"
                print(f"[{now:5.2f}s] reverse done after {elapsed:.2f} s ({reason}), "
                      f"line {'seen' if line['found'] else 'NOT seen'}")
                self.back_s = elapsed
                if args.center_right_back and self.back_started_at is None:
                    self.state = "ALIGN_ABORT"
                    return 0.0, 0.0
                self.seen_fwd = False
                self.last_end = self.creep_s = self.fwd_line_hint = None
                nxt = "CENTER_STRAIGHT" if args.reapproach else "CENTER_FWD"
                self.state, self.since, self.end_ready = nxt, now, 0
                if too_close:
                    self.state = "CENTER_REST" if args.reapproach else nxt
            else:
                if args.center_right_back and self.back_started_at is None:
                    self.back_started_at = now
                return self._back_steer(), -args.reverse_pwm

        if self.state == "CENTER_STRAIGHT":
            # Keep reversing with straight wheels to get room for the re-approach.
            too_close = sides is not None and any(
                d is not None and d < CENTER_SIDE_MIN_CM for d in sides.values())
            if now - self.since < args.reapproach_back_s and not too_close:
                return 0.0, -args.reverse_pwm
            print(f"[{now:5.2f}s] straight reverse done after {now - self.since:.2f} s"
                  f"{' (wall too close)' if too_close else ''}")
            self.state, self.since = "CENTER_REST", now

        if self.state == "CENTER_REST":
            if now - self.since < CENTER_PAUSE_S:
                return 0.0, 0.0          # still rolling backwards: wheels straight
            self.state, self.since, self.end_ready = "CENTER_REAPPROACH", now, 0
            self.reap_lost = None
            self.seen_fwd = False
            self.last_end = None

        if self.state == "CENTER_REAPPROACH":
            if self.end_ready >= LIGHT_CONFIRM:
                self._arrive(now)
            elif max(self.red_ready, self.green_ready) >= LIGHT_CONFIRM:
                self._final(now)         # backup, as in FOLLOW
            elif line["found"]:
                self.reap_lost = None
                self.seen_fwd = True
                self.last_end = line.get("end_cm")
                self.seek_dir = math.copysign(1.0, line["lateral_cm"]) if line["lateral_cm"] else self.seek_dir
                # Normal line following (main loop); more power right after the start.
                speed = CENTER_PWM if now - self.since < REAPPROACH_KICK_S else SPEED_CURVE
                return None, speed
            elif self.seen_fwd and self.last_end is not None and self.last_end <= args.stop_end_cm + 3.0:
                # Log a02e0d72: line end at 9.5 cm, then lost sideways; the seek
                # drove on onto the LED panel. The end is here: arrive.
                print(f"[{now:5.2f}s] re-approach: line lost with the end at "
                      f"{self.last_end:.1f} cm: line end reached")
                self._arrive(now)
            else:
                if self.reap_lost is None:
                    self.reap_lost = now
                if now - self.reap_lost >= REAPPROACH_LOST_MAX_S:
                    print(f"[{now:5.2f}s] re-approach: line not found for "
                          f"{REAPPROACH_LOST_MAX_S:.1f} s, final stop here")
                    self._final(now)
                else:
                    return self.seek_dir * REAPPROACH_SEEK_STEER, CENTER_PWM
            if self.state == "CENTER_BACK":
                return 0.0, 0.0          # another re-approach: starts with the pause

        if self.state == "CENTER_FWD":
            if args.center_right_back and self.tape_pose is not None:
                self.fwd_line_hint = (now, self.tape_pose[0])
            elapsed = now - self.since - CENTER_PAUSE_S
            if elapsed < 0:
                self.end_ready = 0
                # The car is still rolling backwards: keep the reverse steering.
                return self._back_steer(), 0.0
            if args.center_right_back:
                if side_wall_too_close(sides, CENTER_RIGHT_BACK_MIN_SIDE_CM):
                    return self._tape_abort(now, "side wall too close")
                if (self._tape_is_centered() or self.end_ready >= LIGHT_CONFIRM
                        or (self.fwd_started_at is not None and now - self.fwd_started_at >= self.back_s)):
                    self._arrive(now)
                    return 0.0, 0.0
                if self.tape_pose is None:
                    steer = self._forward_reacquire_steer(now, sides)
                    if steer is None:
                        return self._tape_abort(now, "no usable tape or clear side for a short recovery")
                else:
                    offset, heading = self.tape_pose
                    steer = CENTER_FWD_K_Y * offset / ERROR_SCALE_CM + args.k_psi * heading
                    steer = float(np.clip(steer, -CENTER_FWD_STEER_LIMIT, CENTER_FWD_STEER_LIMIT))
                return self._center_forward(now, steer)
            if line["found"]:
                self.seen_fwd = True
                self.last_end = line.get("end_cm")
                self.creep_s = None
            if self.end_ready >= LIGHT_CONFIRM or (line["found"] and elapsed >= self.back_s + 0.5):
                self._arrive(now)
            elif not line["found"] and self.seen_fwd and (
                    self.last_end is None
                    or self.last_end > self.view.near + PARTIAL_MIN_CM + 1.5):
                # (Log 601bb17e: lost sideways with the end at 11 cm, which the
                # old "> stop_end + 2" rule took as passing the end. The end
                # itself disappears only once it is closer than about
                # near + PARTIAL_MIN_CM.)
                # Lost sideways, not past the end: creep straight on for the
                # remaining distance to the stop point (if the end was seen).
                if self.creep_s is None:
                    remaining = (self.last_end - args.stop_end_cm if self.last_end is not None
                                 else 0.0)
                    self.creep_s = now + max(0.0, remaining) / CENTER_CREEP_CM_S
                    print(f"[{now:5.2f}s] line lost sideways (end was "
                          f"{self.last_end if self.last_end is not None else float('nan'):.1f} cm): "
                          f"creeping {self.creep_s - now:.2f} s")
                if now < self.creep_s:
                    return self._center_forward(now, 0.0)
                print(f"[{now:5.2f}s] creep done: final stop")
                self._final(now)
            elif not line["found"]:
                if self.seen_fwd or elapsed >= self.back_s:
                    # Passed the line end (too close to see), or back where the
                    # car stopped before reversing: this is the stop position.
                    print(f"[{now:5.2f}s] line end reached without seeing it again: final stop")
                    self._final(now)
                else:
                    # Line not visible yet after reversing (12/03: the move ended
                    # here and the car stayed ~15 cm back). Creep straight forward,
                    # at most as long as it reversed.
                    return self._center_forward(now, 0.0)
            else:
                wall = wall_centre_cm(sides)
                slope = math.tan(self.psi)       # heading from a long enough line only
                if wall is not None:
                    # Corridor centre at the near look-ahead point.
                    target = wall + slope * (self.view.near + SIDE_SENSOR_BEHIND_LENS_CM)
                else:
                    target = line["lateral_cm"]
                steer = CENTER_FWD_K_Y * target / ERROR_SCALE_CM + args.k_psi * self.psi
                steer = float(np.clip(steer, -CENTER_FWD_STEER_LIMIT, CENTER_FWD_STEER_LIMIT))
                return self._center_forward(now, steer)
            if self.state == "CENTER_BACK":
                return 0.0, 0.0

        if self.state == "ADVANCE":
            if now - self.since < FINAL_ADVANCE_S:
                # Straight on; turn a little against the last heading error
                # (12/03: stopped with the front to the right).
                steer = np.clip(args.k_psi * self.psi, -CENTER_FWD_STEER_LIMIT, CENTER_FWD_STEER_LIMIT)
                return float(steer), FINAL_ADVANCE_PWM
            self.state, self.since = "SETTLE", now

        if self.state == "SETTLE":
            if now - self.since < STOP_SETTLE_S:
                return 0.0, 0.0
            reverse = (args.reverse_align and not args.center
                       and args.vehicle_width_cm is not None)
            self.state = "REVERSE" if reverse else "WAIT_GREEN"
            self.since = now

        if self.state == "REVERSE":
            if now - self.since >= args.reverse_max_s:
                self.state = "ALIGN_ABORT"
                return 0.0, 0.0
            if not line["found"]:
                # Stopped with the line end too close to see: back up straight
                # until it is visible again (limited by --reverse-max-s).
                return 0.0, -args.reverse_pwm

            heading = line["e_psi"]
            slope = math.tan(heading)
            # Extend the straight finish line from the camera to the vehicle centreline.
            at_lens = line["lateral_cm"] - slope * self.view.near
            self.rear_error = at_lens - slope * args.lens_to_rear_axle_cm
            at_rear = at_lens - slope * args.lens_to_rear_bumper_cm
            at_front = at_lens + slope * args.lens_to_front_bumper_cm
            envelope = (max(abs(at_rear), abs(at_front)) + args.vehicle_width_cm / 2) * math.cos(heading)
            self.clearance = args.track_width_cm / 2 - envelope
            if self.clearance < WALL_MARGIN_CM or abs(heading) > math.radians(20):
                # One bad frame is often a reflection of the light: pause, and
                # give up only if it persists.
                self.bad += 1
                self.aligned = 0
                if self.bad >= ALIGN_BAD_FRAMES:
                    self.state = "ALIGN_ABORT"
                return 0.0, 0.0
            self.bad = 0

            if abs(self.rear_error) <= REAR_ERROR_TOL_CM and abs(math.degrees(heading)) <= HEADING_TOL_DEG:
                self.aligned += 1
                if self.aligned >= ALIGN_CONFIRM:
                    self.state, self.since = "WAIT_GREEN", now
                return 0.0, 0.0

            self.aligned = 0
            # Reversing changes the sign of the heading correction.
            steer = 0.13 * self.rear_error - 2.2 * heading
            return float(np.clip(steer, -REVERSE_STEER_LIMIT, REVERSE_STEER_LIMIT)), -args.reverse_pwm

        if self.state == "WAIT_GREEN":
            go = self.go_frames >= GO_CONFIRM or (
                self.green_far_since is not None and now - self.green_far_since >= GREEN_ELSEWHERE_S)
            if go and now - self.since >= STOP_SETTLE_S:
                print(f"[{now:5.2f}s] GO: {self.go_why}")
                self.state, self.since = "GO", now
            else:
                return 0.0, 0.0

        if self.state == "GO":
            if now - self.since >= GO_DRIVE_S:
                self.state = "DONE"
                return 0.0, 0.0
            return 0.0, SPEED_GO

        if self.state == "ALIGN_ABORT":
            return 0.0, 0.0
        return None


def log_root():
    """Keep logs for a linked worktree under its own racing directory."""
    course_dir = Path(__file__).resolve().parent
    racing_dir = course_dir.parent
    if (racing_dir.parent / ".git").is_file():
        return racing_dir / "logs"
    return course_dir / "logs"


def create_run_dir():
    root = log_root()
    name = time.strftime("%Y%m%d_%H%M%S")
    run_dir = root / name
    try:
        run_dir.mkdir(parents=True)
    except FileExistsError:
        # Keep runs started in the same second separate.
        return Path(tempfile.mkdtemp(prefix=f"{name}_", dir=root))
    return run_dir


def main(argv=None, on_green=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true", help="do not drive the motors (calibration)")
    ap.add_argument("--images", help="offline test on an image folder instead of the camera (implies --dry)")
    ap.add_argument("--show", action="store_true", help="show a debug window (slows the loop)")
    ap.add_argument("--save-every", type=int, default=0, help="save an annotated image every N frames")
    ap.add_argument("--save-raw", action="store_true",
                    help="with --save-every, also save the unannotated frame as <frame>_raw.jpg")
    light_mode = ap.add_mutually_exclusive_group()
    light_mode.add_argument("--light", dest="light", action="store_true",
                            help="enable the traffic-light stop and finish alignment (default)")
    light_mode.add_argument("--no-light", dest="light", action="store_false",
                            help="follow the line only")
    ap.set_defaults(light=True)
    ap.add_argument("--drive", action="store_true", help="explicitly request normal driving mode")
    ap.add_argument("--height-cm", type=float, default=CAMERA_HEIGHT_CM)
    ap.add_argument("--tilt-deg", type=float, default=CAMERA_TILT_DEG)
    ap.add_argument("--vfov-deg", type=float, default=CAMERA_VFOV_DEG)
    ap.add_argument("--camera-x-cm", type=float, default=CAMERA_X_CM)
    ap.add_argument("--camera-yaw-deg", type=float, default=CAMERA_YAW_DEG,
                    help="camera yaw to the right of straight ahead in degrees (alignment correction)")
    ap.add_argument("--near-cm", type=float, default=NEAR_CM)
    ap.add_argument("--far-cm", type=float, default=FAR_CM)
    ap.add_argument("--rotation", type=int, choices=[0, 180], default=180)
    ap.add_argument("--images-raw", action="store_true", help="apply camera rotation to offline images")
    ap.add_argument("--stop-row", type=float, default=STOP_ROW)
    ap.add_argument("--light-min-frac", type=float, default=LIGHT_MIN_FRAC)
    ap.add_argument("--stop-end-cm", type=float, default=STOP_END_CM,
                    help="stop when the end of the line is this close to the lens")
    ap.add_argument("--reverse-align", action="store_true", default=REVERSE_ALIGN,
                    help="reverse-align with the camera after the first stop at the light")
    centre = ap.add_mutually_exclusive_group()
    centre.add_argument("--center", dest="center", action="store_true",
                        help="centre between the side walls with the ultrasonics before stopping")
    centre.add_argument("--no-center", dest="center", action="store_false",
                        help="stop at the line end without centring (default)")
    ap.set_defaults(center=CENTER_ALIGN)
    sonar_log = ap.add_mutually_exclusive_group()
    sonar_log.add_argument("--log-sonar", dest="log_sonar", action="store_true",
                           help="read and log the ultrasonics every frame (default; the loop is a "
                                "few ms slower per frame)")
    sonar_log.add_argument("--no-log-sonar", dest="log_sonar", action="store_false",
                           help="read the side ultrasonics only near the light, for centring")
    ap.set_defaults(log_sonar=LOG_SONAR)
    reap = ap.add_mutually_exclusive_group()
    reap.add_argument("--reapproach", dest="reapproach", action="store_true",
                      help="centring: reverse (heading first, then straight) and follow the line "
                           "to the end again (default)")
    reap.add_argument("--no-reapproach", dest="reapproach", action="store_false",
                      help="centring: the older short back-and-forth moves")
    ap.set_defaults(reapproach=REAPPROACH)
    ap.add_argument("--center-right-back", action="store_true",
                    help="test camera curvature preview and tape-centred alignment (requires --center --no-reapproach)")
    ap.add_argument("--reapproach-back-s", type=float, default=REAPPROACH_BACK_S,
                    help="straight reverse (s) after the heading-first reverse")
    ap.add_argument("--center-back-end-cm", type=float, default=CENTER_BACK_END_CM,
                    help="in a centring move, reverse until the line end is this far ahead of the lens")
    ap.add_argument("--track-width-cm", type=float, default=TRACK_WIDTH_CM)
    ap.add_argument("--vehicle-width-cm", type=float, default=VEHICLE_WIDTH_CM)
    ap.add_argument("--lens-to-rear-axle-cm", type=float, default=LENS_TO_REAR_AXLE_CM)
    ap.add_argument("--lens-to-rear-bumper-cm", type=float, default=LENS_TO_REAR_BUMPER_CM)
    ap.add_argument("--lens-to-front-bumper-cm", type=float, default=LENS_TO_FRONT_BUMPER_CM)
    ap.add_argument("--lens-to-body-center-cm", type=float,
                    help="distance behind the lens to the body midpoint "
                         "(default assumes the lens is at the front of the body)")
    ap.add_argument("--reverse-pwm", type=float, default=REVERSE_PWM)
    ap.add_argument("--reverse-max-s", type=float, default=REVERSE_LIMIT_S)
    ap.add_argument("--k-y", type=float, default=K_Y, help="lateral error gain")
    ap.add_argument("--k-psi", type=float, default=K_PSI, help="heading error gain")
    ap.add_argument("--heading-delay-s", type=float, default=HEADING_DELAY_S,
                    help="delay of the heading term in seconds (0 = off)")
    ap.add_argument("--max-steer-rate", type=float, default=MAX_STEER_RATE,
                    help="largest steering change per second while following the line (0 = no limit)")
    ap.add_argument("--approach-right-cm", type=float, default=APPROACH_RIGHT_CM,
                    help="keep the camera this many cm right of the line (0 = off)")
    ap.add_argument("--curve-outside-cm", type=float, default=CURVE_OUTSIDE_CM,
                    help="keep the camera this many cm outside the line at full steering (0 = off)")
    ap.add_argument("--servo-center", type=float, default=SERVO_CENTER,
                    help="servo angle at which the wheels are straight")
    ap.add_argument("--steer-range", type=float, default=STEER_RANGE,
                    help="servo deflection from centre at full steering")
    ap.add_argument("--min-contrast", type=float, default=MIN_CONTRAST,
                    help="smallest brightness difference between tape and floor pixels")
    ap.add_argument("--lost-hold-s", type=float, default=LOST_HOLD_S,
                    help="keep the last steering this long after losing the line before searching")
    ap.add_argument("--lost-turn-s", type=float, default=LOST_TURN_S,
                    help="after losing the line in a corner, keep turning for at most this long (0 = stop at once)")
    args = ap.parse_args(argv)
    if args.center_right_back and (not args.center or args.reapproach):
        ap.error("--center-right-back requires --center --no-reapproach")
    if args.lens_to_body_center_cm is None and args.lens_to_rear_bumper_cm is not None:
        args.lens_to_body_center_cm = args.lens_to_rear_bumper_cm / 2
    if args.center_right_back and (args.lens_to_body_center_cm is None
            or args.lens_to_rear_bumper_cm is None
            or not 0 <= args.lens_to_body_center_cm <= args.lens_to_rear_bumper_cm):
        ap.error("--lens-to-body-center-cm must be within the body behind the lens")
    if not (math.isfinite(args.k_y) and math.isfinite(args.k_psi) and args.k_y >= 0 and args.k_psi >= 0
            and math.isfinite(args.heading_delay_s) and 0 <= args.heading_delay_s <= 0.5
            and math.isfinite(args.max_steer_rate) and 0 <= args.max_steer_rate <= 20
            and math.isfinite(args.curve_outside_cm) and 0 <= args.curve_outside_cm <= 4
            and math.isfinite(args.camera_yaw_deg) and abs(args.camera_yaw_deg) <= 10
            and math.isfinite(args.lost_turn_s) and 0 <= args.lost_turn_s <= 2
            and math.isfinite(args.lost_hold_s) and 0 <= args.lost_hold_s <= 0.5
            and math.isfinite(args.min_contrast) and 3 <= args.min_contrast <= 100
            and math.isfinite(args.servo_center) and 60 <= args.servo_center <= 120
            and math.isfinite(args.steer_range) and 5 <= args.steer_range <= 60):
        ap.error("--k-y and --k-psi must be >= 0, --heading-delay-s between 0 and 0.5, "
                 "--max-steer-rate between 0 and 20, --curve-outside-cm between 0 and 4 "
                 "--camera-yaw-deg between -10 and 10, --lost-turn-s between 0 and 2, "
                 "--lost-hold-s between 0 and 0.5, --min-contrast between 3 and 100, "
                 "--servo-center between 60 and 120 and --steer-range between 5 and 60")
    if args.drive and (args.dry or args.images):
        ap.error("--drive cannot be combined with --dry or --images")
    offline = args.images is not None
    dry = args.dry or offline
    use_light = args.light
    values = (args.height_cm, args.tilt_deg, args.vfov_deg, args.camera_x_cm,
              args.near_cm, args.far_cm)
    if (not all(map(math.isfinite, values)) or args.height_cm <= 0
            or not -60 < args.tilt_deg < 75 or not 5 < args.vfov_deg < 160
            or not 0 < args.near_cm < args.far_cm or args.save_every < 0):
        ap.error("Invalid camera geometry, look-ahead distances or save interval")
    dimensions = (args.vehicle_width_cm, args.lens_to_rear_axle_cm,
                  args.lens_to_rear_bumper_cm)
    settings = (args.stop_row, args.light_min_frac, args.track_width_cm,
                args.lens_to_front_bumper_cm, args.reverse_pwm, args.reverse_max_s)
    if (not all(map(math.isfinite, settings)) or not 0 < args.stop_row <= 1
            or not 0 < args.light_min_frac < 1 or args.track_width_cm <= 0
            or args.lens_to_front_bumper_cm < 0 or not 0 < args.reverse_pwm <= 35
            or not 0 < args.reverse_max_s <= 2
            or not (math.isfinite(args.reapproach_back_s) and 0 <= args.reapproach_back_s <= 1.0)
            or not (math.isfinite(args.center_back_end_cm)
                    and args.stop_end_cm < args.center_back_end_cm <= args.far_cm)
            or not (math.isfinite(args.stop_end_cm)
                    and args.near_cm + PARTIAL_MIN_CM < args.stop_end_cm <= args.far_cm)):
        ap.error("Invalid traffic-light, track or reverse settings "
                 "(--stop-end-cm must be above --near-cm + 2 and at most --far-cm)")
    if any(value is not None for value in dimensions) or (not dry and use_light):
        if (any(value is None or not math.isfinite(value) or value <= 0 for value in dimensions)
                or args.lens_to_rear_bumper_cm < args.lens_to_rear_axle_cm
                or args.vehicle_width_cm + 2 * WALL_MARGIN_CM >= args.track_width_cm):
            ap.error("Set VEHICLE_WIDTH_CM, LENS_TO_REAR_AXLE_CM and LENS_TO_REAR_BUMPER_CM "
                     "near the top of the file to valid measured values before driving. "
                     "Use --dry --show to preview without driving.")
    try:
        view = GroundView(args)
    except ValueError as error:
        ap.error(str(error))
    rotate = args.rotation == 180 and (not offline or args.images_raw)
    print(f"Camera: {view.height:g} cm, {args.tilt_deg:g} deg down, "
          f"near/far rows {view.near_row:.1f}/{view.far_row:.1f}")

    run_dir = create_run_dir()
    log_f = open(run_dir / "log.csv", "w", newline="")
    log = csv.writer(log_f)
    log.writerow(["t", "frame", "state", "found", "e_y", "e_psi_deg", "steer", "angle",
                  "speed", "red", "red_bot", "green", "green_bot", "proc_ms", "loop_ms", "lateral_cm", "rear_error_cm", "clearance_cm",
                  "steer_raw", "target_cm", "search", "partial", "end_cm",
                  "sonar_left_cm", "sonar_right_cm", "centre_rear_cm",
                  "threshold", "floor_median", "why_not_found",
                  "us_left_cm", "us_right_cm", "us_front_cm",
                  "us_left_age_ms", "us_right_age_ms", "us_front_age_ms",
                  "tape_curvature_cm_inv", "curve_preview_cm", "body_tape_error_cm", "body_tape_heading_deg",
                  "curve_segment", "locked_tape_curvature_cm_inv"])

    src = car = sonar = None
    ctrl = LineController(args.k_y, args.k_psi, K_D, args.heading_delay_s, args.max_steer_rate,
                          args.curve_outside_cm, args.approach_right_cm)
    near_half_cm = (view.lateral_at(PROC_W - 1, view.near) - view.lateral_at(0, view.near)) / 2
    search = LostLineSearch(args.lost_turn_s, edge_cm=LOST_EDGE_FRACTION * near_half_cm)
    if use_light:
        print(f"Light stop: line end <= {args.stop_end_cm:.1f} cm ahead of the lens "
              f"(backup: colour area below row {args.stop_row:.2f}), "
              f"centring with side ultrasonics {'on' if args.center else 'off'}")
    if args.center_right_back:
        print(f"Curvature preview on; tape alignment uses the body midpoint "
              f"{args.lens_to_body_center_cm:.1f} cm behind the lens")
    print(f"Lost-line search: {args.lost_turn_s:.1f} s, follows the exit side when "
          f"|lateral| >= {LOST_EDGE_FRACTION * near_half_cm:.1f} cm")

    state = "FOLLOW"
    finish = FinishAlignment(args, view) if use_light else None
    steer = 0.0
    lost_since = None
    hold_steer = 0.0
    t_prev = None
    sim_t = 0.0
    frame_i = 0

    try:
        src = ImageFolder(args.images) if offline else PiCam()
        car = Car(dry, args.servo_center, args.steer_range)
        centring = use_light and args.center
        if not offline and (centring or args.log_sonar):
            try:
                sonar = SideSonar()
                if finish is not None:
                    finish.has_sonar = centring
                print(f"Ultrasonics: {', '.join(sonar.names)} "
                      f"({'every frame' if args.log_sonar else 'near the light only'})")
            except Exception as error:     # no GPIO (PC) or pins not set
                print(f"Ultrasonics unavailable ({error}); stopping at the line end without centring")
        if not dry:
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
            if rotate:
                small = cv2.rotate(small, cv2.ROTATE_180)
            light = detect_light(small) if use_light else {
                "red": 0.0, "green": 0.0, "red_bot": -1.0, "green_bot": -1.0, "color_mask": None}
            light["stop_row"] = args.stop_row if use_light else None
            line = detect_line(small, view, light["color_mask"], args.min_contrast)
            proc_ms = (time.perf_counter() - p0) * 1e3

            sides = None
            if sonar is not None:
                if finish is not None and finish.has_sonar and finish.wants_sonar(line):
                    sonar.poll(("left", "right"))       # centring: sides only, fresher
                    sides = sonar.fresh()
                elif args.log_sonar:
                    sonar.poll()                        # log only: all sensors in turn
            readings = sonar.latest() if sonar is not None else {}
            command = finish.update(now, light, line, sides) if finish is not None else None
            if finish is not None and finish.state != state:
                state = finish.state
                print(f"[{now:5.2f}s] {state}")
            if state == "GO" and on_green is not None:
                car.drive(0)
                if sonar is not None:
                    sonar.close()            # the racing code sets the pins up again
                    sonar = None
                src.close()
                src = None
                if args.show:
                    cv2.destroyAllWindows()
                log_f.flush()
                on_green(car, dry)
                break
            follow_speed = None
            if command is not None and command[0] is None:
                # Finish logic asks for normal line following at this speed (re-approach).
                follow_speed, command = command[1], None
            following = command is None and line["found"]
            if command is None and not line["found"] and lost_since is None:
                lost_since, hold_steer = now, steer
                ctrl.curve_entry_samples.clear()
                ctrl.curve_exit_frames = 0
            elif line["found"] or command is not None:
                lost_since = None
            curvature = None
            if command is not None:
                steer, speed = command
            elif following:
                if args.center_right_back and ctrl.wants_curve_sample(line["e_psi"]):
                    curvature = estimate_tape_curvature(line, view)
                steer = ctrl.update(line["e_y"], line["e_psi"], dt, curvature)
                speed = speed_for(steer)
                if line.get("end_cm") is not None:
                    speed = min(speed, SPEED_CURVE)     # line end in sight: approach slowly
                if follow_speed is not None:
                    speed = follow_speed
                search.seen(line, ctrl.target_cm)
            elif lost_since is not None and now - lost_since < args.lost_hold_s:
                steer, speed = hold_steer, SPEED_CURVE   # brief dropout: keep going
            else:
                ctrl.reset(keep_curve=(args.center_right_back and lost_since is not None
                                       and now - lost_since <= CURVE_LOCK_LOST_MAX_S))
                search_steer = search.steer(
                    now, line_near=line.get("why", "").startswith("cut by image side"))
                if search_steer is None:
                    steer, speed = 0.0, 0.0
                else:
                    steer, speed = search_steer, SPEED_CURVE
                    ctrl.prev_steer = steer      # ramp out of full lock when the line returns
            searching = command is None and not line["found"] and speed != 0

            if speed == 0:
                car.drive(0)
            angle = car.steer(steer)
            if speed:
                car.drive(speed)
            if state == "DONE":
                print("GO phase finished (hand-off point to racing code)")
                break

            # ---- Logging ----
            loop_ms = (time.perf_counter() - loop_t0) * 1e3
            body_pose = finish.tape_pose if finish is not None else None
            curve_active = args.center_right_back and state == "FOLLOW"
            segment = ("CURVE" if ctrl.locked_curvature is not None else "STRAIGHT") if curve_active else ""
            log.writerow([f"{now:.3f}", src.name if offline else frame_i, state,
                          int(line["found"]),
                          f"{line['e_y']:.3f}" if line["found"] else "",
                          f"{math.degrees(line['e_psi']):.1f}" if line["found"] else "",
                          f"{steer:.3f}", f"{angle:.1f}", f"{speed:.1f}",
                          f"{light['red']:.3f}", f"{light['red_bot']:.2f}",
                          f"{light['green']:.3f}", f"{light['green_bot']:.2f}",
                          f"{proc_ms:.1f}", f"{loop_ms:.1f}",
                          f"{line['lateral_cm']:.2f}" if line["found"] else "",
                          finish.rear_error if finish is not None else "",
                          finish.clearance if finish is not None else "",
                          f"{ctrl.raw_steer:.3f}" if following else "",
                          f"{ctrl.target_cm:.2f}" if following else "",
                          int(searching), int(line.get("partial", False)),
                          f"{line['end_cm']:.1f}" if line.get("end_cm") is not None else "",
                          *[f"{sides[k]:.1f}" if sides and sides.get(k) is not None else ""
                            for k in ("left", "right")],
                          f"{finish.centre_rear:.2f}" if finish is not None
                          and finish.centre_rear is not None else "",
                          f"{line.get('threshold', 0):.0f}", f"{line.get('median', 0):.0f}",
                          line.get("why", ""),
                          # every ultrasonic reading (last value, any age) and its age
                          *[f"{readings[k][0]:.1f}" if k in readings and readings[k][0] is not None
                            else "" for k in ("left", "right", "front")],
                          *[f"{readings[k][1] * 1e3:.0f}" if k in readings and readings[k][1] < 1e6
                            else "" for k in ("left", "right", "front")],
                          f"{curvature:.5f}" if curvature is not None else "",
                          f"{ctrl.curve_adjustment_cm:.2f}" if following and args.center_right_back else "",
                          f"{body_pose[0]:.2f}" if body_pose is not None else "",
                          f"{math.degrees(body_pose[1]):.2f}" if body_pose is not None else "",
                          segment,
                          f"{ctrl.locked_curvature:.5f}" if curve_active and ctrl.locked_curvature is not None
                          else ""])
            if dry and frame_i % 5 == 0:
                ey = f"{line['e_y']:+.2f}" if line["found"] else "  -  "
                ep = f"{math.degrees(line['e_psi']):+5.1f}" if line["found"] else "  -  "
                print(f"{state:6s} e_y={ey} e_psi={ep}deg steer={steer:+.2f} "
                      f"angle={angle:5.1f} red={light['red']:.3f}({light['red_bot']:+.2f}) "
                      f"green={light['green']:.3f}({light['green_bot']:+.2f}) "
                      f"proc={proc_ms:4.1f}ms loop={loop_ms:5.1f}ms"
                      + (f" | no line: {line.get('why', '')} thr={line.get('threshold', 0):.0f} "
                         f"floor={line.get('median', 0):.0f}" if not line["found"] else ""))

            if args.save_every and frame_i % args.save_every == 0:
                vis = annotate(small, line, light, view, state, steer, angle, speed)
                name = Path(src.name).stem if offline else f"{frame_i:05d}"
                cv2.imwrite(str(run_dir / f"{name}.jpg"), vis)
                if args.save_raw:
                    cv2.imwrite(str(run_dir / f"{name}_raw.jpg"), small)
            if args.show:
                cv2.imshow("line_tracing", annotate(small, line, light, view, state, steer, angle, speed))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            frame_i += 1

    except KeyboardInterrupt:
        print("\nCtrl+C -> stop")
    finally:
        if sonar is not None:
            try:
                sonar.close()
            except Exception:
                pass
        if car is not None:
            car.close()
        if src is not None:
            src.close()
        log_f.close()
        if args.show:
            cv2.destroyAllWindows()
        print(f"log: {run_dir}")


if __name__ == "__main__":
    main()
