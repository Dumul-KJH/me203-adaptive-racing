"""Hardware-free coverage for downward camera perception and line following."""
import csv
import io
import math
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
else:
    from racing.course import line_tracing


@unittest.skipIf(cv2 is None, "OpenCV / numpy are not installed")
class DownwardLineTracingTest(unittest.TestCase):
    @staticmethod
    def tape(intercept, slope=0.0):
        y, x = np.indices((line_tracing.PROC_H, line_tracing.PROC_W))
        stripe = np.abs(x - (intercept + slope * y)) <= 27
        gray = np.where(stripe, 230, 30).astype(np.uint8)
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    def test_near_edge_and_clipped_tape_are_detected_on_both_sides(self):
        for intercept in (113, 115):  # Near the edge, then extending outside the image.
            right = self.tape(intercept, 0.14)
            for frame, side, sign in ((right, "right", 1), (right[:, ::-1].copy(), "left", -1)):
                with self.subTest(intercept=intercept, side=side):
                    line = line_tracing.detect_line(frame)
                    self.assertTrue(line["found"])
                    self.assertEqual(line["edge"], side)
                    self.assertGreater(sign * line["lateral_mm"], 0)

    def test_missing_bottom_strip_is_rejected(self):
        frame = self.tape(115, 0.14)
        frame[-18:] = 30
        self.assertFalse(line_tracing.detect_line(frame)["found"])

    def run_tracing(self, frames, *options, live=False):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            images = root / "images"
            images.mkdir()
            for index, frame in enumerate(frames):
                self.assertTrue(cv2.imwrite(str(images / f"{index:02}.png"), frame))
            input_args = ["--dry"] if live else ["--images", str(images)]
            with (patch.object(line_tracing, "__file__", str(root / "line_tracing.py")),
                  patch.object(line_tracing, "PiCam", return_value=line_tracing.ImageFolder(images)),
                  patch("sys.argv", ["line_tracing", *input_args, *options]),
                  redirect_stdout(io.StringIO())):
                line_tracing.main()
            log_path, = root.glob("logs/*/log.csv")
            with log_path.open(newline="") as log:
                return list(csv.DictReader(log))

    def test_camera_orientation_restores_tape_and_light_coordinates(self):
        left, right = self.tape(49, 0.04), self.tape(94, -0.04)
        for frame in (left, right):
            frame[10:20, 4:19] = (0, 0, 255)
        frames = (left, right)
        normal = self.run_tracing(frames)
        self.assertLess(float(normal[0]["front_offset_mm"]), 0)
        self.assertGreater(float(normal[1]["front_offset_mm"]), 0)
        self.assertEqual(normal[1]["red_bot"], "0.16")

        for orientation, raw in (
            ("mirror-x", [frame[:, ::-1] for frame in frames]),
            ("rotate-180", [frame[::-1, ::-1] for frame in frames]),
        ):
            with self.subTest(orientation=orientation):
                corrected = self.run_tracing(raw, "--camera-orientation", orientation)
                self.assertEqual(len(corrected), len(normal))
                for expected, actual in zip(normal, corrected):
                    self.assertEqual(actual["camera_orientation"], orientation)
                    for field in ("found", "front_offset_mm", "e_psi_deg", "red_bot"):
                        self.assertEqual(actual[field], expected[field], field)

    def test_live_camera_defaults_to_rotation_and_image_replay_does_not(self):
        upright = self.tape(94, -0.04)
        raw = upright[::-1, ::-1]
        replay, = self.run_tracing([upright])
        live, = self.run_tracing([raw], live=True)
        override, = self.run_tracing([raw], "--camera-orientation", "normal", live=True)
        self.assertEqual(replay["camera_orientation"], "normal")
        self.assertEqual(live["camera_orientation"], "rotate-180")
        self.assertEqual(live["front_offset_mm"], replay["front_offset_mm"])
        self.assertGreater(float(live["front_offset_mm"]), 0)
        self.assertLess(float(override["front_offset_mm"]), 0)

    def test_front_axle_steering_reaches_body_front_target_on_a_known_circle(self):
        controller = line_tracing.CurveSteering(wheelbase_m=0.18, front_from_rear_m=0.219)
        for radius in (-0.7, 0.7):
            yaw = math.copysign(0.05, radius)
            forward = radius * math.sin(yaw) + controller.front_from_rear_m * (math.cos(yaw) - 1)
            right = radius * (1 - math.cos(yaw)) + controller.front_from_rear_m * math.sin(yaw)
            path = line_tracing.VisibleTapePath(0, forward, right, None, 0, np.array([]))
            self.assertAlmostEqual(controller.wheel_angle(path), math.atan(controller.wheelbase_m / radius))

    def test_straight_damping_preserves_corners_and_large_recovery_corrections(self):
        controller = line_tracing.CurveSteering(0.18, 0.219)

        def path(offset, preview, curvature):
            return line_tracing.VisibleTapePath(offset, preview, 0, curvature, 0, np.empty(0))

        for sign in (-1, 1):
            wheel = math.radians(3 * sign)
            softened = controller.soften_straight(path(0.001, 0.046, 0.05), wheel, False)
            self.assertGreater(softened * sign, 0)
            self.assertLess(abs(softened), abs(wheel) / 2)
            self.assertEqual(controller.soften_straight(path(0.001, 0.046, 4.5), wheel, False), wheel)
            self.assertEqual(controller.soften_straight(path(0.001, 0.025, 0.05), wheel, False), wheel)
            self.assertEqual(controller.soften_straight(path(0.001, 0.046, 0.05), wheel, True), wheel)
            self.assertEqual(controller.soften_straight(path(0.021, 0.046, 0.05), wheel, False), wheel)

    def test_corner_exit_eases_only_the_previous_turn_after_preview_opens(self):
        def path(offset, preview, curvature):
            return line_tracing.VisibleTapePath(offset, preview, 0, curvature, 0, np.empty(0))

        for direction in (-1, 1):
            with self.subTest(direction=direction):
                assist = line_tracing.CurveExitAssist()
                corner, exit_angle = [direction * math.radians(angle) for angle in (20, 8)]
                straight = path(0, 0.046, 0.0)
                self.assertEqual(assist.trim(0.00, straight, exit_angle, False), 0)
                self.assertEqual(assist.trim(0.03, path(0, 0.024, None), corner, False), 0)
                self.assertEqual(assist.trim(0.06, path(0, 0.035, 4 * direction), corner, False), 0)
                self.assertEqual(assist.trim(0.09, path(0.003 * direction, 0.043, 0), exit_angle, False), 0)
                self.assertEqual(assist.trim(0.12, straight, -exit_angle, False), 0)
                opening = path(-0.001 * direction, 0.046, -2 * direction)
                self.assertEqual(assist.trim(0.15, opening, exit_angle, False), 0)
                self.assertGreater(assist.trim(0.18, opening, exit_angle, False), 0)
                self.assertEqual(assist.trim(0.27, straight, exit_angle, True), 0)
                self.assertEqual(assist.trim(0.30, straight, exit_angle, False), 0)

    def test_tighter_left_calibration_limits_commands_to_measured_points(self):
        baseline = line_tracing.CurveSteering(0.18, 0.219)
        # Synthetic measurement, not a setting for the actual car.
        calibrated = line_tracing.CurveSteering(0.18, 0.219, (49.0, 0.40))
        at_58 = baseline.angle_for_servo(58.0)
        at_49 = -math.atan2(0.18, 0.40)
        self.assertEqual(calibrated.steer_for_angle(at_58), baseline.steer_for_angle(at_58))
        self.assertEqual(calibrated.steer_for_angle(1.0), baseline.steer_for_angle(1.0))
        self.assertEqual(baseline.steer_for_angle(-1.0), (-0.8, True))
        self.assertEqual(calibrated.steer_for_angle(-1.0), (-1.0, True))
        self.assertEqual(calibrated.steer_for_angle(at_49), (-1.0, False))
        self.assertAlmostEqual(calibrated.angle_for_servo(49.0), at_49)

        frame = self.tape(41)
        frame[:92] = 30  # Only a short close segment is visible, so the requested turn is tight.
        baseline_rows = self.run_tracing([frame] * 12, "--curve-follow", "--lens-to-rear-axle-mm", "243")
        rows = self.run_tracing([frame] * 12, "--curve-follow", "--lens-to-rear-axle-mm", "243",
                                "--left-calibration", "49", "400")
        self.assertEqual(baseline_rows[-1]["angle"], "58.0")
        self.assertEqual(baseline_rows[-1]["steering_limited"], "1")
        self.assertLess(float(rows[-1]["angle"]), 58.0)
        self.assertGreaterEqual(float(rows[-1]["angle"]), 49.0)

    def test_invalid_left_calibration_is_rejected_before_opening_camera(self):
        for angle, radius in (("44", "400"), ("54", "0"), ("54", "600"), ("58", "400")):
            with self.subTest(angle=angle, radius=radius):
                args = ["line_tracing", "--curve-follow", "--lens-to-rear-axle-mm", "243",
                        "--left-calibration", angle, radius]
                with (patch("sys.argv", args), patch.object(line_tracing, "PiCam") as camera,
                      patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit)):
                    line_tracing.main()
                camera.assert_not_called()

    def test_curve_follow_reports_curvature_steers_toward_curve_and_stops_on_loss(self):
        y, x = np.indices((line_tracing.PROC_H, line_tracing.PROC_W))
        centers = 72 + 0.002 * (line_tracing.PROC_H - 1 - y) ** 2
        gray = np.where(np.abs(x - centers) <= 27, 230, 30).astype(np.uint8)
        curve = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for direction, frame in ((1, curve), (-1, curve[:, ::-1])):
            with self.subTest(direction=direction):
                rows = self.run_tracing([frame] * 3 + [np.full_like(curve, 30)],
                                        "--curve-follow", "--lens-to-rear-axle-mm", "243", "--save-every", "1")
                self.assertEqual(len(rows), 4)
                tracking = rows[2]
                self.assertEqual(tracking["found"], "1")
                self.assertGreater(direction * float(tracking["path_curvature_inv_m"]), 0)
                self.assertGreater(direction * float(tracking["target_right_mm"]), 0)
                self.assertGreater(direction * float(tracking["requested_wheel_deg"]), 0)
                self.assertGreater(direction * (float(tracking["angle"]) - 94), 0)
                self.assertEqual(float(tracking["speed"]), line_tracing.SPEED_CURVE)
                self.assertEqual(rows[3]["speed"], "0.0")
                self.assertEqual(rows[3]["requested_wheel_deg"], "")

        pose_only = self.run_tracing([curve] * 2, "--curve-follow")[-1]
        self.assertEqual(pose_only["speed"], "0.0")
        self.assertNotEqual(pose_only["path_curvature_inv_m"], "")
        self.assertEqual(pose_only["requested_wheel_deg"], "")

    def test_offline_follow_only_uses_clipped_tape_after_full_confirmation(self):
        full = self.tape(85)
        edge = self.tape(115, 0.14)
        lost = np.full_like(full, 30)
        frames = (edge, edge, full, full, edge, lost, edge, full, edge, full, full)
        rows = self.run_tracing(frames, "--center")
        self.assertEqual(len(rows), len(frames))
        self.assertEqual([row["edge"] for row in rows], [
            "right", "right", "", "", "right", "", "right", "", "right", "", "",
        ])
        speeds = [float(row["speed"]) for row in rows]
        self.assertGreater(speeds[3], speeds[4])
        self.assertEqual(speeds[4], line_tracing.SPEED_CURVE)
        self.assertGreater(speeds[10], 0)
        self.assertTrue(all(speeds[i] == 0 for i in (0, 1, 2, 5, 6, 7, 8, 9)))

    def test_recovery_rearms_after_forward_tracking_resumes(self):
        for direction, position in ((1, 50), (-1, 95)):
            frame = self.tape(position)
            lost = np.full_like(frame, 30)
            frames = [frame] * 3 + [lost] * 17 + [frame] * 22 + [lost] * 55
            with self.subTest(reverse_steering=direction):
                rows = self.run_tracing(frames, "--curve-follow", "--lens-to-rear-axle-mm", "243", "--recover-line")
                reverse = [r for r in rows[:42] if float(r["speed"]) < 0]
                self.assertTrue(reverse)
                self.assertTrue(all(r["state"] == "RECOVERY_BACK" and direction * float(r["steer"]) > 0
                                    for r in reverse))
                self.assertEqual(reverse[-1]["frame"], "19.png")
                self.assertEqual(rows[20]["state"], "RECOVERY_SETTLE")
                self.assertEqual(rows[20]["recovery_reason"], "line seen during reverse")
                self.assertEqual(float(rows[20]["angle"]), line_tracing.SERVO_CENTER)
                self.assertEqual(rows[20]["speed"], "0.0")
                self.assertTrue(any(float(r["speed"]) > 0 for r in rows[30:42]))
                self.assertTrue(any(float(r["speed"]) < 0 and r["recovery_attempts"] == "2" for r in rows[42:]))
                self.assertTrue(all(float(r["speed"]) <= 0 for r in rows[42:]))
                self.assertEqual(rows[-1]["state"], "RECOVERY_FAILED")

    def test_recovery_times_out_and_stops_on_traffic_signal(self):
        frame = self.tape(50)
        lost = np.full_like(frame, 30)
        clipped = self.tape(115, 0.14)
        rows = self.run_tracing([frame] * 3 + [lost] * 15 + [clipped] + [lost] * 39, "--recover-line")
        self.assertEqual(rows[18]["edge"], "right")
        self.assertLess(float(rows[18]["speed"]), 0)
        reverse = [r for r in rows if float(r["speed"]) < 0]
        self.assertTrue(reverse)
        self.assertLess(float(reverse[-1]["t"]) - float(reverse[0]["t"]), line_tracing.ALIGN_REVERSE_MAX_S)
        self.assertEqual(rows[-1]["state"], "RECOVERY_FAILED")
        self.assertEqual(rows[-1]["speed"], "0.0")

        red = lost.copy()
        red[:30, :30] = (0, 0, 255)
        rows = self.run_tracing([frame] * 3 + [lost] * 16 + [red] * 4, "--recover-line")
        self.assertLess(float(rows[18]["speed"]), 0)
        self.assertEqual(rows[19]["state"], "RECOVERY_SIGNAL")
        self.assertTrue(all(r["speed"] == "0.0" for r in rows[19:]))
        self.assertEqual(rows[-1]["state"], "STOP")

    def test_recovery_attempt_is_only_used_when_reverse_is_commanded(self):
        frame = self.tape(50)
        lost = np.full_like(frame, 30)
        frames = [frame] * 3 + [lost] * 3 + [frame] * 12 + [lost] * 17 + [frame] * 22 + [lost] * 35
        rows = self.run_tracing(frames, "--recover-line")
        self.assertEqual(rows[3]["state"], "RECOVERY_STOP")
        self.assertTrue(all(r["recovery_attempted"] == "0" for r in rows[:18]))
        self.assertTrue(any(float(r["speed"]) > 0 for r in rows[6:18]))
        self.assertEqual(rows[18]["state"], "RECOVERY_STOP")

        first_reverse = next(i for i, row in enumerate(rows) if float(row["speed"]) < 0)
        self.assertLess(first_reverse, 35)
        self.assertEqual(rows[first_reverse - 1]["recovery_attempted"], "0")
        self.assertEqual(rows[first_reverse]["recovery_attempted"], "1")
        self.assertTrue(any(float(r["speed"]) > 0 for r in rows[35:57]))
        self.assertTrue(any(float(r["speed"]) < 0 and r["recovery_attempts"] == "2" for r in rows[57:]))
        self.assertEqual(rows[-1]["speed"], "0.0")

    @staticmethod
    def left_edge(slope=0.0, position=45):
        y, x = np.indices((line_tracing.PROC_H, line_tracing.PROC_W))
        gray = np.where(x >= position + slope * (y - 60), 230, 30).astype(np.uint8)
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    def test_alignment_uses_only_rising_edges_and_rejects_coloured_or_ambiguous_edges(self):
        frame = self.left_edge(0.2)
        self.assertFalse(line_tracing.detect_line(frame)["found"])
        self.assertAlmostEqual(line_tracing.detect_alignment_edge(frame).heading_rad, -math.atan(0.2), delta=0.01)
        self.assertIsNone(line_tracing.detect_alignment_edge(frame[:, ::-1].copy()))

        ambiguous = self.left_edge()
        ambiguous[:, 12:27] = 230
        self.assertIsNone(line_tracing.detect_alignment_edge(ambiguous))

        coloured = np.full_like(frame, 30)
        coloured[:, 90:130] = (0, 0, 255)
        light = line_tracing.detect_light(coloured)
        self.assertIsNone(line_tracing.detect_alignment_edge(coloured, light["color_mask"]))

    def test_camera_only_alignment_reverses_and_confirms_a_vertical_left_edge(self):
        tilted, upright = self.left_edge(0.2), self.left_edge()
        red_tilted, red_upright = tilted.copy(), upright.copy()
        for frame in (red_tilted, red_upright):
            frame[:32, 1:32] = (0, 0, 255)
        frames = [tilted] * 4 + [red_tilted] * 20 + [red_upright] * 32
        rows = self.run_tracing(frames, "--center")
        self.assertTrue(any(r["state"] == "CENTER_BACK" and float(r["speed"]) < 0
                            and float(r["steer"]) == 0 for r in rows))
        self.assertTrue(all(r["found"] == "0" for r in rows))  # The right tape edge is outside the image.
        self.assertTrue(all(r["left_cm"] == r["right_cm"] == "" for r in rows))
        self.assertEqual(rows[-1]["state"], "STOP")
        self.assertEqual(rows[-1]["align_state"], "ALIGN_DONE")
        self.assertEqual(rows[-1]["speed"], "0.0")

        # Live input in dry mode uses a mock camera but otherwise runs the real setup path.
        self.assertEqual(len(self.run_tracing([tilted], "--center", live=True)), 1)

    def test_vertical_left_edge_within_five_degrees_waits_for_green_without_reversing(self):
        red = self.left_edge(math.tan(math.radians(4)), position=22)
        green = red.copy()
        red[:32, 125:156] = (0, 0, 255)
        green[:32, 125:156] = (0, 255, 0)
        rows = self.run_tracing([red] * 24 + [green] * 6, "--center")
        self.assertTrue(all(float(r["speed"]) == 0 for r in rows[:24]))
        self.assertEqual(rows[23]["state"], "STOP")
        self.assertTrue(any(r["state"] == "GO" and float(r["speed"]) > 0 for r in rows[24:]))

    def test_camera_only_alignment_corrects_within_budget_when_red_leaves_frame(self):
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.6)
        alignment.enter("CENTER_BACK_SETTLE", 0.0)
        alignment.forward_budget = 0.24
        edge = line_tracing.AlignmentEdge(math.radians(8), (2, 0), (4, 119), 1.2)
        self.assertEqual(alignment.step(0.26, edge, False, -1.0), (0.0, 0.0, None))
        steer, speed, pulse = alignment.step(0.44, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_FORWARD")
        self.assertGreater(steer, 0.0)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        self.assertEqual(pulse, 0.24)
        # Returning to the red stop line stops forward correction even before the budget expires.
        self.assertEqual(alignment.step(0.50, edge, False, 0.62), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_CHECK")
        # At the red stop line, another correction must reverse rather than advance past it.
        steer, speed, pulse = alignment.step(0.94, edge, False, 0.62)
        self.assertEqual(alignment.state, "CENTER_BACK")
        self.assertEqual(speed, -line_tracing.ALIGN_REVERSE_PWM)
        self.assertEqual(pulse, line_tracing.ALIGN_REVERSE_MAX_S)

    def test_alignment_correction_steer_straightens_converging_heading(self):
        # Poses from real runs 20261206_221611 and 20261206_223753: lateral offset must not cancel heading correction.
        for offset_cm, heading_deg in ((3.56, -11.73), (2.84, -9.12), (3.33, -9.38)):
            converging = line_tracing.AlignmentEdge(math.radians(heading_deg), (60, 0), (85, 119), offset_cm)
            self.assertLessEqual(line_tracing.TapeAlignment.correction_steer(converging), -0.40)
            rev = line_tracing.TapeAlignment.reverse_correction_steer(converging)
            self.assertGreaterEqual(rev, 0.30)
            self.assertLessEqual(rev, line_tracing.ALIGN_REVERSE_STEER_LIMIT)
        # Pure lateral offset at zero heading: forward steers toward the tape;
        # reverse steers opposite so the nose aims toward the tape for the following forward pass.
        for sign in (-1, 1):
            lateral_only = line_tracing.AlignmentEdge(0.0, (60, 0), (60, 119), 1.5 * sign)
            self.assertGreater(sign * line_tracing.TapeAlignment.correction_steer(lateral_only), 0.0)
            self.assertLess(sign * line_tracing.TapeAlignment.reverse_correction_steer(lateral_only), 0.0)
        # At -4.3 deg and +3.4 cm (e.g. run 20261207_195042 attempts 3-4), heading alignment takes priority
        # over chasing the tape laterally so forward correction stays straightening instead of twisting right.
        nearly_straight_left = line_tracing.AlignmentEdge(math.radians(-4.3), (60, 0), (68, 119), 3.4)
        self.assertLess(line_tracing.TapeAlignment.correction_steer(nearly_straight_left), -0.15)
        self.assertLessEqual(abs(line_tracing.TapeAlignment.reverse_correction_steer(nearly_straight_left)), 0.35)

    def test_center_forward_stops_at_red_without_aborting_when_tape_ends(self):
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.33)
        alignment.tries = 1
        alignment.forward_budget = 0.27
        alignment.last_edge = line_tracing.AlignmentEdge(math.radians(-9.12), (60, 0), (80, 119), 2.84)
        alignment.enter("CENTER_FORWARD", 1.0)
        short_edge = line_tracing.AlignmentEdge(math.radians(-8.36), (60, 70), (70, 119), None)
        # Red reaching stop_row with only a short lower edge must pause in CENTER_CHECK, not abort.
        self.assertEqual(alignment.step(1.20, short_edge, False, 0.32), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_CHECK")
        self.assertEqual(alignment.reason, "")
        # Settling at red without a full tape edge should start attempt 2 steered reverse via CENTER_PRESTEER.
        steer, speed, pulse = alignment.step(1.65, None, False, 0.70)
        self.assertEqual(alignment.state, "CENTER_PRESTEER")
        self.assertEqual(alignment.tries, 2)
        self.assertGreater(steer, 0.0)
        self.assertEqual(speed, 0.0)
        self.assertIsNone(pulse)
        steer, speed, pulse = alignment.step(1.78, None, False, 0.70)
        self.assertEqual(alignment.state, "CENTER_BACK")
        self.assertGreater(steer, 0.0)
        self.assertLessEqual(steer, line_tracing.ALIGN_REVERSE_STEER_LIMIT)
        self.assertEqual(speed, -line_tracing.ALIGN_REVERSE_PWM)
        self.assertEqual(pulse, line_tracing.ALIGN_INITIAL_REVERSE_S)

    def test_initial_retreat_is_straight_with_pullback_and_retry_allows_steered_reverse(self):
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.45)
        self.assertEqual(alignment.stop_row, line_tracing.ALIGN_STOP_ROW_MAX)
        edge = line_tracing.AlignmentEdge(math.radians(-10.0), (60, 0), (80, 119), 2.5)
        # Attempt 1 near the traffic light stays straight and subtracts ALIGN_INITIAL_PULLBACK_S.
        steer, speed, pulse = alignment.step(0.44, edge, False, 0.45)
        self.assertEqual(alignment.state, "CENTER_BACK")
        self.assertEqual(steer, 0.0)
        self.assertEqual(speed, -line_tracing.ALIGN_REVERSE_PWM)
        self.assertEqual(pulse, line_tracing.ALIGN_REVERSE_MAX_S)
        alignment.step(0.80, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_BACK_SETTLE")
        self.assertAlmostEqual(
            alignment.forward_budget,
            line_tracing.ALIGN_REVERSE_MAX_S - line_tracing.ALIGN_INITIAL_PULLBACK_S,
        )
        # Attempt 2 pre-steers for reverse correction and keeps the full reverse budget.
        steer, speed, pulse = alignment.begin_reverse(1.5, searching=False, edge=edge)
        self.assertEqual(alignment.state, "CENTER_PRESTEER")
        self.assertGreater(steer, 0.0)
        self.assertEqual(speed, 0.0)
        self.assertIsNone(pulse)
        steer, speed, pulse = alignment.step(1.63, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_BACK")
        self.assertGreater(steer, 0.0)
        self.assertEqual(speed, -line_tracing.ALIGN_REVERSE_PWM)
        alignment.step(1.99, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_BACK_SETTLE")
        self.assertAlmostEqual(alignment.forward_budget, line_tracing.ALIGN_REVERSE_MAX_S)

    def test_large_heading_after_straight_retreat_turns_in_reverse_once(self):
        # Run 2026-12-07: about -12 deg after the straight retreat, S maneuver had no room before the light.
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.35)
        edge = line_tracing.AlignmentEdge(math.radians(-12.0), (60, 0), (80, 119), 3.5)
        steer, speed, pulse = alignment.step(0.44, None, False, 0.9)          # red fills the view: back up
        self.assertEqual((alignment.state, steer), ("CENTER_BACK", 0.0))     # straight retreat first
        for t in (0.50, 0.53, 0.56):
            alignment.step(t, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_BACK_SETTLE")
        budget = alignment.forward_budget
        steer, speed, pulse = alignment.step(1.00, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_TURN_PRESTEER")
        self.assertEqual((steer, speed, pulse), (line_tracing.ALIGN_TURN_BACK_STEER, 0.0, None))  # right
        steer, speed, pulse = alignment.step(1.13, edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_TURN_BACK")
        self.assertEqual((steer, speed, pulse), (line_tracing.ALIGN_TURN_BACK_STEER, -line_tracing.ALIGN_REVERSE_PWM,
                                                 line_tracing.ALIGN_TURN_BACK_MAX_S))
        turning = line_tracing.AlignmentEdge(math.radians(-6.0), (60, 0), (70, 119), 3.0)
        self.assertEqual(alignment.step(1.23, turning, False, -1.0)[1], -line_tracing.ALIGN_REVERSE_PWM)
        # Ends at the heading tolerance (5 deg), not at straight: less front swing toward the wall.
        straight = line_tracing.AlignmentEdge(math.radians(-4.5), (60, 0), (66, 119), 2.0)
        self.assertEqual(alignment.step(1.33, straight, False, -1.0), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_BACK_SETTLE")
        self.assertAlmostEqual(alignment.forward_budget, budget + 0.20)
        # Only once: a large heading at the next settle goes on to the existing corrections.
        alignment.step(1.80, edge, False, -1.0)
        self.assertNotIn(alignment.state, ("CENTER_TURN_PRESTEER", "CENTER_TURN_BACK"))

    def test_tape_lost_after_reverse_drives_straight_to_the_red_light(self):
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.35)
        alignment.tries, alignment.turn_back_done = 1, True
        alignment.enter("CENTER_BACK_SETTLE", 1.0)
        steer, speed, pulse = alignment.step(1.50, None, False, -1.0)      # no tape at rest
        self.assertEqual(alignment.state, "CENTER_BLIND_FORWARD")
        self.assertEqual((steer, speed, pulse),
                         (0.0, line_tracing.ALIGN_FORWARD_PWM, line_tracing.ALIGN_BLIND_FORWARD_MAX_S))
        self.assertEqual(alignment.step(1.80, None, False, -1.0), (0.0, line_tracing.ALIGN_FORWARD_PWM, None))
        self.assertEqual(alignment.step(1.90, None, False, 0.05), (0.0, line_tracing.ALIGN_FORWARD_PWM, None))
        self.assertEqual(alignment.step(2.00, None, False, 0.30), (0.0, 0.0, None))   # red at the stop row
        self.assertEqual(alignment.state, "ALIGN_DONE")
        # Red never reached: stop at the bound.
        alignment.enter("CENTER_BLIND_FORWARD", 3.0)
        self.assertEqual(alignment.step(3.0 + line_tracing.ALIGN_BLIND_FORWARD_MAX_S, None, False, -1.0),
                         (0.0, 0.0, None))
        self.assertEqual(alignment.state, "ALIGN_ABORT")

    def test_reverse_turn_stops_when_the_tape_edge_is_lost(self):
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.35)
        alignment.turn_back_steer = line_tracing.ALIGN_TURN_BACK_STEER
        alignment.enter("CENTER_TURN_BACK", 1.0)
        for t in (1.03, 1.06):
            self.assertEqual(alignment.step(t, None, False, -1.0)[1], -line_tracing.ALIGN_REVERSE_PWM)
        self.assertEqual(alignment.step(1.09, None, False, -1.0), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_BACK_SETTLE")

    def test_conditional_s_maneuver_runs_only_when_angled_right_and_stops_on_vertical(self):
        # Right-angled pose after initial straight retreat triggers S-maneuver: right -> straight -> left.
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.35)
        alignment.tries = 1
        alignment.turn_back_done = True        # still angled after the reverse turn (see the turn-back test)
        alignment.forward_budget = 0.42
        alignment.enter("CENTER_BACK_SETTLE", 1.0)
        right_angled = line_tracing.AlignmentEdge(math.radians(-10.0), (60, 0), (80, 119), 2.8)
        steer, speed, pulse = alignment.step(1.44, right_angled, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_S_PRESTEER")
        self.assertEqual(steer, line_tracing.ALIGN_S_RIGHT_STEER)
        self.assertEqual(speed, 0.0)
        self.assertIsNone(pulse)

        steer, speed, pulse = alignment.step(1.57, right_angled, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_S_FORWARD")
        self.assertEqual(steer, line_tracing.ALIGN_S_RIGHT_STEER)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        self.assertAlmostEqual(
            pulse,
            line_tracing.ALIGN_S_RIGHT_S + line_tracing.ALIGN_S_STRAIGHT_S + line_tracing.ALIGN_S_LEFT_MAX_S,
        )
        # Phase 2: straight
        steer, speed, _ = alignment.step(1.71, right_angled, False, -1.0)
        self.assertEqual(steer, 0.0)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        # Phase 3: bounded left turn until heading approaches vertical
        steer, speed, _ = alignment.step(1.84, right_angled, False, -1.0)
        self.assertEqual(steer, -line_tracing.ALIGN_FORWARD_STEER_LIMIT)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        straightened = line_tracing.AlignmentEdge(math.radians(-1.5), (60, 0), (63, 119), 0.4)
        self.assertEqual(alignment.step(1.94, straightened, False, -1.0), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_CHECK")
        self.assertEqual(alignment.forward_budget, line_tracing.ALIGN_REVERSE_MAX_S)
        # Confirming alignment before the red stop advances straight to the red light via CENTER_APPROACH.
        alignment.step(2.20, straightened, False, -1.0)
        alignment.step(2.23, straightened, False, -1.0)
        steer, speed, pulse = alignment.step(2.26, straightened, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_APPROACH")
        self.assertEqual(steer, 0.0)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        self.assertEqual(pulse, line_tracing.ALIGN_REVERSE_MAX_S)

        # Losing the tape edge during S-maneuver Phase 3 must stop immediately instead of turning blind into a wall.
        lost_align = line_tracing.TapeAlignment()
        lost_align.start(0.0, 0.35)
        lost_align.tries = 1
        lost_align.enter("CENTER_S_FORWARD", 1.0)
        self.assertEqual(lost_align.step(1.27, None, False, -1.0), (0.0, 0.0, None))
        self.assertEqual(lost_align.state, "CENTER_CHECK")
        self.assertEqual(lost_align.forward_budget, 0.0)

        # Left-angled arrival skips S-maneuver and goes directly to closed-loop CENTER_FORWARD.
        left_align = line_tracing.TapeAlignment()
        left_align.start(0.0, 0.35)
        left_align.tries = 1
        left_align.forward_budget = 0.42
        left_align.enter("CENTER_BACK_SETTLE", 1.0)
        left_angled = line_tracing.AlignmentEdge(math.radians(8.0), (80, 0), (60, 119), -2.0)
        steer, speed, pulse = left_align.step(1.44, left_angled, False, -1.0)
        self.assertEqual(left_align.state, "CENTER_FORWARD")
        self.assertGreater(steer, 0.0)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        self.assertEqual(pulse, 0.42)

    def test_center_forward_continues_on_short_edge_and_pauses_on_dark_gap(self):
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.35)
        alignment.tries = 1
        alignment.forward_budget = 0.35
        alignment.enter("CENTER_FORWARD", 1.0)
        # Short edge near the tape end (c_off=None, c_hdg=-11 deg) keeps steering left instead of aborting.
        short_edge = line_tracing.AlignmentEdge(math.radians(-11.0), (60, 70), (70, 119), None)
        steer, speed, pulse = alignment.step(1.06, short_edge, False, -1.0)
        self.assertEqual(alignment.state, "CENTER_FORWARD")
        self.assertLess(steer, 0.0)
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        self.assertIsNone(pulse)
        # Entering the dark gap (edge=None) pauses cleanly in CENTER_CHECK instead of ALIGN_ABORT.
        self.assertEqual(alignment.step(1.12, None, False, -1.0), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_CHECK")
        self.assertEqual(alignment.reason, "")

    def test_center_back_settle_handles_flicker_short_edge_and_green_departure_after_abort(self):
        # 1) Single-frame dropout at timeout uses the reliable pose observed earlier in settle.
        flicker = line_tracing.TapeAlignment()
        flicker.start(0.0, 0.35)
        flicker.tries = 2
        flicker.forward_budget = 0.35
        flicker.s_turn_done = True
        flicker.enter("CENTER_BACK_SETTLE", 1.0)
        pose = line_tracing.AlignmentEdge(math.radians(-5.8), (60, 0), (70, 119), 2.9)
        self.assertEqual(flicker.step(1.30, pose, False, -1.0), (0.0, 0.0, None))
        steer, speed, pulse = flicker.step(1.44, None, False, -1.0)
        self.assertEqual(flicker.state, "CENTER_FORWARD")
        self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
        self.assertEqual(pulse, 0.35)
        self.assertNotEqual(steer, 0.0)

        # 2) Short lower edge at tape end retries reverse; true loss drives straight to the red light.
        short_after_rev = line_tracing.TapeAlignment()
        short_after_rev.start(0.0, 0.35)
        short_after_rev.tries = 2
        short_after_rev.enter("CENTER_BACK_SETTLE", 1.0)
        short_edge = line_tracing.AlignmentEdge(math.radians(-6.1), (60, 70), (65, 119), None)
        _, speed, pulse = short_after_rev.step(1.44, short_edge, False, -1.0)
        self.assertEqual(short_after_rev.state, "CENTER_BACK")
        self.assertEqual(speed, -line_tracing.ALIGN_REVERSE_PWM)
        self.assertEqual(pulse, line_tracing.ALIGN_INITIAL_REVERSE_S)

        lost_after_rev = line_tracing.TapeAlignment()
        lost_after_rev.start(0.0, 0.35)
        lost_after_rev.tries = 2
        lost_after_rev.enter("CENTER_BACK_SETTLE", 1.0)
        # True loss now drives straight back to the red light (2026-12-07 operator rule).
        self.assertEqual(lost_after_rev.step(1.44, None, False, -1.0),
                         (0.0, line_tracing.ALIGN_FORWARD_PWM, line_tracing.ALIGN_BLIND_FORWARD_MAX_S))
        self.assertEqual(lost_after_rev.state, "CENTER_BLIND_FORWARD")

        # 3) Even after ALIGN_ABORT, confirming green must transition to GO instead of staying stopped forever.
        red_only = np.full((line_tracing.PROC_H, line_tracing.PROC_W, 3), 30, dtype=np.uint8)
        red_only[:40, 20:100] = (0, 0, 255)
        blank = np.full_like(red_only, 30)
        green_only = np.full_like(red_only, 30)
        green_only[:40, 20:100] = (0, 255, 0)
        rows = self.run_tracing([red_only] * 18 + [blank] * 36 + [green_only] * 6, "--center")
        self.assertTrue(any(r["state"] == "ALIGN_ABORT" for r in rows))
        self.assertTrue(any(r["state"] == "GO" and float(r["speed"]) > 0 for r in rows))

    def test_heading_confirmed_within_fallback_lateral_bound_finishes_instead_of_ruining_heading(self):
        # Replicate run 20261206_235619 attempt 3: forward pass reaches -4.1 deg, +3.1 cm then coasts onto red.
        alignment = line_tracing.TapeAlignment()
        alignment.start(0.0, 0.35)
        alignment.tries = line_tracing.ALIGN_FALLBACK_AFTER_TRIES
        alignment.forward_budget = 0.35
        alignment.enter("CENTER_FORWARD", 1.0)
        good_heading = line_tracing.AlignmentEdge(math.radians(-4.1), (60, 0), (68, 119), 3.1)
        alignment.step(1.10, good_heading, False, -1.0)
        # Coast onto red where the tape ends (edge=None).
        self.assertEqual(alignment.step(1.20, None, False, 0.35), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "CENTER_CHECK")
        self.assertEqual(alignment.step(1.64, None, False, 0.85), (0.0, 0.0, None))
        self.assertEqual(alignment.state, "ALIGN_DONE")
        self.assertEqual(alignment.reason, "heading confirmed within fallback lateral bound")

        # Heading still outside +/-5 deg must NOT trigger fallback acceptance.
        tilted = line_tracing.TapeAlignment()
        tilted.start(0.0, 0.35)
        tilted.tries = line_tracing.ALIGN_FALLBACK_AFTER_TRIES
        tilted.forward_budget = 0.35
        tilted.enter("CENTER_FORWARD", 1.0)
        bad_heading = line_tracing.AlignmentEdge(math.radians(-7.5), (60, 0), (75, 119), 2.8)
        tilted.step(1.10, bad_heading, False, -1.0)
        tilted.step(1.20, None, False, 0.35)
        steer, speed, _ = tilted.step(1.64, None, False, 0.85)
        self.assertEqual(tilted.state, "CENTER_PRESTEER")
        self.assertGreater(steer, 0.0)
        self.assertEqual(speed, 0.0)

    def test_vertical_edge_outside_body_centre_needs_lateral_correction(self):
        for direction in (-1, 1):
            alignment = line_tracing.TapeAlignment()
            alignment.start(0.0, 0.6)
            edge = line_tracing.AlignmentEdge(0.0, (20, 0), (20, 119), 1.5 * direction)
            self.assertEqual(alignment.step(0.44, edge, False, 0.6),
                             (0.0, -line_tracing.ALIGN_REVERSE_PWM, line_tracing.ALIGN_REVERSE_MAX_S))
            self.assertEqual(alignment.step(0.80, edge, False, 0.2)[1], 0.0)
            steer, speed, pulse = alignment.step(1.24, edge, False, 0.2)
            self.assertEqual(alignment.state, "CENTER_FORWARD")
            self.assertGreater(steer * direction, 0)
            self.assertEqual(speed, line_tracing.ALIGN_FORWARD_PWM)
            self.assertLessEqual(pulse, line_tracing.ALIGN_REVERSE_MAX_S)

    def test_lower_tape_fragment_prompts_straight_retreat_then_return_to_red(self):
        far = self.left_edge()
        near = far.copy()
        near[:90] = 30
        near[40:72, 125:156] = (0, 0, 255)
        far[:30, 125:156] = (0, 0, 255)
        fragment = line_tracing.detect_alignment_edge(near, line_tracing.detect_light(near)["color_mask"])
        self.assertIsNotNone(fragment)
        self.assertIsNone(fragment.center_offset_cm)
        rows = self.run_tracing([near] * 21 + [far] * 13 + [near] * 25, "--center")
        reverse = [r for r in rows if r["state"] == "CENTER_BACK"]
        approach = [r for r in rows if r["state"] == "CENTER_APPROACH"]
        self.assertTrue(reverse and approach)
        self.assertTrue(all(r["angle"] == "94.0" for r in reverse + approach))
        self.assertTrue(all(float(r["red_bot"]) < float(rows[0]["red_bot"]) for r in approach))
        self.assertEqual(rows[-1]["state"], "STOP")
        self.assertEqual(rows[-1]["speed"], "0.0")

    def test_recovery_requires_a_bounded_pulse_and_a_settled_confirmation(self):
        recovery = line_tracing.LineRecovery()
        recovery.last_seen = (0.0, -8.0)
        self.assertTrue(recovery.start(0.0))
        self.assertEqual(recovery.step(0.26, False, False)[1:], (0.0, None))
        self.assertEqual(recovery.step(0.39, False, False)[1:],
                         (-line_tracing.ALIGN_REVERSE_PWM, line_tracing.ALIGN_REVERSE_MAX_S))
        self.assertEqual(recovery.step(0.42, True, False), (0.0, 0.0, None))
        self.assertEqual(recovery.step(0.62, True, False), (0.0, 0.0, None))
        recovery.step(0.68, True, False)
        self.assertEqual(recovery.state, "RECOVERY_SETTLE")
        recovery.step(0.72, True, False)
        self.assertEqual(recovery.state, "FOLLOW")
        self.assertFalse(recovery.start(0.72))

    def test_recovery_waits_stopped_for_late_tape_confirmation(self):
        frame = self.tape(50)
        lost = np.full_like(frame, 30)
        frames = [frame] * 3 + [lost] * 17 + [frame] * 4 + [lost] * 17 + [frame] * 12
        rows = self.run_tracing(frames, "--recover-line")
        self.assertEqual(rows[20]["state"], "RECOVERY_SETTLE")
        self.assertTrue(all(r["state"] == "RECOVERY_SETTLE" and float(r["speed"]) == 0
                            for r in rows[20:42]))
        self.assertEqual(rows[42]["state"], "FOLLOW")
        self.assertTrue(any(float(r["speed"]) > 0 for r in rows[43:]))

    def test_shadowed_bluish_bottom_tape_is_still_detected(self):
        frame = self.tape(72, 0.25)
        # Replicate the bluish car-body shadow observed near the bottom rows (S ~ 105).
        shadow = frame[98:]
        tape_px = shadow[..., 0] > 100
        shadow[tape_px] = (170, 140, 100)
        line = line_tracing.detect_line(frame)
        self.assertTrue(line["found"])
        self.assertEqual(line["edge"], "")

    def test_slanted_clipped_tape_above_two_bottom_bands_is_detected(self):
        # 30-degree slanted tape whose right edge leaves the frame around row 80.
        frame = self.tape(86, 0.58)
        line = line_tracing.detect_line(frame)
        self.assertTrue(line["found"])
        self.assertEqual(line["edge"], "right")
        self.assertGreater(line["lateral_mm"], 0)

    def test_straight_damping_does_not_trim_large_heading_or_corner_wheel_angles(self):
        controller = line_tracing.CurveSteering(0.18, 0.219)
        angled_path = line_tracing.VisibleTapePath(0.012, 0.046, -0.005, -0.5, 0.0, np.empty(0))
        wheel = math.radians(-5.5)
        self.assertEqual(controller.soften_straight(angled_path, wheel, False), wheel)
        corner_path = line_tracing.VisibleTapePath(0.002, 0.046, -0.015, -1.8, 0.0, np.empty(0))
        corner_wheel = math.radians(-13.0)
        self.assertEqual(controller.soften_straight(corner_path, corner_wheel, False), corner_wheel)

    def test_widen_corner_eases_moderate_bends_and_preserves_tight_apexes(self):
        controller = line_tracing.CurveSteering(0.18, 0.219)
        for sign in (-1, 1):
            # Moderate bend with car riding inside the curve widens smoothly without flipping sign.
            moderate = line_tracing.VisibleTapePath(-0.003 * sign, 0.046, 0.014 * sign, 1.0 * sign, 0.0, np.empty(0))
            wheel = controller.wheel_angle(moderate)
            widened = controller.widen_corner(moderate, wheel, False)
            self.assertGreater(widened * sign, 0)
            self.assertLess(abs(widened), abs(wheel))
            # Unwinding curvature (opposite to turn direction, e.g. corner exit) still widens smoothly.
            unwinding = line_tracing.VisibleTapePath(-0.003 * sign, 0.046, 0.014 * sign, -3.6 * sign, 0.0, np.empty(0))
            unwound = controller.widen_corner(unwinding, wheel, False)
            self.assertGreater(unwound * sign, 0)
            self.assertLess(abs(unwound), abs(wheel))
            # Tight apex, clipped frame, short preview, or already outside the bend must not be widened.
            tight = line_tracing.VisibleTapePath(-0.003 * sign, 0.046, 0.014 * sign, 4.0 * sign, 0.0, np.empty(0))
            self.assertEqual(controller.widen_corner(tight, wheel, False), wheel)
            self.assertEqual(controller.widen_corner(moderate, wheel, True), wheel)
            short = line_tracing.VisibleTapePath(-0.003 * sign, 0.028, 0.014 * sign, 1.0 * sign, 0.0, np.empty(0))
            self.assertEqual(controller.widen_corner(short, wheel, False), wheel)
            already_out = line_tracing.VisibleTapePath(0.012 * sign, 0.046, 0.014 * sign, 1.0 * sign, 0.0, np.empty(0))
            self.assertEqual(controller.widen_corner(already_out, wheel, False), wheel)
            # After the first reverse recovery, corners widen further while keeping tight-apex and outside guards.
            post_rec = controller.widen_corner(moderate, wheel, False, after_recovery=True)
            self.assertGreater(post_rec * sign, 0)
            self.assertLess(abs(post_rec), abs(widened))
            medium_preview = line_tracing.VisibleTapePath(-0.003 * sign, 0.036, 0.014 * sign, 1.0 * sign, 0.0, np.empty(0))
            med_wheel = controller.wheel_angle(medium_preview)
            self.assertEqual(controller.widen_corner(medium_preview, med_wheel, False), med_wheel)
            self.assertLess(abs(controller.widen_corner(medium_preview, med_wheel, False, after_recovery=True)),
                            abs(med_wheel))
            self.assertEqual(controller.widen_corner(tight, wheel, False, after_recovery=True), wheel)
            self.assertEqual(controller.widen_corner(short, wheel, False, after_recovery=True), wheel)
            far_out = line_tracing.VisibleTapePath(0.016 * sign, 0.046, 0.014 * sign, 1.0 * sign, 0.0, np.empty(0))
            self.assertEqual(controller.widen_corner(far_out, wheel, False, after_recovery=True), wheel)

    def test_go_phase_runs_at_max_pwm_for_half_second(self):
        self.assertEqual(line_tracing.SPEED_GO, 100)
        self.assertEqual(line_tracing.GO_DRIVE_S, 0.5)
        green_only = np.full((line_tracing.PROC_H, line_tracing.PROC_W, 3), 30, dtype=np.uint8)
        green_only[:40, 20:100] = (0, 255, 0)
        rows = self.run_tracing([green_only] * 30)
        go_rows = [r for r in rows if r["state"] == "GO"]
        self.assertTrue(go_rows)
        self.assertTrue(all(float(r["speed"]) == 100.0 and float(r["steer"]) == 0.0 for r in go_rows))
        self.assertAlmostEqual(float(go_rows[-1]["t"]) - float(go_rows[0]["t"]), 0.5, delta=0.05)

    def test_start_centres_the_wheels_then_drives_straight_before_following(self):
        blank = np.full((line_tracing.PROC_H, line_tracing.PROC_W, 3), 30, dtype=np.uint8)
        rows = self.run_tracing([blank] * 40, "--start-straight-s", "0.5")
        settle = line_tracing.START_SETTLE_S
        start = [r for r in rows if r["state"] == "START"]
        self.assertTrue(all(float(r["steer"]) == 0.0 for r in start))
        self.assertTrue(all(float(r["speed"]) == 0.0 for r in start if float(r["t"]) < settle))
        moving = [r for r in start if float(r["t"]) >= settle]
        self.assertTrue(moving)
        self.assertTrue(all(float(r["speed"]) == line_tracing.SPEED_START for r in moving))
        self.assertAlmostEqual(float(moving[-1]["t"]) - float(moving[0]["t"]), 0.5, delta=0.05)
        follow = next(i for i, r in enumerate(rows) if r["state"] == "FOLLOW")
        self.assertTrue(all(r["state"] == "FOLLOW" for r in rows[follow:]))
        self.assertEqual(float(rows[follow]["speed"]), 0.0)       # no tape in view: FOLLOW waits

    def test_start_straight_is_off_for_image_replay_by_default(self):
        blank = np.full((line_tracing.PROC_H, line_tracing.PROC_W, 3), 30, dtype=np.uint8)
        self.assertEqual(self.run_tracing([blank])[0]["state"], "FOLLOW")

    def test_green_hands_the_stopped_car_to_on_green_without_sprint(self):
        green_only = np.full((line_tracing.PROC_H, line_tracing.PROC_W, 3), 30, dtype=np.uint8)
        green_only[:40, 20:100] = (0, 255, 0)
        seen = []

        def on_green(car, dry, tape_heading_rad):
            seen.append((car.speed, car.angle, dry, car.motor_timer))

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            images = root / "images"
            images.mkdir()
            for index in range(30):
                self.assertTrue(cv2.imwrite(str(images / f"{index:02}.png"), green_only))
            with (patch.object(line_tracing, "__file__", str(root / "line_tracing.py")),
                  redirect_stdout(io.StringIO())):
                line_tracing.main(argv=["--images", str(images)], on_green=on_green)
        # once, on the first GO frame: no sprint, motor stopped (servo not yet commanded this frame)
        self.assertEqual(len(seen), 1)
        self.assertEqual(seen[0][0], 0.0)

    def test_supply_voltage_scales_the_motor_duty_to_the_12v_mean_voltage(self):
        self.assertAlmostEqual(line_tracing.motor_duty(-28, 12 / 13), 28 * 12 / 13)
        self.assertEqual(line_tracing.motor_duty(100, 1.0), 100.0)
        self.assertEqual(line_tracing.motor_duty(100, 1.1), 100.0)
        self.assertEqual(line_tracing.supply_duty_scale(12.0), 1.0)
        self.assertAlmostEqual(line_tracing.supply_duty_scale(13.0), 12 / 13 * 0.973)
        self.assertAlmostEqual(line_tracing.supply_duty_scale(14.0), 12 / 14 * 0.96)
        self.assertAlmostEqual(line_tracing.supply_duty_scale(13.5), 12 / 13.5 * 0.9665)
        self.assertEqual(line_tracing.supply_duty_scale(11.0), 12 / 11)
        seen = []
        green = np.full((line_tracing.PROC_H, line_tracing.PROC_W, 3), 30, dtype=np.uint8)
        green[:40, 20:100] = (0, 255, 0)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            images = root / "images"
            images.mkdir()
            for index in range(6):
                self.assertTrue(cv2.imwrite(str(images / f"{index:02}.png"), green))
            with (patch.object(line_tracing, "__file__", str(root / "line_tracing.py")),
                  redirect_stdout(io.StringIO())):
                for volts, scale in (("14", 12 / 14 * 0.96), ("13", 12 / 13 * 0.973), ("12", 1.0)):
                    line_tracing.main(argv=["--images", str(images), "--battery-v", volts],
                                      on_green=lambda car, dry, h: seen.append(car.duty_scale))
                    self.assertAlmostEqual(seen[-1], scale)
                with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
                    line_tracing.main(argv=["--images", str(images), "--battery-v", "24"])

    def test_red_stop_cuts_early_sets_wheels_along_tape_and_hands_heading_to_racing(self):
        tilted = self.tape(70, 0.15)                     # tape leans left going up: heading < 0
        faint = tilted.copy()
        faint[:10, 125:140] = (0, 0, 255)                # 150 px: RED_STOP_FRAC <= red < LIGHT_MIN_FRAC
        red = tilted.copy()
        red[:40, 100:160] = (0, 0, 255)
        green = np.full_like(tilted, 30)
        green[:40, 20:100] = (0, 255, 0)
        frames = [tilted] * 8 + [faint] * 2 + [red] * 4 + [green] * 4
        seen = []
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            images = root / "images"
            images.mkdir()
            for index, frame in enumerate(frames):
                self.assertTrue(cv2.imwrite(str(images / f"{index:02}.png"), frame))
            with (patch.object(line_tracing, "__file__", str(root / "line_tracing.py")),
                  redirect_stdout(io.StringIO())):
                line_tracing.main(argv=["--images", str(images), "--curve-follow", "--lens-to-rear-axle-mm", "243"],
                                  on_green=lambda car, dry, h: seen.append(h))
            log_path, = root.glob("logs/*/log.csv")
            with log_path.open(newline="") as log:
                rows = list(csv.DictReader(log))
        self.assertTrue(line_tracing.RED_STOP_FRAC <= float(rows[8]["red"]) < line_tracing.LIGHT_MIN_FRAC)
        self.assertEqual((rows[8]["state"], float(rows[8]["speed"])), ("FOLLOW", 0.0))   # motor cut at once
        self.assertEqual(rows[9]["state"], "STOP")                                        # before 3 % red
        heading = math.atan(-0.15)
        self.assertEqual(len(seen), 1)
        self.assertAlmostEqual(seen[0], heading, delta=math.radians(2))                  # raw heading handed over
        stop_angle = float(rows[12]["angle"])
        self.assertLess(stop_angle, line_tracing.SERVO_CENTER)                           # wheels turned left
        steer_full = (stop_angle - line_tracing.SERVO_CENTER) / line_tracing.STEER_RANGE
        self.assertGreater(steer_full, -0.5)                                              # half heading: mild
        self.assertTrue(all(float(r["speed"]) == 0.0 for r in rows[8:]))

    def test_wait_green_only_watches_the_light_then_hands_over(self):
        # Course-only start: placed at the light, no tape in view; tape-like frames are ignored.
        tape = self.tape(70)
        red = np.full_like(tape, 30)
        red[:40, 100:160] = (0, 0, 255)
        green = np.full_like(tape, 30)
        green[:40, 20:100] = (0, 255, 0)
        frames = [tape] * 4 + [red] * 3 + [green] * 4
        seen = []
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            images = root / "images"
            images.mkdir()
            for index, frame in enumerate(frames):
                self.assertTrue(cv2.imwrite(str(images / f"{index:02}.png"), frame))
            with (patch.object(line_tracing, "__file__", str(root / "line_tracing.py")),
                  redirect_stdout(io.StringIO())):
                line_tracing.main(argv=["--images", str(images), "--wait-green"],
                                  on_green=lambda car, dry, h: seen.append(h))
            log_path, = root.glob("logs/*/log.csv")
            with log_path.open(newline="") as log:
                rows = list(csv.DictReader(log))
        self.assertEqual(seen, [None])                                   # no tape heading
        self.assertTrue(all(r["state"] == "STOP" for r in rows))         # first green frame still waits
        self.assertTrue(all(float(r["speed"]) == 0.0 for r in rows))     # never drives
        self.assertTrue(all(float(r["angle"]) == line_tracing.SERVO_CENTER for r in rows))
        self.assertEqual(len(rows), 8)                                   # hand-off on the 2nd green frame
        with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
            line_tracing.main(argv=["--images", str(images), "--wait-green", "--no-light"])

    def test_recovery_resumes_forward_on_stable_clipped_tape_after_settle(self):
        full = self.tape(50)
        lost = np.full_like(full, 30)
        clipped = self.tape(115, 0.14)
        frames = [full] * 3 + [lost] * 17 + [full] + [clipped] * 16
        rows = self.run_tracing(frames, "--curve-follow", "--lens-to-rear-axle-mm", "243", "--recover-line")
        self.assertEqual(rows[20]["state"], "RECOVERY_SETTLE")
        resumed = next((i for i in range(21, len(rows)) if rows[i]["state"] == "FOLLOW"), None)
        self.assertIsNotNone(resumed)
        self.assertEqual(rows[resumed]["recovery_reason"], "clipped line confirmed after reverse")
        self.assertTrue(any(float(r["speed"]) == line_tracing.SPEED_CURVE for r in rows[resumed + 1:]))
