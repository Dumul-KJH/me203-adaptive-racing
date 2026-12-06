"""Hardware-free coverage for downward camera perception and line following."""
import csv
import io
import tempfile
import unittest
from contextlib import redirect_stdout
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
                    self.assertIsNone(line_tracing.tape_pose(line, line_tracing.LENS_TO_BODY_CENTER_CM))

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
