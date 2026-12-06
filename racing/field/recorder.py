"""Non-blocking run recorder: bounded queues and background writer threads.

The control loop only calls ``log()``, ``frame()`` and ``event()``. They never
wait: when a queue is full the item is dropped and counted, so a slow SD card
or video encoder can not delay steering or stopping.

Run directory layout (docs/TESTING.md log contract, plus actuator/line files):
    config.json      metadata written at start (git SHA, argv, parameters)
    ultrasonic.csv   every ultrasonic read: send time, status, distance, read time
    control.csv      every controller step: inputs, TrackState, command, mode
    actuator.csv     every Car.steer / Car.drive call and the value actually applied
    line.csv         line-tracing vision results (line stage only)
    finish.csv       stop / centring at the light: side walls (cm), centre offset, command
    command.csv      experiment races: command -> Car.steer / servo requested+applied / duty (steering map)
    frames.csv       every camera frame: id, capture times, video index or drop
    events.csv       phase changes, stops, operator checks
    video.mp4        frames as captured (raw orientation, see config.json)
    summary.json     counts, drops and timing written at close

Times are ``time.monotonic()`` seconds of the same process (``t``), so every
file can be joined on time. Raw logs and video stay out of git (logs/ ignored).
"""
import csv
import json
import platform
import os
import queue
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Dict, Optional

ROOT = Path(__file__).resolve().parents[2]

STREAMS: Dict[str, list] = {
    "ultrasonic": ["t", "phase", "seq", "sensor", "status", "distance_m", "captured_at_s",
                   "read_start_s", "read_end_s", "read_ms"],
    "control": ["t", "phase", "controller", "step", "now_s", "mode", "stop_reason", "motor_pwm",
                "steering_rad", "compute_ms",
                "left_status", "left_m", "left_captured_at_s",
                "front_status", "front_m", "front_captured_at_s",
                "right_status", "right_m", "right_captured_at_s",
                "track_valid", "track_captured_at_s", "track_confidence", "track_lateral_error_m",
                "track_heading_error_rad", "track_curvature_inv_m", "track_corner_distance_m",
                "track_centerline", "track_left_boundary", "track_right_boundary", "detail"],
    "actuator": ["t", "phase", "call", "requested", "servo_angle_deg", "servo_duty_pct",
                 "motor_duty_pct", "direction", "dry"],
    "line": ["t", "phase", "found", "e_y", "e_psi_rad", "lateral_cm", "red", "red_bot",
             "green", "green_bot", "state", "partial", "end_cm", "threshold", "floor_median", "why_not_found"],
    "finish": ["t", "phase", "now_s", "state", "sonar_left_cm", "sonar_right_cm", "centre_rear_cm",
               "heading_deg", "tries", "steer", "speed"],
    "command": ["t", "phase", "motor_pwm", "steering_rad", "car_steer", "side", "steer_saturated", "full_lock",
                "servo_requested_deg", "servo_applied_deg", "servo_clipped", "wheel_expected_rad",
                "wheel_provenance", "duty_requested", "duty_applied", "duty_floor_raised", "duty_capped"],
    "frames": ["t", "phase", "frame_id", "read_start_s", "captured_at_s", "video_index", "dropped",
               "skipped", "width", "height"],
    "events": ["t", "phase", "event", "detail"],
}


def git_info() -> dict:
    def git(*cmd):
        try:
            return subprocess.check_output(["git", "-C", str(ROOT), *cmd], text=True,
                                           stderr=subprocess.DEVNULL).strip()
        except (OSError, subprocess.CalledProcessError):
            return "unavailable"
    return {"commit": git("rev-parse", "HEAD"), "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "dirty": git("status", "--porcelain") not in ("", "unavailable")}


def new_run_dir(base: Path, label: str = "") -> Path:
    """logs/field/<YYYYmmdd_HHMMSS>[_label]; never reuses an existing folder."""
    safe = "".join(ch if ch.isalnum() or ch in "-_" else "-" for ch in label)[:40]
    name = time.strftime("%Y%m%d_%H%M%S") + (f"_{safe}" if safe else "")
    path = Path(base) / name
    suffix = 1
    while path.exists():
        path = Path(base) / f"{name}_{suffix}"
        suffix += 1
    path.mkdir(parents=True)
    return path


class _VideoSink:
    """Writes frames with OpenCV; falls back to MJPG/AVI, then to no video."""

    def __init__(self, run_dir: Path, fps: float):
        self.run_dir, self.fps = run_dir, fps
        self.writer = None
        self.path = None
        self.error = None
        self.written = 0

    def write(self, image) -> Optional[int]:
        if self.error is not None:
            return None
        if self.writer is None:
            try:
                import cv2
            except ImportError:
                self.error = "opencv not installed"
                return None
            height, width = image.shape[:2]
            for name, codec in (("video.mp4", "mp4v"), ("video.avi", "MJPG")):
                writer = cv2.VideoWriter(str(self.run_dir / name), cv2.VideoWriter_fourcc(*codec),
                                         self.fps, (width, height))
                if writer.isOpened():
                    self.writer, self.path = writer, name
                    break
                writer.release()
            if self.writer is None:
                self.error = "no working video codec"
                return None
        self.writer.write(image)
        self.written += 1
        return self.written - 1

    def close(self):
        if self.writer is not None:
            self.writer.release()


class RunRecorder:
    def __init__(self, run_dir: Path, metadata: Optional[dict] = None,
                 clock: Callable[[], float] = time.monotonic, queue_size: int = 4096,
                 frame_queue_size: int = 8, video: bool = True, video_fps: float = 30.0,
                 video_every: int = 1, flush_every_s: float = 0.5,
                 sync_every_s: float = 1.0):
        if video_every < 1:
            raise ValueError("video_every must be >= 1")
        self.video_every = video_every
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.clock = clock
        self.phase = "INIT"
        self.started_at = clock()
        self.counts = {name: 0 for name in STREAMS}
        self.drops = {name: 0 for name in STREAMS}
        self.frames_seen = self.frames_dropped = 0
        self.flush_every_s = flush_every_s
        self.sync_every_s = sync_every_s
        self.sync_errors = 0
        self._rows: "queue.Queue" = queue.Queue(maxsize=queue_size)
        self._frames: "queue.Queue" = queue.Queue(maxsize=frame_queue_size)
        self._video = _VideoSink(self.run_dir, video_fps) if video else None
        self._closed = False
        self._lock = threading.Lock()
        meta = {"created": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "clock": "time.monotonic",
                "started_at_s": self.started_at, "git": git_info(), "python": sys.version,
                "host": platform.node(), "argv": sys.argv}
        meta.update(metadata or {})
        (self.run_dir / "config.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False,
                                                             default=str) + "\n")
        self._files = {}
        self._writers = {}
        for name, fields in STREAMS.items():
            f = open(self.run_dir / f"{name}.csv", "w", newline="")
            w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore", restval="")
            w.writeheader()
            self._files[name], self._writers[name] = f, w
        self._row_thread = threading.Thread(target=self._row_loop, name="recorder-rows", daemon=True)
        self._frame_thread = threading.Thread(target=self._frame_loop, name="recorder-frames", daemon=True)
        self._row_thread.start()
        self._frame_thread.start()

    # ---- called from the control loop: never blocks ---------------------
    def log(self, stream: str, **row) -> bool:
        if stream not in STREAMS:
            raise KeyError(stream)
        if self._closed:
            return False
        row.setdefault("t", self.clock())
        row.setdefault("phase", self.phase)
        try:
            self._rows.put_nowait((stream, row))
            return True
        except queue.Full:
            with self._lock:
                self.drops[stream] += 1
            return False

    def event(self, name: str, detail="") -> bool:
        if not isinstance(detail, str):
            detail = json.dumps(detail, ensure_ascii=False, default=str)
        return self.log("events", event=name, detail=detail)

    def set_phase(self, phase: str) -> None:
        if phase != self.phase:
            self.phase = phase
            self.event("phase", phase)

    def frame(self, image, frame_id: int, read_start_s: float, captured_at_s: float) -> bool:
        """Queue a camera frame for the video. The frame array must not be modified later."""
        if self._closed:
            return False
        self.frames_seen += 1
        height, width = (image.shape[:2] if hasattr(image, "shape") else ("", ""))
        row = {"t": captured_at_s, "phase": self.phase, "frame_id": frame_id, "read_start_s": read_start_s,
               "captured_at_s": captured_at_s, "width": width, "height": height}
        if self._video is None or self.frames_seen % self.video_every:
            row.update(dropped=0, skipped=1, video_index="")
            return self.log("frames", **row)
        try:
            self._frames.put_nowait((image, row))
            return True
        except queue.Full:
            with self._lock:
                self.frames_dropped += 1
            row.update(dropped=1, video_index="")
            self.log("frames", **row)
            return False

    # ---- background threads ---------------------------------------------
    def _sync_rows(self):
        # SD-card sync is confined to the background row writer.
        for f in self._files.values():
            try:
                f.flush()
                os.fsync(f.fileno())
            except OSError:
                self.sync_errors += 1

    def _row_loop(self):
        last_flush = last_sync = time.monotonic()
        if self.sync_every_s > 0:
            try:
                with (self.run_dir / "config.json").open("rb") as config:
                    os.fsync(config.fileno())
                self._sync_rows()
                fd = os.open(self.run_dir, os.O_RDONLY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)
            except OSError:
                self.sync_errors += 1
        while True:
            try:
                item = self._rows.get(timeout=0.2)
            except queue.Empty:
                item = None
            if item is not None:
                if item is _STOP:
                    break
                stream, row = item
                self._writers[stream].writerow(row)
                self.counts[stream] += 1
            if time.monotonic() - last_flush >= self.flush_every_s:
                for f in self._files.values():
                    f.flush()
                last_flush = time.monotonic()
            if self.sync_every_s > 0 and time.monotonic() - last_sync >= self.sync_every_s:
                self._sync_rows()
                last_sync = time.monotonic()
        if self.sync_every_s > 0:
            self._sync_rows()
        else:
            for f in self._files.values():
                f.flush()

    def _frame_loop(self):
        while True:
            item = self._frames.get()
            if item is _STOP:
                break
            image, row = item
            index = self._video.write(image)
            row.update(dropped=0 if index is not None else 1, video_index="" if index is None else index)
            if index is None:
                with self._lock:
                    self.frames_dropped += 1
            try:
                self._rows.put(("frames", row), timeout=1.0)   # writer thread only, may wait
            except queue.Full:
                with self._lock:
                    self.drops["frames"] += 1

    def close(self, extra: Optional[dict] = None) -> dict:
        if self._closed:
            return {}
        self.event("recorder_close")
        self._closed = True
        for q, thread in ((self._frames, self._frame_thread), (self._rows, self._row_thread)):
            # Never hang on exit: a dead writer thread can leave its queue full.
            while thread.is_alive():
                try:
                    q.put(_STOP, timeout=0.5)
                    break
                except queue.Full:
                    continue
            thread.join(timeout=30)
        for f in self._files.values():
            f.close()
        if self._video is not None:
            self._video.close()
        summary = {"duration_s": self.clock() - self.started_at, "rows_written": self.counts,
                   "rows_dropped": self.drops, "sync_errors": self.sync_errors,
                   "frames_seen": self.frames_seen,
                   "frames_dropped": self.frames_dropped,
                   "video": None if self._video is None else {"file": self._video.path,
                                                              "written": self._video.written,
                                                              "error": self._video.error},
                   "threads_finished": not (self._row_thread.is_alive() or self._frame_thread.is_alive())}
        summary.update(extra or {})
        (self.run_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False,
                                                              default=str) + "\n")
        return summary

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


_STOP = object()


def read_csv(path: Path) -> list:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))
