"""Record the on-board camera (and optionally the ultrasonics) without driving.

Uses line_tracing_low_mount.PiCam (Picamera2 640x480 BGR, 30 fps lock) exactly
as the line and racing code open it. Frames are stored as captured (upside
down: the line/racing code rotates by 180 deg), so replay sees the same input.

    # Push the car by hand along the track: video + ultrasonics in sync
    python3 -m racing.field.camera_record --seconds 60 --with-sonar --label lap-hand
    # Floor marks for camera calibration: also save every 15th frame as JPEG
    python3 -m racing.field.camera_record --seconds 10 --stills-every 15 --label floor-grid
    # Traffic light / stop position images
    python3 -m racing.field.camera_record --seconds 20 --stills-every 10 --label light-red

Exports for B's tools:
    python3 -m racing.field.replay frames logs/field/<run> --out logs/field/<run>_frames --every 3
    python3 racing/course/line_tracing_low_mount.py --images logs/field/<run>_frames --images-raw --save-every 1

The recorder drops frames instead of blocking when the SD card is slow; the
drop count is in summary.json and frames.csv.
"""
import argparse
from pathlib import Path

from racing.field.hardware import open_hardware, percentile
from racing.field.hooks import RecordingSonar
from racing.field.recorder import RunRecorder, new_run_dir, read_csv

DEFAULT_BASE = Path("logs/field")


def record(hw, rec, seconds: float, with_sonar: bool, stills_every: int, stills_dir: Path) -> int:
    clock = hw.clock
    names = list(hw.sonar.names) if (with_sonar and hw.sonar is not None) else []
    end = clock() + seconds
    frame_id = 0
    while clock() < end:
        start = clock()
        frame = hw.camera.read()
        captured = clock()
        if frame is None:
            rec.event("camera_none")
            continue
        frame_id += 1
        rec.frame(frame, frame_id, start, captured)
        if stills_every and frame_id % stills_every == 0:
            import cv2
            cv2.imwrite(str(stills_dir / f"{frame_id:06d}.jpg"), frame)
        if names:
            hw.sonar.read(names[frame_id % len(names)])     # one sensor per frame, like run_course
    return frame_id


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Camera (+ ultrasonic) recorder, no driving")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--with-sonar", action="store_true", help="also read left/front/right, one per frame")
    ap.add_argument("--stills-every", type=int, default=0, help="also save every Nth frame as JPEG")
    ap.add_argument("--no-video", action="store_true", help="only stills / timing, no video file")
    ap.add_argument("--fps", type=float, default=30.0, help="video file frame rate (metadata only)")
    ap.add_argument("--video-every", type=int, default=1, help="write every Nth frame to the video")
    ap.add_argument("--label", default="camera")
    ap.add_argument("--out-base", type=Path, default=DEFAULT_BASE)
    ap.add_argument("--pc-fake", action="store_true")
    args = ap.parse_args(argv)
    if not 0 < args.seconds <= 600 or args.stills_every < 0 or args.video_every < 1:
        ap.error("--seconds in (0, 600], --stills-every >= 0, --video-every >= 1")
    run_dir = new_run_dir(args.out_base, args.label)
    stills = run_dir / "stills"
    if args.stills_every:
        stills.mkdir()
    sensors = ("left", "front", "right") if args.with_sonar else ()
    hw = open_hardware(args.pc_fake, dry=True, sensors=sensors, camera=True, motor=False, max_range_m=3.0)
    rec = RunRecorder(run_dir, clock=hw.clock, video=not args.no_video, video_fps=args.fps / args.video_every,
                      video_every=args.video_every,
                      metadata={"tool": "camera_record", "args": vars(args), "pc_fake": args.pc_fake,
                                "frame_orientation": "as captured by PiCam (rotate 180 deg for the "
                                                     "line / racing pipelines)",
                                "frame_times": "read_start_s / captured_at_s = clock before / after "
                                               "PiCam.read(); not the sensor exposure time"})
    if hw.sonar is not None:
        hw.sonar = RecordingSonar(hw.sonar, rec)
    rec.set_phase("CAMERA_RECORD")
    frames = 0
    try:
        frames = record(hw, rec, args.seconds, args.with_sonar, args.stills_every, stills)
    except KeyboardInterrupt:
        print("\nCtrl+C")
    finally:
        hw.close()
        summary = rec.close({"frames_read": frames})
    rows = sorted(read_csv(run_dir / "frames.csv"), key=lambda r: int(r["frame_id"]))
    times = [float(r["captured_at_s"]) for r in rows]
    gaps = [b - a for a, b in zip(times, times[1:])]
    read_ms = [(float(r["captured_at_s"]) - float(r["read_start_s"])) * 1e3 for r in rows]
    if gaps:
        print(f"frames {len(rows)}, fps {len(gaps) / (times[-1] - times[0]):.1f}, "
              f"gap p95 {percentile(gaps, 0.95) * 1e3:.1f} ms, read p95 {percentile(read_ms, 0.95):.1f} ms")
    print(f"video: {summary.get('video')}, dropped {summary.get('frames_dropped')}")
    print("log:", run_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
