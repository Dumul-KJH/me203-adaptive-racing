"""Record keyboard driving over SSH and replay the full recording on the Pi."""
import argparse
import csv
import math
import os
from pathlib import Path
import select
import shlex
import subprocess
import sys
import time

LOW_DUTY = 30.0
DEFAULT_BOOST_DUTY = 80.0
WATCHDOG_S = 0.25
POLL_S = 0.04
FRONT_POLL_S = 0.06
MAX_RUN_S = 300.0
HEADER = ("elapsed_s", "steer", "duty")
STOP = (0.0, 0.0)


def keyboard(host, repo, output, boost_duty):
    import tkinter as tk

    command = (f"cd {shlex.quote(repo)} && python3 -m racing.fusion.teach_repeat "
               f"record {shlex.quote(output)} --boost-duty {boost_duty:g}")
    with subprocess.Popen(["ssh", "-T", host, command], stdin=subprocess.PIPE,
                          text=True, bufsize=1) as ssh:
        root = tk.Tk()
        root.title("ME203 teach and repeat")
        keys = set()
        status = tk.StringVar(value="Click here to focus. Release ↑ to stop.")
        tk.Label(root, text="↑ forward   Ctrl+↑ boost   ←/→ steer   Esc finish",
                 padx=24, pady=20).pack()
        tk.Label(root, textvariable=status, pady=12).pack()

        def press(event):
            keys.add(event.keysym)

        def release(event):
            keys.discard(event.keysym)

        def finish(event=None):
            root.destroy()

        def send():
            forward = int("Up" in keys)
            steer = int("Right" in keys) - int("Left" in keys)
            boost = int(bool(keys.intersection(("Control_L", "Control_R"))))
            try:
                ssh.stdin.write(f"{forward} {steer} {boost}\n")
                ssh.stdin.flush()
            except (BrokenPipeError, OSError):
                finish()
                return
            status.set(f"{'Boost' if boost and forward else 'Forward' if forward else 'Stopped'}"
                       f"   Steering: {steer:+d}")
            root.after(round(POLL_S * 1000), send)

        root.bind("<KeyPress>", press)
        root.bind("<KeyRelease>", release)
        root.bind("<FocusOut>", lambda event: keys.clear())
        root.bind("<Escape>", finish)
        root.protocol("WM_DELETE_WINDOW", finish)
        root.after(0, send)
        try:
            root.mainloop()
        finally:
            ssh.stdin.close()
            try:
                ssh.wait(timeout=5)
            except subprocess.TimeoutExpired:
                ssh.terminate()


def apply(car, state):
    steer, duty = state
    if duty == 0:
        car.drive(0)
    car.steer(steer)
    if duty:
        car.drive(duty)


def front_clear(sonar, minimum):
    from racing.interfaces import RangeStatus

    sample = sonar.read("front")
    return (sample.status == RangeStatus.TIMEOUT
            or (sample.status == RangeStatus.OK and sample.distance_m > minimum))


def record(car, sonar, stop_distance, cap, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    started = last_packet = time.monotonic()
    first_motion = None
    next_front = started
    clear = False
    buffer = b""
    current = STOP
    fd = sys.stdin.fileno()
    with path.open("x", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(HEADER)
        try:
            while time.monotonic() - started < MAX_RUN_S:
                now = time.monotonic()
                if now >= next_front:
                    clear = front_clear(sonar, stop_distance)
                    next_front = now + FRONT_POLL_S
                if current[1] and not clear:
                    print("Front stop. Recording ended.", flush=True)
                    break
                if current[1] and now - last_packet > WATCHDOG_S:
                    print("Keyboard link lost. Recording ended.", flush=True)
                    break
                ready, _, _ = select.select([fd], [], [], POLL_S)
                if not ready:
                    continue
                chunk = os.read(fd, 4096)
                if not chunk:
                    break
                lines = (buffer + chunk).split(b"\n")
                buffer = lines.pop()
                if len(buffer) > 32:
                    break
                if lines:
                    line = lines[-1]
                    fields = line.split()
                    if len(fields) != 3 or fields[0] not in (b"0", b"1") or (
                            fields[1] not in (b"-1", b"0", b"1") or fields[2] not in (b"0", b"1")):
                        raise ValueError("Invalid keyboard packet")
                    forward, steer, boost = map(int, fields)
                    last_packet = time.monotonic()
                    if forward and not clear:
                        if first_motion is not None:
                            return
                        continue
                    duty = (cap if boost else min(LOW_DUTY, cap)) if forward else 0.0
                    command = float(steer), duty
                    if first_motion is None and duty:
                        first_motion = last_packet
                        print(f"Recording to {path}", flush=True)
                    if command != current:
                        apply(car, command)
                        current = command
                        if first_motion is not None:
                            writer.writerow((last_packet - first_motion, *command))
                            handle.flush()
        finally:
            car.drive(0)
            if first_motion is not None:
                writer.writerow((time.monotonic() - first_motion, *STOP))
                handle.flush()


def load_recording(path, cap):
    with path.open(newline="") as handle:
        reader = csv.reader(handle)
        if tuple(next(reader, ())) != HEADER:
            raise ValueError("Invalid recording header")
        rows = [tuple(map(float, row)) for row in reader]
    previous = -1.0
    for elapsed, steer, duty in rows:
        if not (math.isfinite(elapsed) and previous <= elapsed <= MAX_RUN_S + 1
                and -1 <= steer <= 1 and 0 <= duty <= cap):
            raise ValueError("Invalid timestamp, steering or duty in recording")
        previous = elapsed
    if len(rows) < 2 or rows[0][0] != 0 or rows[0][2] == 0 or rows[-1][1:] != STOP:
        raise ValueError("Recording needs a moving start and a final stop")
    return rows


def replay(car, sonar, stop_distance, rows):
    start = time.monotonic()
    next_front = start
    clear = False
    index = 0
    active = STOP
    while index < len(rows):
        now = time.monotonic()
        if now >= next_front:
            clear = front_clear(sonar, stop_distance)
            next_front = now + FRONT_POLL_S
            now = time.monotonic()
        if active[1] and not clear:
            print("Front stop. Replay aborted.", flush=True)
            return
        while index < len(rows) and rows[index][0] <= now - start:
            _, steer, duty = rows[index]
            index += 1
            if duty and not clear:
                print("Front stop. Replay aborted.", flush=True)
                return
            active = steer, duty
            apply(car, active)
        time.sleep(.005)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    keys = modes.add_parser("keyboard")
    keys.add_argument("--host", default="Raspberrypi")
    keys.add_argument("--repo", default="me203-teach-repeat", help="Pi path relative to SSH home")
    keys.add_argument("--output", default="racing/fusion/logs/manual-three-laps.csv")
    keys.add_argument("--boost-duty", type=float, default=DEFAULT_BOOST_DUTY)
    for mode in ("record", "replay"):
        sub = modes.add_parser(mode)
        sub.add_argument("path", type=Path)
        sub.add_argument("--boost-duty", type=float, default=DEFAULT_BOOST_DUTY)
        if mode == "replay":
            sub.add_argument("--check", action="store_true")
    args = parser.parse_args()
    if not LOW_DUTY <= args.boost_duty <= 100:
        parser.error("--boost-duty must be between 30 and 100 percent")
    if args.mode == "keyboard":
        keyboard(args.host, args.repo, args.output, args.boost_duty)
        return

    from racing.fusion.params import FusionParams, HardwareParams
    hw, fusion = HardwareParams(), FusionParams()
    if args.mode == "replay":
        rows = load_recording(args.path, args.boost_duty)
        print(f"{len(rows)} commands, {rows[-1][0]:.1f} seconds, peak duty {max(row[2] for row in rows):g}%")
        if args.check:
            return
        if input("Place car at recorded start. Type GO to replay: ").strip() != "GO":
            return

    import RPi.GPIO as GPIO
    from racing.course.line_tracing_low_mount import Car
    from racing.fusion.sonar import UltrasonicReader

    problems = hw.problems(require_front=True)
    if problems:
        parser.error("; ".join(problems))
    car = Car(False)
    try:
        sonar = UltrasonicReader(GPIO, {"front": hw.front_pins}, hw, fusion.ultrasonic.max_range_m)
        try:
            if args.mode == "record":
                record(car, sonar, fusion.speed.front_stop_m, args.boost_duty, args.path)
            else:
                replay(car, sonar, fusion.speed.front_stop_m, rows)
        finally:
            car.drive(0)
            sonar.close()
    finally:
        car.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
