"""Run the course on the Raspberry Pi: line tracing -> green light -> fusion racing.

Run from the repository root on the Pi:
    python3 -m racing.fusion.run_course --dry                 # read sensors, motor off
    python3 -m racing.fusion.run_course --dry --from-line --show
    python3 -m racing.fusion.run_course --from-line           # full run

How the hand-off works:
    racing/course/line_tracing_low_mount.py follows the line, stops at the red
    light, aligns and waits for green. When it reaches GO it stops the motor,
    closes its camera and calls ``on_green(car, dry)``. That callback starts the
    fusion racing loop below with the same ``Car`` object, skipping the
    one-second straight drive of the line stage.

Current limits (read before driving):
    * Camera perception for racing is not implemented yet, so the controller
      runs in ultrasonic-only mode on the real car.
    * There is no lap counting or finish-line detection. The run ends after
      --max-run-s seconds or Ctrl+C. Pressing keys during an official run is
      not allowed, so no key input is used for laps.
    * Nothing here has been tested on the real car.
"""
import argparse
import csv
import math
import time
from pathlib import Path
from typing import Callable, Optional, Tuple

from racing.interfaces import ControlCommand, RangeSample, RangeStatus, SensorData, TrackState
from racing.fusion.controller import FusionController
from racing.fusion.params import FusionParams, HardwareParams

SENSOR_ORDER = ("left", "front", "right")
LOG_FIELDS = ["t", "read", "left_status", "left_m", "front_status", "front_m", "right_status", "right_m",
              "mode", "turn_dir", "steering_rad", "command", "car_steer", "duty"]


def to_car_command(cmd: ControlCommand, max_steering_rad: float, hw: HardwareParams) -> Tuple[float, float]:
    """Convert a ControlCommand into line_tracing_low_mount.Car inputs.

    ControlCommand steering is left positive (racing/interfaces.py), while
    Car.steer(+1) turns right (positive line error steers right in the line
    tracing code). The sign is therefore flipped here, once.
    max_steering_rad maps to Car.steer = +/-hw.steer_at_max (servo 90 +/- 36 deg).
    Returns (car_steer, motor duty in %).
    """
    limit = hw.steer_at_max
    steer = max(-limit, min(limit, -cmd.steering_rad / max_steering_rad * limit))
    if cmd.motor_pwm <= 0:
        return steer, 0.0
    duty = max(cmd.motor_pwm * hw.duty_per_command, hw.min_moving_duty)
    return steer, min(duty, hw.max_duty)


def _format(sample: RangeSample) -> Tuple[str, str]:
    if sample.status == RangeStatus.OK:
        return "ok", f"{sample.distance_m:.3f}"
    return sample.status.value, ""


def race(car, dry: bool, sonar, controller: FusionController, hw: HardwareParams, max_run_s: float,
         clock: Callable[[], float] = time.monotonic, camera: Optional[Callable[[float], TrackState]] = None,
         log_path: Optional[Path] = None, status_every_s: float = 0.5, echo=print) -> None:
    """Fusion racing loop. Reads one ultrasonic sensor per control step.

    Runs until ``max_run_s`` has passed or an exception (for example Ctrl+C)
    is raised. The motor is always set to 0 on exit.
    """
    max_steer = controller.p.vehicle.max_steering_rad
    samples = {name: RangeSample(clock(), RangeStatus.MISSING) for name in SENSOR_ORDER}
    names = [name for name in SENSOR_ORDER if name in sonar.names]
    controller.reset()
    log_file = writer = None
    if log_path is not None:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        log_file = open(log_path, "w", newline="")
        writer = csv.writer(log_file)
        writer.writerow(LOG_FIELDS)
    if camera is None:
        echo("Camera perception is not available: racing in ultrasonic-only mode.")
    echo("Racing started. Ctrl+C to stop.")
    start = clock()
    last_status = -math.inf
    step = 0
    try:
        while True:
            name = names[step % len(names)]
            step += 1
            samples[name] = sonar.read(name)
            now = clock()
            if now - start >= max_run_s:
                break
            track = camera(now) if camera is not None else TrackState(now)
            cmd = controller.step(SensorData(samples["left"], samples["front"], samples["right"]), track, now)
            car_steer, duty = to_car_command(cmd, max_steer, hw)
            if duty == 0:
                car.drive(0)
            car.steer(car_steer)
            if duty:
                car.drive(duty)

            mode = controller.debug.mode
            if writer is not None:
                row = [f"{now - start:.3f}", name]
                for key in SENSOR_ORDER:
                    row.extend(_format(samples[key]))
                row += [mode, controller.debug.turn_dir, f"{cmd.steering_rad:.3f}", f"{cmd.motor_pwm:.3f}",
                        f"{car_steer:.3f}", f"{duty:.1f}"]
                writer.writerow(row)
            if now - last_status >= status_every_s:
                text = " ".join(f"{key}={samples[key].distance_m * 100:.1f}" if samples[key].status == RangeStatus.OK
                                else f"{key}={samples[key].status.value}" for key in SENSOR_ORDER)
                echo(f"{text} cm | {mode} | steer={car_steer:+.2f} duty={duty:.0f}{' (dry)' if dry else ''}")
                last_status = now
    finally:
        car.drive(0)
        if log_file is not None:
            log_file.close()


def make_on_green(fusion: FusionParams, hw: HardwareParams, max_run_s: float, require_front: bool,
                  log_dir: Path):
    """Build the on_green(car, dry) callback for line_tracing_low_mount.main."""
    def on_green(car, dry):
        import RPi.GPIO as GPIO
        GPIO.setmode(GPIO.BCM)
        sonar = None
        try:
            sonar = _make_sonar(GPIO, hw, fusion, require_front)
            controller = FusionController(fusion)
            race(car, dry, sonar, controller, hw, max_run_s,
                 log_path=log_dir / time.strftime("%Y%m%d_%H%M%S") / "race.csv")
        finally:
            car.drive(0)
            if sonar is not None and dry:
                # In a real run Car.close() cleans up every pin afterwards.
                sonar.close()
    return on_green


def _make_sonar(gpio, hw: HardwareParams, fusion: FusionParams, require_front: bool):
    from racing.fusion.sonar import UltrasonicReader
    return UltrasonicReader(gpio, hw.ultrasonic_pins(require_front), hw, fusion.ultrasonic.max_range_m)


def run_from_line(line_main, dry: bool, show: bool, on_green) -> None:
    argv = ["--dry"] if dry else []
    if show:
        argv.append("--show")
    line_main(argv=argv, on_green=on_green)


def main(argv=None, fusion: Optional[FusionParams] = None, hw: Optional[HardwareParams] = None) -> None:
    ap = argparse.ArgumentParser(description="Line tracing, traffic light, then fusion racing.")
    ap.add_argument("--dry", action="store_true", help="read sensors and print commands without driving the motor")
    ap.add_argument("--from-line", action="store_true", help="start with the line and traffic-light stage")
    ap.add_argument("--show", action="store_true", help="show the line-tracing debug window")
    ap.add_argument("--max-run-s", type=float, default=300.0, help="racing time limit in seconds")
    args = ap.parse_args(argv)
    fusion = fusion or FusionParams()
    hw = hw or HardwareParams()
    issues = fusion.problems() + hw.problems(require_front=not args.dry)
    if not 0 < args.max_run_s <= 600:
        issues.append("--max-run-s must be between 0 and 600")
    if issues:
        ap.error("Fix these values in racing/fusion/params.py first:\n  - " + "\n  - ".join(issues))

    from racing.course import line_tracing_low_mount as line
    log_dir = Path(__file__).resolve().parent / "logs"
    on_green = make_on_green(fusion, hw, args.max_run_s, require_front=not args.dry, log_dir=log_dir)
    try:
        if args.from_line:
            run_from_line(line.main, args.dry, args.show, on_green)
            return
        if not args.dry:
            input("Press Enter to start racing (Ctrl+C to stop) ")
        car = line.Car(args.dry)
        try:
            on_green(car, args.dry)
        finally:
            car.close()
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
