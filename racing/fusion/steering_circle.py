"""Drive a slow circle at a fixed servo angle to measure the real steering angle.

The servo angle is known (for example 54 deg = 90 - 36 deg, the largest
steering the racing code uses) but the front wheel angle depends on the
steering linkage. Driving a steady circle and measuring its radius gives the
wheel angle:

    wheel angle = atan(wheelbase / R)

where R is the radius of the path of the REAR AXLE CENTRE.

Uses line_tracing_low_mount.Car, so the pins and the servo conversion are the
same as the line-tracing code.

On the Raspberry Pi, from the repository root:
    python3 -m racing.fusion.steering_circle --dry              # print the plan only
    python3 -m racing.fusion.steering_circle --angle 54         # drive the circle
    python3 -m racing.fusion.steering_circle --angle 126        # other direction
    python3 -m racing.fusion.steering_circle --steer -0.8       # racing full lock, left
    python3 -m racing.fusion.steering_circle --steer 0.8        # racing full lock, right
    python3 -m racing.fusion.steering_circle --radius-cm 40     # compute the angle

--steer sets Car.steer directly (servo = SERVO_CENTER + STEER_RANGE * steer),
so it follows the calibrated SERVO_CENTER (94 since 12/03). The racing code
uses Car.steer = +/-HardwareParams.steer_at_max (0.8) for max_steering_rad.

How to measure R:
    1. Put the car on a large flat floor with at least 1.5 m free around it.
    2. Run the circle. Wait until the car is on a steady circle (after the first
       half turn), then mark the floor under the centre of the rear axle at two
       points on opposite sides of the circle (or mark the inner and outer rear
       wheel tracks).
    3. R = half the distance between the two opposite marks
       (or the average of the inner and outer rear wheel radii).
    4. Run with --radius-cm R to get the value for vehicle.max_steering_rad.

Not tested on the real car. Keep a hand near the car; Ctrl+C stops the motor.
"""
import argparse
import math
import time

from racing.fusion.params import FusionParams

ANGLE_LIMITS_DEG = (54.0, 126.0)   # servo 90 +/- 36 deg, the racing steering range
DUTY_LIMITS = (25.0, 35.0)         # keep the test slow
MAX_SECONDS = 20.0
SERVO_SETTLE_S = 0.5


def steer_for_servo_angle(angle_deg: float, center_deg: float, range_deg: float, direction: int) -> float:
    """Car.steer value that sets the given servo angle.

    Car.steer computes: angle = center + direction * range * steer.
    """
    return (angle_deg - center_deg) / (direction * range_deg)


def expected_turn(angle_deg: float, center_deg: float, direction: int) -> str:
    """Turn direction implied by the line-tracing convention (Car.steer > 0 turns right)."""
    if angle_deg == center_deg:
        return "straight"
    steer = (angle_deg - center_deg) * direction
    return "right" if steer > 0 else "left"


def wheel_angle_from_radius(radius_m: float, wheelbase_m: float) -> float:
    """Front wheel angle (rad) of a kinematic bicycle on a circle of rear-axle radius R."""
    return math.atan(wheelbase_m / radius_m)


def drive_circle(car, steer: float, duty: float, seconds: float, sleep=time.sleep, echo=print) -> None:
    """Set the steering first, wait for the servo, drive, then always stop."""
    try:
        car.drive(0)
        car.steer(steer)
        sleep(SERVO_SETTLE_S)
        echo(f"Driving at {duty:.0f} % for {seconds:.1f} s ...")
        car.drive(duty)
        sleep(seconds)
    finally:
        car.drive(0)
        echo("Stopped.")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="Drive a slow circle at a fixed servo angle, "
                                             "or compute the wheel angle from a measured radius.")
    ap.add_argument("--angle", type=float, default=54.0,
                    help="servo angle in degrees, %g-%g (default 54)" % ANGLE_LIMITS_DEG)
    ap.add_argument("--steer", type=float,
                    help="Car.steer value, -1..1 (overrides --angle; racing full lock is +/-0.8)")
    ap.add_argument("--duty", type=float, default=30.0,
                    help="motor duty in %%, %g-%g (default 30)" % DUTY_LIMITS)
    ap.add_argument("--seconds", type=float, default=8.0,
                    help="driving time in seconds, up to %g (default 8)" % MAX_SECONDS)
    ap.add_argument("--dry", action="store_true", help="print the plan without moving the car")
    ap.add_argument("--radius-cm", type=float,
                    help="measured rear-axle circle radius in cm: print the wheel angle and exit")
    args = ap.parse_args(argv)

    wheelbase = FusionParams().vehicle.wheelbase_m
    if args.radius_cm is not None:
        if not args.radius_cm > 0:
            ap.error("--radius-cm must be positive")
        angle = wheel_angle_from_radius(args.radius_cm / 100, wheelbase)
        print(f"Wheelbase {wheelbase * 1000:.0f} mm, rear-axle radius {args.radius_cm:.1f} cm")
        print(f"Front wheel angle: {math.degrees(angle):.1f} deg = {angle:.3f} rad")
        print(f"Set vehicle.max_steering_rad = {angle:.3f} in racing/fusion/params.py "
              f"(use the smaller of the left and right results).")
        return

    if args.steer is not None:
        if not -1 <= args.steer <= 1:
            ap.error("--steer must be between -1 and 1")
    elif not ANGLE_LIMITS_DEG[0] <= args.angle <= ANGLE_LIMITS_DEG[1]:
        ap.error("--angle must be between %g and %g degrees" % ANGLE_LIMITS_DEG)
    if not DUTY_LIMITS[0] <= args.duty <= DUTY_LIMITS[1]:
        ap.error("--duty must be between %g and %g %%" % DUTY_LIMITS)
    if not 0 < args.seconds <= MAX_SECONDS:
        ap.error("--seconds must be between 0 and %g" % MAX_SECONDS)

    from racing.course import line_tracing_low_mount as line
    if args.steer is not None:
        steer = args.steer
        args.angle = line.SERVO_CENTER + line.STEER_DIR * line.STEER_RANGE * steer
    else:
        steer = steer_for_servo_angle(args.angle, line.SERVO_CENTER, line.STEER_RANGE, line.STEER_DIR)
    turn = expected_turn(args.angle, line.SERVO_CENTER, line.STEER_DIR)
    print(f"Servo {args.angle:.0f} deg -> Car.steer {steer:+.2f}, expected to turn {turn} "
          f"(if STEER_DIR in line_tracing_low_mount.py is calibrated).")
    print("Note which way the car actually turns.")
    if args.dry:
        print(f"Dry run: would drive at {args.duty:.0f} % for {args.seconds:.1f} s.")
        return

    car = line.Car(False)
    try:
        input("Clear at least 1.5 m around the car, then press Enter to start (Ctrl+C to stop) ")
        drive_circle(car, steer, args.duty, args.seconds)
    except KeyboardInterrupt:
        print("\nCtrl+C")
    finally:
        car.close()
    print("Measure the rear-axle circle radius R, then run with --radius-cm R.")


if __name__ == "__main__":
    main()
