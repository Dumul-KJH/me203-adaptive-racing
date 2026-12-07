"""Offline closed-loop simulation of the side-sonar controller.

Models (all assumptions, none measured unless stated):
    * Vehicle: racing.simulation.vehicle kinematic bicycle with body-footprint collision.
    * Speed: the E2 measurements (2026-12-08) in SpeedModel: linear duty -> speed,
      first-order rise (0.24 s) and duty-0 decay (0.15 s). speed_scale and the time
      constants below are the simulated "real car"; the controller keeps its own model.
    * Steering: wheel angle from SteeringMap, servo rate limit and first-order lag.
    * Sonar: sensors pinged one at a time (left, right, ...). Each reading is the
      nearest wall within a cone (several rays); grazing rays return no echo; Gaussian
      noise, random TIMEOUT and INVALID readings.
This is not a model of real ultrasonic physics or tyre slip.
"""
import argparse
import json
import math
import random
from dataclasses import asdict, dataclass, replace
from typing import Optional

from racing.interfaces import ControlCommand, RangeSample, RangeStatus
from racing.simulation.geometry import ray_hit, world
from racing.simulation.vehicle import Vehicle
from racing.side_sonar.config import SideSonarConfig
from racing.side_sonar.controller import STOP, SideSonarController
from racing.side_sonar.steering import SteeringMap
from racing.side_sonar.track import CourseGeometry


@dataclass(frozen=True)
class SimOptions:
    seed: int = 1
    laps: int = 3
    max_time_s: float = 150.0
    # One sensor per period, left/right alternating. E1 (2026-12-07): a 10 ms ping
    # interval with the L/R pattern works (each side every ~20 ms).
    ping_period_s: float = 0.010
    delivery_delay_s: float = 0.004
    noise_std_m: float = 0.002
    # E1: readings step down by whole 40 kHz carrier cycles (~4.3 mm) and rare spikes
    # land anywhere in 0.05..0.35 m.
    cycle_slip_probability: float = 0.3
    cycle_slip_m: float = 0.0043
    spike_probability: float = 0.005
    timeout_probability: float = 0.02
    invalid_probability: float = 0.01
    cone_half_angle_deg: float = 7.5
    cone_rays: int = 5
    min_incidence_cos: float = 0.25     # rays more grazing than this return no echo
    # E3 bench (2026-12-07, wheels off the floor, 240 fps video): the servo is close to a
    # pure 400 deg/s rate limit. The lag stands in for the ~10 ms mean software-PWM delay.
    steer_lag_s: float = 0.015
    servo_rate_deg_s: float = 400.0
    speed_scale: float = 1.0            # real steady speed / E2 SpeedModel
    accel_tau_s: float = 0.24           # E2 2026-12-08
    coast_tau_s: float = 0.15           # E2 2026-12-08, duty 0 (also used for lower duties)
    lateral_grip_mps2: float = 4.0      # understeer above this lateral acceleration
    start_s_m: float = 0.10             # along the centreline from the start of 'top'
    start_lateral_m: float = 0.0
    start_heading_deg: float = 0.0
    start_corner: int = 1


@dataclass
class SimResult:
    completed_laps: int
    progress_m: float
    time_s: float
    collided: bool
    stop_reason: str
    min_clearance_m: float
    corners: int
    lap_times_s: tuple
    clearance_by_segment: dict
    events: list

    def summary(self):
        d = asdict(self)
        d.pop("events")
        return d


SIM_MAX_SPEED_MPS = 3.0      # command = speed / this (ControlCommand takes 0..1)


def vehicle_config(cfg: SideSonarConfig, opts: SimOptions, smap: SteeringMap):
    v = cfg.vehicle
    return {
        "front_extent_m": v.rear_axle_to_front_m,
        "length_m": v.rear_axle_to_front_m + v.rear_axle_to_rear_m,
        "width_m": v.width_m,
        "wheelbase_m": v.wheelbase_m,
        "max_steering_rad": max(smap.left_wheel_max, smap.right_wheel_max),
        # The speed response is computed in simulate(); the vehicle just follows it.
        "pwm_deadzone": 0.0,
        "speed_per_pwm_mps": SIM_MAX_SPEED_MPS,
        "max_speed_mps": SIM_MAX_SPEED_MPS,
        "acceleration_mps2": 1e6,
        "deceleration_mps2": 1e6,
        "max_substep_m": 0.01,
        "max_substep_yaw_rad": 0.05,
    }


class LocalWalls:
    """Walls near a point (exact results; only skips segments that cannot matter)."""

    def __init__(self, walls):
        self.items = []
        for a, b in walls:
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            self.items.append((mx, my, math.hypot(b[0] - a[0], b[1] - a[1]) / 2, (a, b)))

    def near(self, x, y, radius):
        return [w for mx, my, half, w in self.items if math.hypot(mx - x, my - y) - half <= radius]


def sonar_reading(pose, mount, walls, cfg, opts, rng, t):
    """One ultrasonic reading at time t for a sensor mount (nearest echo in the cone)."""
    if rng.random() < opts.invalid_probability:
        return RangeSample(t, RangeStatus.INVALID)
    timeout_draw = rng.random()
    noise = rng.gauss(0.0, opts.noise_std_m)
    slip_draw, slips, spike_draw, spike = rng.random(), rng.randint(1, 2), rng.random(), rng.uniform(0.05, 0.35)
    if slip_draw < opts.cycle_slip_probability:
        noise -= slips * opts.cycle_slip_m
    origin = world((mount.x_m, mount.y_m), pose)
    best = None
    half = math.radians(opts.cone_half_angle_deg)
    for k in range(opts.cone_rays):
        frac = 0.0 if opts.cone_rays == 1 else -1 + 2 * k / (opts.cone_rays - 1)
        yaw = pose[2] + math.radians(mount.yaw_deg) + frac * half
        hit = ray_hit(origin, (math.cos(yaw), math.sin(yaw)), walls, cfg.sensors.max_range_m)
        if hit is not None and hit[1] >= opts.min_incidence_cos and (best is None or hit[0] < best):
            best = hit[0]
    if best is None or timeout_draw < opts.timeout_probability:
        return RangeSample(t, RangeStatus.TIMEOUT)
    distance = spike if spike_draw < opts.spike_probability else best + noise
    if distance < cfg.sensors.min_range_m:
        return RangeSample(t, RangeStatus.INVALID)
    if distance > cfg.sensors.max_range_m:
        return RangeSample(t, RangeStatus.TIMEOUT)
    return RangeSample(t, RangeStatus.OK, distance)


def start_pose(track, geometry: CourseGeometry, opts: SimOptions):
    s = opts.start_s_m
    a, b = track.at(s), track.at(s + 0.01)
    heading = math.atan2(b[1] - a[1], b[0] - a[0])
    nx, ny = -math.sin(heading), math.cos(heading)
    x, y = a[0] + nx * opts.start_lateral_m, a[1] + ny * opts.start_lateral_m
    return x, y, heading + math.radians(opts.start_heading_deg)


def simulate(cfg: SideSonarConfig = SideSonarConfig(), geometry: CourseGeometry = CourseGeometry(),
             opts: SimOptions = SimOptions(), trace: Optional[list] = None) -> SimResult:
    track = geometry.build()
    local_walls = LocalWalls(track.walls)
    smap = SteeringMap(cfg.servo, cfg.vehicle.wheelbase_m)
    vcfg = vehicle_config(cfg, opts, smap)
    real_speed = replace(cfg.speed, speed_a_mps=cfg.speed.speed_a_mps * opts.speed_scale,
                         speed_b_mps=cfg.speed.speed_b_mps * opts.speed_scale,
                         accel_tau_s=opts.accel_tau_s, coast_tau_s=opts.coast_tau_s)
    rng = random.Random(opts.seed)
    controller = SideSonarController(cfg, start_corner=opts.start_corner,
                                     finish_after_corners=len(cfg.course.order) * opts.laps,
                                     finish_straight_s=0.5)
    x, y, yaw = start_pose(track, geometry, opts)
    car = Vehicle(x, y, yaw)
    # Rear-axle progress along the centreline (unwrapped).
    s0, _ = track.project((car.x, car.y))
    spans = geometry.labels_by_distance()
    scale = track.length / spans[-1][1]
    by_label = {}
    last_s, progress = s0, 0.0
    wheel = 0.0
    servo = 0.0            # rate-limited servo position (wheel angle units)
    latest = {"left": None, "right": None}
    pending = []
    names = ("left", "right")
    now, k = 0.0, 0
    min_clear = math.inf
    collided = False
    events, lap_times = [], []
    decision = None
    dt = opts.ping_period_s
    while now < opts.max_time_s:
        name = names[k % 2]
        mount = getattr(cfg.sensors, name)
        sensor_walls = local_walls.near(car.x, car.y, cfg.sensors.max_range_m + 0.35)
        pending.append((now + opts.delivery_delay_s, name,
                        sonar_reading(car.pose, mount, sensor_walls, cfg, opts, rng, now)))
        deliver = now + opts.delivery_delay_s
        for item in [p for p in pending if p[0] <= deliver + 1e-9]:
            latest[item[1]] = item[2]
            pending.remove(item)
        decision = controller.step(deliver, latest["left"], latest["right"])
        if decision.event:
            events.append((round(deliver, 3), round(progress, 3), decision.event, decision.reason))
        if trace is not None:
            trace.append(dict(t=deliver, x=car.x, y=car.y, yaw=car.yaw, v=car.speed, mode=decision.mode,
                              steer=decision.steer, curvature=decision.curvature, duty=decision.duty_pct,
                              left=None if latest["left"] is None else latest["left"].distance_m,
                              right=None if latest["right"] is None else latest["right"].distance_m,
                              lateral=decision.lateral_m, corner=decision.corner))
        if decision.mode == STOP and car.speed <= 1e-6:
            break
        # Servo: the servo position moves toward the command at the rate limit; the wheel
        # follows it with a first-order lag (same structure as the E3 fit). Limiting the
        # rate relative to the lagged wheel would make the effective rate depend on dt.
        target = smap.steer_to_wheel(decision.steer)
        wheel_rate = math.radians(opts.servo_rate_deg_s) * smap.left_wheel_max / math.radians(smap.left_dev_max)
        servo += max(-wheel_rate * dt, min(wheel_rate * dt, target - servo))
        wheel += (servo - wheel) * (1 - math.exp(-dt / max(opts.steer_lag_s, 1e-6)))
        # Simple grip limit: the path curvature cannot exceed grip / v^2 (understeer).
        if car.speed > 0.05 and abs(wheel) > 1e-9:
            grip_curvature = opts.lateral_grip_mps2 / car.speed ** 2
            if abs(math.tan(wheel)) / cfg.vehicle.wheelbase_m > grip_curvature:
                applied = math.copysign(math.atan(grip_curvature * cfg.vehicle.wheelbase_m), wheel)
            else:
                applied = wheel
        else:
            applied = wheel
        body_walls = local_walls.near(car.x, car.y, 0.5 + car.speed * dt)
        speed = real_speed.step(car.speed, decision.duty_pct, dt)
        command = ControlCommand(min(1.0, speed / SIM_MAX_SPEED_MPS), applied)
        hit, clearance, _ = car.advance(command, dt, vcfg, body_walls)
        min_clear = min(min_clear, clearance)
        here = track.project((car.x, car.y))[0] / scale
        label = next((name for a, b, name in spans if a <= here < b), spans[-1][2])
        by_label[label] = min(by_label.get(label, math.inf), clearance)
        if hit:
            collided = True
            events.append((round(now, 3), round(progress, 3), "collision", ""))
            break
        s, _ = track.project((car.x, car.y))
        delta = s - last_s
        if delta < -track.length / 2:
            delta += track.length
        elif delta > track.length / 2:
            delta -= track.length
        progress += delta
        last_s = s
        if progress >= track.length * (len(lap_times) + 1):
            lap_times.append(round(now + dt, 3))
        now += dt
        k += 1
    stop = controller.stop_reason if decision is not None and decision.mode == STOP else (
        "collision" if collided else "time_limit")
    return SimResult(len(lap_times), progress, now, collided, stop, min_clear,
                     controller.corners_done, tuple(lap_times),
                     {k: round(v, 4) for k, v in by_label.items()}, events)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Offline side-sonar racing simulation (not field data).")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--radius", type=float, default=0.345, help="centreline radius of C1-C3, C6 (m)")
    ap.add_argument("--s-radius", type=float, default=0.345, help="centreline radius of C4/C5 (m)")
    ap.add_argument("--width", type=float, default=0.45)
    ap.add_argument("--straight-duty", type=float, default=None)
    ap.add_argument("--corner-duty", type=float, default=None)
    ap.add_argument("--events", action="store_true")
    args = ap.parse_args(argv)
    cfg = SideSonarConfig()
    tuning = cfg.tuning
    if args.straight_duty is not None:
        tuning = replace(tuning, straight_duty=args.straight_duty, max_duty=max(tuning.max_duty, args.straight_duty))
    if args.corner_duty is not None:
        tuning = replace(tuning, corner_duty=args.corner_duty, max_duty=max(tuning.max_duty, args.corner_duty))
    cfg = replace(cfg, tuning=tuning)
    geo = CourseGeometry(corner_radius_m=args.radius, s_radius_m=args.s_radius, width_m=args.width)
    result = simulate(cfg, geo, SimOptions(seed=args.seed, laps=args.laps))
    print(json.dumps(result.summary(), indent=1))
    if args.events:
        for e in result.events:
            print(e)


if __name__ == "__main__":
    main()
