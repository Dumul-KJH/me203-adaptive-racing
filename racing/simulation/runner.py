"""Closed-loop experiment runner importing the unchanged A2 controller."""
from collections import Counter
from dataclasses import replace, asdict
from math import atan2, cos, sin
from racing.control.controller import RacingController
from racing.control.pure_pursuit import steering
from racing.control.wall_following import wall_geometry
from racing.simulation.config import merge, validate
from racing.simulation.tracks import build_track
from racing.simulation.vehicle import Vehicle
from racing.simulation.sensors import SensorRig
from racing.simulation.geometry import clearance

MODES = ('wall', 'pure_pursuit', 'pure_pursuit_fallback')


def simulate(suite, scenario, controller_config, mode, seed):
    if mode not in MODES:
        raise ValueError('unknown experiment mode')
    env = validate(merge(suite['environment'], scenario.get('overrides', {})))
    track = build_track(scenario['track'])
    if env['start_s_m'] >= track.length or (not track.closed and env['start_s_m'] >= track.length - env['finish_margin_m']):
        raise ValueError('start/finish outside useful track')
    cfg = replace(controller_config, mode='wall' if mode == 'wall' else 'pure_pursuit',
                  allow_wall_fallback=mode == 'pure_pursuit_fallback')
    controller = RacingController(cfg, execution='offline')
    start_s = env['start_s_m']
    x, y = track.at(start_s)
    ahead = track.at(start_s + .001)
    heading = atan2(ahead[1] - y, ahead[0] - x)
    offset = env['initial_lateral_m']
    car = Vehicle(x - sin(heading) * offset, y + cos(heading) * offset, heading + env['initial_yaw_rad'])
    initial_pose = car.pose
    rig = SensorRig(env['sensors'], seed)
    minimum = clearance(car.footprint(env['vehicle']), track.walls)
    if not all(track.contains(p) for p in car.footprint(env['vehicle'])):
        minimum = 0.
    rows, events, reasons = [], [], Counter()
    prior_stop, prior_moving, ever_drove = False, False, False
    stops = restarts = physical_stops = 0
    elapsed, progress, previous_s = 0., 0., start_s
    outcome = 'time_limit'
    collisions = 0
    dt = env['dt_s']
    if minimum <= 1e-10:
        outcome, collisions = 'initial_collision', 1
        events.append({'time_s': 0., 'event': 'initial_collision'})
    else:
        for tick in range(int(round(env['duration_s'] / dt))):
            now = tick * dt
            sensors, camera = rig.sample(now, car, track)
            cmd = controller.step(sensors, camera, now)
            stopped = cmd.motor_pwm == 0
            if stopped:
                reasons[controller.last_reason] += 1
            if stopped and not prior_stop:
                stops += 1
                events.append({'time_s': now, 'event': 'stop_request', 'reason': controller.last_reason})
            if not stopped and prior_stop and ever_drove:
                restarts += 1
                events.append({'time_s': now, 'event': 'restart'})
            ever_drove |= not stopped
            prior_stop = stopped
            row = {'time_s': now, 'x_m': car.x, 'y_m': car.y, 'yaw_rad': car.yaw, 'speed_mps': car.speed,
                   'motor_pwm': cmd.motor_pwm, 'steering_rad': cmd.steering_rad,
                   'reason': controller.last_reason, 'camera_valid': camera.valid,
                   'camera_captured_at_s': camera.captured_at_s, 'camera_age_s': now - camera.captured_at_s,
                   'camera_points': len(camera.centerline), 'progress_m': progress,
                   'camera_first_x_m': camera.centerline[0][0] if camera.centerline else None,
                   'camera_first_y_m': camera.centerline[0][1] if camera.centerline else None,
                   'wall_error_m': None, 'estimated_corridor_width_m': None,
                   'camera_path_diagnostic': 'invalid'}
            if sensors.left.distance_m is not None and sensors.right.distance_m is not None:
                row['wall_error_m'], row['estimated_corridor_width_m'] = wall_geometry(sensors, cfg)
            if camera.valid:
                try:
                    steering(camera, cfg)  # Audit the actual A2 function, never a substitute controller.
                    row['camera_path_diagnostic'] = 'accepted'
                except ValueError as exc:
                    row['camera_path_diagnostic'] = str(exc)
            for name in ('left', 'front', 'right'):
                sample = getattr(sensors, name)
                row.update({name + '_distance_m': sample.distance_m, name + '_status': sample.status.value,
                            name + '_captured_at_s': sample.captured_at_s, name + '_age_s': now - sample.captured_at_s})
            hit, gap, advanced = car.advance(cmd, dt, env['vehicle'], track.walls)
            minimum = min(minimum, gap)
            elapsed = now + advanced
            current_s, _ = track.project((car.x, car.y))
            delta_s = current_s - previous_s
            if track.closed:
                delta_s = (delta_s + track.length / 2) % track.length - track.length / 2
            progress += delta_s
            previous_s = current_s
            moving = car.speed > env['stopped_speed_mps']
            if prior_moving and not moving:
                physical_stops += 1
                events.append({'time_s': elapsed, 'event': 'physical_stop'})
            prior_moving = moving
            row.update({'next_time_s': elapsed, 'next_x_m': car.x, 'next_y_m': car.y,
                        'next_yaw_rad': car.yaw, 'next_speed_mps': car.speed,
                        'step_min_clearance_m': gap, 'collision': hit})
            rows.append(row)
            if hit:
                collisions, outcome = 1, 'collision'
                events.append({'time_s': elapsed, 'event': 'collision'})
                break
            target = track.length if track.closed else track.length - env['finish_margin_m'] - start_s
            if progress >= target:
                outcome = 'completed'
                events.append({'time_s': elapsed, 'event': 'finish'})
                break
    summary = {'scenario': scenario['name'], 'mode': mode, 'seed': seed, 'outcome': outcome,
               'completed': outcome == 'completed', 'collision_count': collisions,
               'elapsed_s': elapsed, 'completion_time_s': elapsed if outcome == 'completed' else None,
               'stop_count': stops, 'restart_count': restarts, 'physical_stop_count': physical_stops,
               'min_wall_clearance_m': minimum, 'progress_m': progress,
               'stop_reason_ticks': dict(sorted(reasons.items())), 'sensor_stats': rig.stats}
    return {'summary': summary, 'rows': rows, 'events': events, 'environment': env,
            'controller_config': asdict(cfg), 'track': track, 'initial_pose': initial_pose}
