"""Metric rear-axle-frame Pure Pursuit. No extrapolation past observed points."""
from math import atan2, hypot, sqrt


def lookahead_point(centerline, distance):
    if len(centerline) < 2:
        raise ValueError('at least two observed points required')
    if centerline[0][0] <= 0:
        raise ValueError('near path must be in front of rear axle')
    if hypot(*centerline[0]) > distance:
        raise ValueError('near path not observed')
    if hypot(*centerline[0]) == distance:
        return centerline[0]
    for (x, y), (nx, ny) in zip(centerline, centerline[1:]):
        if nx <= 0:
            raise ValueError('near path returns behind rear axle')
        if nx == x and ny == y:
            raise ValueError('duplicate near path point')
        if hypot(nx, ny) < distance:
            continue
        dx, dy = nx - x, ny - y
        a = dx * dx + dy * dy
        b = 2 * (x * dx + y * dy)
        disc = b * b - 4 * a * (x * x + y * y - distance * distance)
        if disc < 0:
            raise ValueError('no lookahead intersection')
        t = (-b + sqrt(disc)) / (2 * a)
        if not 0 <= t <= 1:
            raise ValueError('lookahead outside observed segment')
        return x + t * dx, y + t * dy
    raise ValueError('observed path shorter than lookahead')


def steering(track, config):
    x, y = lookahead_point(track.centerline, config.lookahead_m)
    angle = atan2(2 * config.wheelbase_m * y, x * x + y * y)
    return max(-config.max_steering_rad, min(config.max_steering_rad, angle))
