"""Synthetic kinematic bicycle with finite acceleration and coast deceleration."""
from dataclasses import dataclass
from math import sin, cos, tan, ceil, hypot
from racing.simulation.geometry import world, clearance, convex_hull


@dataclass
class Vehicle:
    x: float
    y: float
    yaw: float
    speed: float = 0.

    @property
    def pose(self):
        return self.x, self.y, self.yaw

    def footprint(self, config):
        front = config['front_extent_m']
        rear = front - config['length_m']
        half = config['width_m'] / 2
        return [world(p, self.pose) for p in ((rear, -half), (front, -half), (front, half), (rear, half))]

    def advance(self, command, dt, config, walls):
        target = max(0., command.motor_pwm - config['pwm_deadzone']) * config['speed_per_pwm_mps']
        target = min(config['max_speed_mps'], target)
        steering = max(-config['max_steering_rad'], min(config['max_steering_rad'], command.steering_rad))
        upper_speed = max(self.speed, target)
        yaw_rate = upper_speed * abs(tan(steering)) / config['wheelbase_m']
        count = max(1, ceil(upper_speed * dt / config['max_substep_m']),
                    ceil(yaw_rate * dt / config['max_substep_yaw_rad']))
        h = dt / count
        minimum = clearance(self.footprint(config), walls)
        if minimum <= 1e-10:
            return True, 0., 0.
        for step in range(count):
            old = self.footprint(config)
            old_speed = self.speed
            limit = config['acceleration_mps2'] if target > old_speed else config['deceleration_mps2']
            self.speed += max(-limit * h, min(limit * h, target - old_speed))
            v = (old_speed + self.speed) / 2
            omega = v * tan(steering) / config['wheelbase_m']
            if abs(omega) < 1e-12:
                self.x += v * h * cos(self.yaw)
                self.y += v * h * sin(self.yaw)
            else:
                self.x += v / omega * (sin(self.yaw + omega * h) - sin(self.yaw))
                self.y -= v / omega * (cos(self.yaw + omega * h) - cos(self.yaw))
            self.yaw += omega * h
            new = self.footprint(config)
            swept = convex_hull(old + new)
            # Bound corner-arc sagitta outside the chord hull over each substep.
            body_radius = hypot(config['length_m'], config['width_m'])
            path_radius = abs(v / omega) if abs(omega) > 1e-12 else 0.
            padding = (path_radius + body_radius) * (omega * h) ** 2 / 8
            gap = max(0., clearance(swept, walls) - padding)
            minimum = min(minimum, gap)
            if gap <= 1e-10:
                return True, 0., (step + 1) * h
        return False, minimum, dt
