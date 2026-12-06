"""Timestamped virtual sensors. Capture coordinates are retained during delivery delay."""
from collections import deque
from math import cos, sin, hypot, atan2
import random
from racing.interfaces import RangeSample, RangeStatus, SensorData, TrackState
from racing.simulation.geometry import world, local, ray_hit


def in_window(t, windows):
    return any(start <= t < end for start, end in windows)


class SensorRig:
    def __init__(self, config, seed):
        self.config, self.seed = config, seed
        self.queues = {n: deque() for n in ('left', 'front', 'right', 'camera')}
        self.next_capture = dict.fromkeys(self.queues, 0.)
        self.indices = dict.fromkeys(self.queues, 0)
        self.latest = {n: RangeSample(0., RangeStatus.MISSING) for n in ('left', 'front', 'right')}
        self.latest['camera'] = TrackState(0.)
        self.stats = {n: {'captures': 0, 'drops': 0, 'deliveries': 0} for n in self.queues}

    def _range(self, name, t, vehicle, track, cfg, rng):
        noise = rng.gauss(0., cfg['noise_std_m'])
        timeout_draw = rng.random()
        missing_draw = rng.random()
        if in_window(t, cfg['missing_windows']) or missing_draw < cfg['missing_probability']:
            return RangeSample(t, RangeStatus.MISSING)
        origin = world((cfg['x_m'], cfg['y_m']), vehicle.pose)
        yaw = vehicle.yaw + cfg['yaw_rad']
        hit = ray_hit(origin, (cos(yaw), sin(yaw)), track.walls, cfg['max_range_m'])
        if (hit is None or hit[1] < cfg['min_incidence_cos'] or
                timeout_draw < cfg['timeout_probability'] or in_window(t, cfg['timeout_windows'])):
            return RangeSample(t, RangeStatus.TIMEOUT)
        distance = hit[0] + noise
        if distance <= 0:
            return RangeSample(t, RangeStatus.INVALID)
        return RangeSample(t, RangeStatus.OK, distance)

    def _camera(self, t, vehicle, track, cfg, rng):
        if rng.random() < cfg['invalid_probability'] or in_window(t, cfg['invalid_windows']):
            return TrackState(t)
        s, _ = track.project((vehicle.x, vehicle.y))
        points = []
        # An ideal geometry-based perception surrogate, not image processing or localization.
        noise_x, noise_y = rng.gauss(0., cfg['noise_std_m']), rng.gauss(0., cfg['noise_std_m'])
        i = 1
        while i * cfg['sample_spacing_m'] <= cfg['range_m'] + 1e-10:
            ahead = i * cfg['sample_spacing_m']
            if not track.closed and s + ahead > track.length:
                break
            point = track.at(s + ahead)
            x, y = local(point, vehicle.pose)
            distance = hypot(x, y)
            if x <= 0 or abs(atan2(y, x)) > cfg['fov_rad'] / 2 or distance > cfg['range_m']:
                break
            direction = ((point[0] - vehicle.x) / distance, (point[1] - vehicle.y) / distance)
            hit = ray_hit((vehicle.x, vehicle.y), direction, track.walls, distance)
            if hit is not None and hit[0] < distance - 1e-8:
                break
            points.append((x + noise_x, y + noise_y))
            i += 1
        return TrackState(t, True, centerline=tuple(points), confidence=1.) if points else TrackState(t)

    def sample(self, now, vehicle, track):
        for channel, name in enumerate(self.queues):
            cfg = self.config[name]
            if now + 1e-9 >= self.next_capture[name]:
                # Each channel/capture has an independent stream. Controller mode and
                # geometry-dependent draw counts cannot shift future fault schedules.
                index = self.indices[name]
                rng = random.Random(self.seed + channel * 1000003 + index * 10007)
                self.indices[name] += 1
                self.next_capture[name] = self.indices[name] * cfg['period_s']
                self.stats[name]['captures'] += 1
                dropped = rng.random() < cfg['drop_probability'] or in_window(now, cfg['drop_windows'])
                value = (self._camera(now, vehicle, track, cfg, rng) if name == 'camera'
                         else self._range(name, now, vehicle, track, cfg, rng))
                if dropped:
                    self.stats[name]['drops'] += 1
                else:
                    self.queues[name].append((now + cfg['delay_s'], value))
            while self.queues[name] and self.queues[name][0][0] <= now + 1e-9:
                _, self.latest[name] = self.queues[name].popleft()
                self.stats[name]['deliveries'] += 1
        return SensorData(*(self.latest[n] for n in ('left', 'front', 'right'))), self.latest['camera']
