"""Polyline corridors, offset walls and ground-truth path projection."""
from bisect import bisect_right
from math import cos, sin, hypot, pi, isfinite
from racing.simulation.geometry import dot, sub, point_segment, polygon_contains


class Track:
    def __init__(self, points, width, closed=False):
        self.points = [tuple(p) for p in points]
        self.width, self.closed = width, closed
        if not isfinite(width) or width <= 0 or len(points) < (3 if closed else 2):
            raise ValueError('invalid corridor')
        if any(len(p) != 2 or not all(isfinite(v) for v in p) for p in self.points):
            raise ValueError('track points must be finite 2D coordinates')
        pairs = list(zip(self.points, self.points[1:] + (self.points[:1] if closed else [])))
        self.segments, self.cumulative = [], [0.]
        normals = []
        for a, b in pairs:
            length = hypot(*sub(b, a))
            if length <= 1e-8:
                raise ValueError('zero length track segment')
            self.segments.append((a, b, length))
            self.cumulative.append(self.cumulative[-1] + length)
            normals.append((-(b[1] - a[1]) / length, (b[0] - a[0]) / length))
        self.length = self.cumulative[-1]
        left, right = [], []
        for i, p in enumerate(self.points):
            n1 = normals[i - 1] if i or closed else normals[0]
            n2 = normals[i % len(normals)] if closed or i < len(normals) else normals[-1]
            summed = (n1[0] + n2[0], n1[1] + n2[1])
            denom = dot(summed, n1)
            if denom < .1:
                raise ValueError('track offset reverses: split the corner')
            offset = (summed[0] * width / 2 / denom, summed[1] * width / 2 / denom)
            left.append((p[0] + offset[0], p[1] + offset[1]))
            right.append((p[0] - offset[0], p[1] - offset[1]))
        self.left, self.right = left, right
        self.walls = []
        for rail in (left, right):
            self.walls.extend(zip(rail, rail[1:] + (rail[:1] if closed else [])))
        if not closed:
            self.walls += [(left[0], right[0]), (left[-1], right[-1])]

    def contains(self, p):
        if self.closed:
            return polygon_contains(p, self.left) != polygon_contains(p, self.right)
        return polygon_contains(p, self.left + list(reversed(self.right)))

    def at(self, s):
        s = s % self.length if self.closed else max(0., min(self.length, s))
        i = min(len(self.segments) - 1, bisect_right(self.cumulative, s) - 1)
        a, b, length = self.segments[i]
        f = (s - self.cumulative[i]) / length
        return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])

    def project(self, p):
        best = None
        for i, (a, b, length) in enumerate(self.segments):
            distance, t, q = point_segment(p, a, b)
            candidate = (distance, self.cumulative[i] + t * length, q)
            if best is None or candidate[0] < best[0]:
                best = candidate
        return best[1], best[0]


def build_track(spec):
    if 'points' in spec:
        return Track(spec['points'], spec['width_m'], spec.get('closed', False))
    if not isfinite(spec['arc_step_deg']) or spec['arc_step_deg'] <= 0:
        raise ValueError('positive arc resolution required')
    points, x, y, heading = [(0., 0.)], 0., 0., 0.
    for segment in spec['segments']:
        if 'straight_m' in segment:
            if not isfinite(segment['straight_m']) or segment['straight_m'] <= 0:
                raise ValueError('positive straight length required')
            x += segment['straight_m'] * cos(heading)
            y += segment['straight_m'] * sin(heading)
            points.append((x, y))
        else:
            angle = segment['turn_deg'] * pi / 180
            radius = segment['radius_m']
            if not isfinite(radius) or not isfinite(angle) or radius <= spec['width_m'] / 2 or angle == 0:
                raise ValueError('arc radius must exceed corridor half width')
            n = max(2, int(abs(segment['turn_deg']) / spec['arc_step_deg']) + 1)
            signed_radius = radius if angle > 0 else -radius
            cx, cy = x - signed_radius * sin(heading), y + signed_radius * cos(heading)
            for j in range(1, n + 1):
                h = heading + angle * j / n
                points.append((cx + signed_radius * sin(h), cy - signed_radius * cos(h)))
            x, y = points[-1]
            heading += angle
    closed = spec.get('closed', False)
    if closed and hypot(*sub(points[-1], points[0])) < 1e-6:
        points.pop()
    return Track(points, spec['width_m'], closed)
