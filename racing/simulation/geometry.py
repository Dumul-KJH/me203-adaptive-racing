"""Small dependency-free 2D geometry primitives (metres, radians)."""
from math import cos, sin, hypot

EPS = 1e-10


def add(a, b):
    return a[0] + b[0], a[1] + b[1]


def sub(a, b):
    return a[0] - b[0], a[1] - b[1]


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def world(local, pose):
    x, y, yaw = pose
    return x + cos(yaw) * local[0] - sin(yaw) * local[1], y + sin(yaw) * local[0] + cos(yaw) * local[1]


def local(point, pose):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    return cos(pose[2]) * dx + sin(pose[2]) * dy, -sin(pose[2]) * dx + cos(pose[2]) * dy


def point_segment(p, a, b):
    ab = sub(b, a)
    denom = dot(ab, ab)
    t = max(0., min(1., dot(sub(p, a), ab) / denom)) if denom else 0.
    q = a[0] + t * ab[0], a[1] + t * ab[1]
    return hypot(*sub(p, q)), t, q


def ray_hit(origin, direction, walls, max_range):
    best = None
    for a, b in walls:
        edge = sub(b, a)
        denom = cross(direction, edge)
        if abs(denom) <= EPS:
            continue
        delta = sub(a, origin)
        t, u = cross(delta, edge) / denom, cross(delta, direction) / denom
        if -EPS <= t <= max_range and -EPS <= u <= 1 + EPS:
            incidence = abs(denom) / hypot(*edge)
            if best is None or t < best[0]:
                best = max(0., t), incidence
    return best


def segments_cross(a, b, c, d):
    ab, cd = sub(b, a), sub(d, c)
    denom = cross(ab, cd)
    if abs(denom) < EPS:
        return min(point_segment(a, c, d)[0], point_segment(b, c, d)[0],
                   point_segment(c, a, b)[0], point_segment(d, a, b)[0]) < EPS
    t, u = cross(sub(c, a), cd) / denom, cross(sub(c, a), ab) / denom
    return -EPS <= t <= 1 + EPS and -EPS <= u <= 1 + EPS


def inside(p, polygon):
    # All callers supply convex polygons ordered counterclockwise.
    return all(cross(sub(b, a), sub(p, a)) >= -EPS
               for a, b in zip(polygon, polygon[1:] + polygon[:1]))


def convex_hull(points):
    points = sorted(set(points))
    def half(seq):
        result = []
        for p in seq:
            while len(result) >= 2 and cross(sub(result[-1], result[-2]), sub(p, result[-1])) <= 0:
                result.pop()
            result.append(p)
        return result
    return half(points)[:-1] + half(list(reversed(points)))[:-1]


def clearance(polygon, walls):
    best = float('inf')
    edges = list(zip(polygon, polygon[1:] + polygon[:1]))
    for a, b in walls:
        if inside(a, polygon) or inside(b, polygon):
            return 0.
        for c, d in edges:
            if segments_cross(a, b, c, d):
                return 0.
            best = min(best, point_segment(a, c, d)[0], point_segment(b, c, d)[0],
                       point_segment(c, a, b)[0], point_segment(d, a, b)[0])
    return best


def polygon_contains(p, polygon):
    """Ray parity for a simple (possibly concave) polygon; boundary included."""
    result = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if point_segment(p, a, b)[0] <= EPS:
            return True
        if (a[1] > p[1]) != (b[1] > p[1]):
            crossing_x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if p[0] < crossing_x:
                result = not result
    return result
