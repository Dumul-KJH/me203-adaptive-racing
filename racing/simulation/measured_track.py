"""Measured centreline hypothesis, hardware-free.

2026-12-04 operator sketch: all lengths are centreline dimensions (mm).
Four R380 quarter turns; S bend geometry inferred from closure, not measured.
Width 450 mm is an estimate. The origin is the top straight's right tangent,
heading along the top straight toward the first left bend. Not the finish line.
Only an offline model; do not use as a navigation map without registration.
"""
from dataclasses import dataclass, replace
import math
import random

from racing.simulation.tracks import build_track


@dataclass(frozen=True)
class Dimensions:
    top: float = .780
    long_side: float = 3.128
    bottom: float = 1.560
    lower_right: float = .782
    upper_right: float = 1.564
    radius: float = .380
    width: float = .450

    def __post_init__(self):
        if not all(math.isfinite(v) and v > 0 for v in vars(self).values()):
            raise ValueError("positive finite dimensions required")
        if self.bottom <= self.top or self.long_side <= self.lower_right + self.upper_right:
            raise ValueError("S displacement must be positive")
        if self.radius <= self.width / 2:
            raise ValueError("corner radius must exceed half width")


@dataclass(frozen=True)
class Segment:
    label: str
    length: float
    curvature: float = 0.0


def segments(d):
    dx, dy = d.bottom - d.top, d.long_side - d.lower_right - d.upper_right
    # Two symmetric arcs, with a straight between them only if dx > dy.
    phi = min(math.pi / 2, 2 * math.atan2(dx, dy))
    radius = dy / (2 * math.sin(phi))
    connector = max(0.0, dx - dy)
    if radius <= d.width / 2:
        raise ValueError("S radius must exceed half width")
    q = math.pi * d.radius / 2
    out = [Segment("top", d.top), Segment("C1", q, 1/d.radius),
           Segment("long", d.long_side), Segment("C2", q, 1/d.radius),
           Segment("bottom", d.bottom), Segment("C3", q, 1/d.radius),
           Segment("lower_right", d.lower_right), Segment("C4", radius * phi, 1/radius)]
    if connector > 1e-9:
        out.append(Segment("S_connector", connector))
    out += [Segment("C5", radius * phi, -1/radius),
            Segment("upper_right", d.upper_right), Segment("C6", q, 1/d.radius)]
    return tuple(out)


def advance(pose, distance, curvature):
    x, y, heading = pose
    angle = heading + distance * curvature
    if abs(curvature) < 1e-12:
        return x + distance * math.cos(heading), y + distance * math.sin(heading), angle
    return (x + (math.sin(angle) - math.sin(heading))/curvature,
            y - (math.cos(angle) - math.cos(heading))/curvature, angle)


def length(d):
    return sum(s.length for s in segments(d))


def closure(d):
    pose = (0., 0., 0.)
    for seg in segments(d):
        pose = advance(pose, seg.length, seg.curvature)
    return pose


def samples(d, step=.025):
    """Uniform arc-length samples of (x, y, heading, curvature, segment label)."""
    if not math.isfinite(step) or not .005 <= step <= .10:
        raise ValueError("step in [.005, .10] m required")
    segs = segments(d)
    total = sum(s.length for s in segs)
    n = math.ceil(total / step)
    pose, offset, i = (0., 0., 0.), 0., 0
    out = []
    for j in range(n):
        s = total * j / n
        while i < len(segs)-1 and s >= offset + segs[i].length:
            old = segs[i]
            pose = advance(pose, old.length, old.curvature)
            offset += old.length
            i += 1
        seg = segs[i]
        out.append((*advance(pose, s-offset, seg.curvature), seg.curvature, seg.label))
    return tuple(out)


def simulator_spec(d):
    """Compatible with existing racing.simulation.tracks.build_track."""
    if math.hypot(*closure(d)[:2]) > 1e-8:
        raise ValueError("track does not close")
    return {"width_m": d.width, "closed": True, "arc_step_deg": 2.0,
            "segments": [({"straight_m": s.length} if not s.curvature else
                          {"turn_deg": math.degrees(s.length*s.curvature),
                           "radius_m": 1/abs(s.curvature)}) for s in segments(d)]}


def simulator_track(d):
    return build_track(simulator_spec(d))


def variants(d, count=8, seed=42):
    """Illustrative geometry stress cases, not a measured assembly distribution."""
    rng = random.Random(seed)
    out = []
    for _ in range(count):
        for attempt in range(100):
            try:
                trial = replace(d, **{k: getattr(d,k)*rng.uniform(.95,1.05)
                                       for k in ("top","long_side","bottom","lower_right","upper_right")},
                                radius=d.radius*rng.uniform(.90,1.10),
                                width=d.width+rng.uniform(-.03,.03))
                segments(trial)  # reject impossible S geometry
                out.append(trial)
                break
            except ValueError:
                continue
        else:
            raise ValueError("could not construct closed variant")
    return tuple(out)
