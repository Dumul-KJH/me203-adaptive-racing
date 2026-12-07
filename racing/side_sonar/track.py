"""Nominal course geometry for offline simulation only (never a navigation map).

Layout from the 2026-12-04 centreline sketch (racing/simulation/measured_track.py):
top -> C1 -> long -> C2 -> bottom -> C3 -> lower_right -> C4 -> C5 -> upper_right -> C6.
All corners are 90 deg. C4 (left) and C5 (right) form an S bend without a straight.
The sketch values are approximate; the operator also reported an inner corner radius
of 0.12 m (centreline 0.345 m) against the sketch's 0.38 m, so both are simulated.
The two straights that close the loop (long, bottom) are derived from the S radius.
"""
from dataclasses import dataclass

from racing.simulation.tracks import build_track


@dataclass(frozen=True)
class CourseGeometry:
    top_m: float = 0.780
    lower_right_m: float = 0.782
    upper_right_m: float = 1.564
    corner_radius_m: float = 0.345     # centreline radius of C1, C2, C3, C6
    s_radius_m: float = 0.345          # centreline radius of C4 and C5
    width_m: float = 0.45

    @property
    def long_m(self) -> float:
        return self.lower_right_m + self.upper_right_m + 2 * self.s_radius_m

    @property
    def bottom_m(self) -> float:
        return self.top_m + 2 * self.s_radius_m

    def segments(self):
        """(label, kind, value): kind 'straight' (length m) or 'turn' (signed deg)."""
        rq, rs = self.corner_radius_m, self.s_radius_m
        return (("top", self.top_m, None), ("C1", 90, rq), ("long", self.long_m, None),
                ("C2", 90, rq), ("bottom", self.bottom_m, None), ("C3", 90, rq),
                ("lower_right", self.lower_right_m, None), ("C4", 90, rs), ("C5", -90, rs),
                ("upper_right", self.upper_right_m, None), ("C6", 90, rq))

    def spec(self):
        out = []
        for _label, value, radius in self.segments():
            out.append({"straight_m": value} if radius is None else {"turn_deg": value, "radius_m": radius})
        return {"width_m": self.width_m, "closed": True, "arc_step_deg": 2.0, "segments": out}

    def build(self):
        return build_track(self.spec())

    def labels_by_distance(self):
        """[(start_s, end_s, label)] along the centreline."""
        import math
        s, out = 0.0, []
        for label, value, radius in self.segments():
            length = value if radius is None else math.radians(abs(value)) * radius
            out.append((s, s + length, label))
            s += length
        return out
