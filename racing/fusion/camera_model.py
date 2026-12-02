"""Pinhole camera over a flat floor, with pitch, roll and height.

Frames (all metres / radians):
    Ground frame at the lens: X forward, Y left, floor at Z = -height.
    Image: u to the right, v down, after the 180 deg rotation of the raw frame.

Pose:
    pitch  downward tilt of the optical axis (positive = looking down)
    roll   rotation of the image about the optical axis (positive = the image
           content turns clockwise on screen, i.e. the camera rolls left)
    height lens height above the floor

A low camera makes floor distances very sensitive to pitch: with the lens at
24 mm, 1 deg of pitch moves a point 15 cm ahead by about 10 %, and a point
50 cm ahead by much more. That is why the pitch is re-estimated every frame
(see perception.py) instead of assuming the resting tilt.
"""
from dataclasses import dataclass
import math
from typing import Optional, Tuple


@dataclass(frozen=True)
class CameraPose:
    pitch_rad: float
    roll_rad: float
    height_m: float


class PinholeCamera:
    def __init__(self, width_px: int, height_px: int, vfov_rad: float):
        self.width = width_px
        self.height = height_px
        self.cx = (width_px - 1) / 2
        self.cy = (height_px - 1) / 2
        self.f = (height_px / 2) / math.tan(vfov_rad / 2)

    @property
    def hfov_rad(self) -> float:
        return 2 * math.atan((self.width / 2) / self.f)

    # ---- camera axes in the ground frame ---------------------------------
    @staticmethod
    def _axes(pitch: float):
        c, s = math.cos(pitch), math.sin(pitch)
        forward = (c, 0.0, -s)
        right = (0.0, -1.0, 0.0)
        down = (-s, 0.0, -c)
        return forward, right, down

    def project_direction(self, dx: float, dy: float, dz: float, pose: CameraPose) -> Optional[Tuple[float, float]]:
        """Image point of a direction / relative position (dx, dy, dz) from the lens."""
        fwd, right, down = self._axes(pose.pitch_rad)
        zc = dx * fwd[0] + dy * fwd[1] + dz * fwd[2]
        if zc <= 1e-9:
            return None
        xc = dx * right[0] + dy * right[1] + dz * right[2]
        yc = dx * down[0] + dy * down[1] + dz * down[2]
        cr, sr = math.cos(pose.roll_rad), math.sin(pose.roll_rad)
        xr = xc * cr + yc * sr
        yr = -xc * sr + yc * cr
        return self.cx + self.f * xr / zc, self.cy + self.f * yr / zc

    def project_ground(self, x: float, y: float, pose: CameraPose) -> Optional[Tuple[float, float]]:
        """Image point of the floor point (x forward, y left) relative to the lens."""
        return self.project_direction(x, y, -pose.height_m, pose)

    def ground_from_pixel(self, u: float, v: float, pose: CameraPose) -> Optional[Tuple[float, float]]:
        """Floor point (x forward, y left) seen at pixel (u, v), or None above the horizon."""
        xc, yc = self.unroll(u, v, pose.roll_rad)
        return self.ground_from_unrolled(xc, yc, pose.pitch_rad, pose.height_m)

    def ground_from_unrolled(self, xc: float, yc: float, pitch: float, height: float) -> Optional[Tuple[float, float]]:
        """Floor point seen at normalised image coordinates with the roll already removed."""
        fwd, right, down = self._axes(pitch)
        dx = fwd[0] + xc * right[0] + yc * down[0]
        dy = fwd[1] + xc * right[1] + yc * down[1]
        dz = fwd[2] + xc * right[2] + yc * down[2]
        if dz >= -1e-9:
            return None
        t = height / -dz
        return t * dx, t * dy

    def unroll(self, u: float, v: float, roll: float) -> Tuple[float, float]:
        """Normalised image coordinates with the roll removed."""
        xr, yr = (u - self.cx) / self.f, (v - self.cy) / self.f
        cr, sr = math.cos(roll), math.sin(roll)
        return xr * cr - yr * sr, xr * sr + yr * cr

    def pitch_yaw_from_vanishing_point(self, u: float, v: float, roll: float) -> Tuple[float, float]:
        """Camera pitch and corridor yaw (left positive) from the corridor vanishing point.

        A floor direction at yaw psi has normalised image coordinates
        x = -tan(psi) / cos(pitch), y = -tan(pitch) (before roll).
        """
        x, y = self.unroll(u, v, roll)
        pitch = math.atan(-y)
        yaw = math.atan(-x * math.cos(pitch))
        return pitch, yaw
