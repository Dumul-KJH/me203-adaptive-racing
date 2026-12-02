"""Wall-floor boundary per image column (numpy, runs on the Raspberry Pi).

Input: the processed BGR frame (320 x 240, already rotated by 180 deg).
Output: [(u, v), ...] with one entry per sampled column. v is the image row of
the lowest wall pixel above the floor (the floor-wall boundary), or None when
the column shows no wall.

Method: the floor colour is the mean of a patch at the bottom of the image
(or a fixed colour from BoundaryParams). A pixel is "not floor" when any
channel differs by more than the tolerance. Scanning a column upwards from
the bottom, the boundary is where the first run of min_wall_run_px non-floor
rows begins.

Limits: anything on the floor that is not floor-coloured (tape lines, the
finish line, shadows darker than the tolerance) is taken as a wall if it is at
least min_wall_run_px rows tall. Check with real track images.
"""
from typing import List, Optional, Tuple

from racing.fusion.params import BoundaryParams

Column = Tuple[float, Optional[float]]


def floor_model(image, p: BoundaryParams):
    """Floor colour mean and per-channel tolerance (numpy arrays of 3)."""
    import numpy as np
    if p.floor_color_bgr is not None:
        return np.asarray(p.floor_color_bgr, dtype=np.float32), np.full(3, p.floor_tolerance, dtype=np.float32)
    h, w = image.shape[:2]
    half = max(1, int(w * p.floor_patch_width_frac / 2))
    patch = image[h - p.floor_patch_rows:, w // 2 - half:w // 2 + half].reshape(-1, 3).astype(np.float32)
    tolerance = np.clip(p.floor_sigma * patch.std(axis=0), p.min_tolerance, p.max_tolerance)
    return patch.mean(axis=0), tolerance


def extract_boundary(image, p: Optional[BoundaryParams] = None) -> List[Column]:
    import numpy as np
    p = p or BoundaryParams()
    image = np.asarray(image)
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("expected a BGR image of shape (height, width, 3)")
    h, w = image.shape[:2]
    mean, tolerance = floor_model(image, p)
    columns = np.arange(p.column_step_px // 2, w, p.column_step_px)
    sub = image[:, columns, :].astype(np.float32)                    # (h, n, 3)
    not_floor = (np.abs(sub - mean) > tolerance).any(axis=2)         # (h, n)

    n = p.min_wall_run_px
    counts = np.cumsum(not_floor, axis=0, dtype=np.int32)
    run = counts.copy()
    run[n:] -= counts[:-n]                                           # non-floor rows in [v-n+1, v]
    wall = run >= n
    wall[:n - 1] = False
    has_wall = wall.any(axis=0)
    lowest = h - 1 - np.argmax(wall[::-1], axis=0)                   # bottom row of the lowest wall run
    return [(float(u), float(v) if ok else None) for u, v, ok in zip(columns, lowest, has_wall)]
