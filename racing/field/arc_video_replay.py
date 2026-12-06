"""Offline-only wall/arc diagnostics on recorded field video.

Use a fixed recorded pitch, not a new calibration. Decode only saved frames.
Unknown space is not free; camera boundaries and sonar hits are hypotheses.
Never produces a ControlCommand and is not imported by the live runner.
"""
import argparse
from collections import deque
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace

from racing.field.arc_candidates import Geometry, evaluate, observed_hits
from racing.field.camera_boundary import extract_boundary


def project_columns(columns, camera):
    """Ground-plane projection in rear-axle coordinates (zero roll assumed)."""
    f = camera['image_height_px'] / (2 * math.tan(camera['vfov_rad'] / 2))
    cx, cy = (camera['image_width_px'] - 1) / 2, (camera['image_height_px'] - 1) / 2
    c, s = math.cos(camera['tilt_rad']), math.sin(camera['tilt_rad'])
    points = []
    for u, v in columns:
        if v is None:
            continue
        q = (v - cy) / f
        down = s + q * c
        if down <= 0:
            continue
        x = camera['height_m'] * (c - q * s) / down
        y = -camera['height_m'] * (u - cx) / (f * down)
        if x > 0 and math.hypot(x, y) <= camera['max_range_m']:
            points.append((x + camera['lens_x_m'], y + camera['lens_y_m']))
    return tuple(points)


class DirectionVotes:
    """Diagnostic agreement across 3 distinct recent saved frames, not a turn latch."""
    def __init__(self):
        self.history = deque(maxlen=3)

    def update(self, t, direction):
        if direction is None:
            self.history.clear()
            return None
        if self.history and (t <= self.history[-1][0] or t - self.history[-1][0] > 0.2):
            self.history.clear()
        self.history.append((t, direction))
        if len(self.history) == 3 and all(d == direction for _, d in self.history):
            return direction
        return None


def compare(g, curvatures, hits, walls, reference, horizon):
    """Rank observed-clearance candidates only; never certify route coverage."""
    results = [evaluate(g, k, hits + walls, reference, horizon=horizon) for k in curvatures]
    eligible = [a for a in results if a['observed_clearance_m'] is not None
                and a['observed_clearance_m'] >= 0.02]
    # A nominal choice requires actual observations from both sources, and
    # at least three distinct path points reaching the evaluation horizon.
    if not hits or len(walls) < 8 or len(set(reference)) < 3 or max(math.hypot(*p) for p in reference) < horizon:
        return results, None, 'insufficient_evidence'
    if not eligible:
        return results, None, 'no_candidate_with_observed_margin'
    best = min(eligible, key=lambda a: (a['reference_error_m'], -a['observed_clearance_m']))
    return results, best, 'nominal_only'


def replay_video(run_dir, horizon=0.35):
    import cv2
    cfg = json.loads((run_dir / 'config.json').read_text())
    m, p, cam = cfg['measurements'], cfg['fusion_params'], cfg['perception_params']
    if cam is None:
        raise ValueError('recorded camera calibration required')
    v = m['vehicle']
    g = Geometry(v['wheelbase_m'], v['rear_axle_to_front_bumper_m'],
                 v['rear_axle_to_rear_bumper_m'], v['max_width_m'] / 2)
    kmax = math.tan(p['vehicle']['max_steering_rad']) / g.wheelbase
    curvatures = [kmax * i / 4 for i in range(-4, 5)]
    with (run_dir / 'frames.csv').open(newline='') as f:
        frames = [r for r in csv.DictReader(f) if r['video_index'] and r['dropped'] == '0']
    with (run_dir / 'control.csv').open(newline='') as f:
        rows = list(csv.DictReader(f))
    cap = cv2.VideoCapture(str(run_dir / 'video.mp4'))
    votes, i = DirectionVotes(), -1
    try:
        if not cap.isOpened():
            raise ValueError('recorded video not readable')
        for index, frame in enumerate(frames):
            if int(frame['video_index']) != index:
                raise ValueError('non-contiguous saved frame indices')
            ok, raw = cap.read()
            if not ok:
                raise ValueError('missing saved video frame')
            t = float(frame['captured_at_s'])
            # Select the latest control row at or before capture, never a future row.
            while i + 1 < len(rows) and float(rows[i+1]['now_s']) <= t:
                i += 1
            if i < 0 or t - float(rows[i]['now_s']) > 0.10:
                votes.update(t, None)
                continue
            row = dict(rows[i], now_s=str(t))
            ref = ()
            if (row['track_valid'] == '1' and row['track_captured_at_s'] and
                    0 <= t - float(row['track_captured_at_s']) <= p['camera']['max_age_s']):
                ref = tuple(tuple(q) for q in json.loads(row['track_centerline'] or '[]') if q[0] > 0)
            hits = observed_hits(row, m['ultrasonic'], p['ultrasonic']['max_age_s'], p['ultrasonic']['max_range_m'])
            image = cv2.rotate(cv2.resize(raw, (cam['image_width_px'], cam['image_height_px']),
                                          interpolation=cv2.INTER_AREA), cv2.ROTATE_180)
            walls = project_columns(extract_boundary(image, SimpleNamespace(column_step_px=6)), cam)
            candidates, best, reason = compare(g, curvatures, hits, walls, ref, horizon)
            direction = None if best is None else (1 if best['curvature_inv_m'] > 0 else -1 if best['curvature_inv_m'] < 0 else 0)
            agreed = votes.update(t, direction)
            yield {'video_index': index, 'elapsed_s': t - float(rows[0]['now_s']),
                   'recorded_steer_rad': float(row['steering_rad']), 'camera_points': len(walls),
                   'sonar_points': len(hits), 'reason': reason, 'nominal_best': best,
                   'direction_agreement': agreed, 'coverage_verified': False,
                   'candidates': candidates}
    finally:
        cap.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--horizon', type=float, default=0.35)
    args = ap.parse_args()
    for row in replay_video(args.run_dir, args.horizon):
        print(json.dumps(row, allow_nan=False))


if __name__ == '__main__':
    main()
