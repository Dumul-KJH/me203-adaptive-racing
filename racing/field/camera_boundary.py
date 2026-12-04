"""Experimental field boundary extractor for the low camera.

Unlike a fixed bottom-patch floor colour, follow a coherent horizontal
edge/ridge. The search band is calibrated to the stationary 12/04 field
recording (320x240); it is NOT a general obstacle detector. The independent
ultrasonic supervisor is still required. Do not use for unvalidated tracks.
"""
def extract_boundary(image, p):
    import cv2
    import numpy as np

    h, w = image.shape[:2]
    columns = np.arange(p.column_step_px // 2, w, p.column_step_px)
    if len(columns) == 0 or h < 12:
        return []
    lo, hi = max(3, round(h * 40 / 240)), min(h - 3, round(h * 122 / 240))
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32)
    gray = cv2.GaussianBlur(gray, (5, 3), 0)
    grad = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)) / 8
    ridge = np.zeros_like(gray)
    ridge[3:-3] = np.maximum(0, (gray[:-6] + gray[6:]) / 2 - gray[3:-3])
    score = cv2.blur(grad + ridge, (9, 3))

    # Find a smooth boundary across columns by dynamic programming.
    local = score[lo:hi, columns].T - 0.035 * np.arange(lo, hi)[None, :]
    rows = np.arange(hi - lo)
    penalty = 2.0 * np.abs(rows[:, None] - rows[None, :])
    cost = local[0]
    prev = []
    for col in local[1:]:
        v = cost[:, None] - penalty
        prev.append(v.argmax(axis=0))
        cost = col + v.max(axis=0)
    path = [int(cost.argmax())]
    for back in reversed(prev):
        path.append(int(back[path[-1]]))
    ys = np.asarray(path[::-1]) + lo

    # Do not report a made-up wall in a blank image or at a clipped search edge.
    valid = (score[ys, columns] >= 6.0) & (ys > lo) & (ys < hi - 1)
    if valid.mean() < 0.6:
        return [(float(u), None) for u in columns]
    return [(float(u), float(y) if ok else None) for u, y, ok in zip(columns, ys, valid)]
