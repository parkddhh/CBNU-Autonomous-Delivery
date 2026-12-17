"""Trace observed lane pixels across image rows and fit quadratic curves."""
import cv2
import numpy as np


class LaneTracker:
    def __init__(self):
        self.previous = None
        self.shape = None

    def smooth(self, curves, shape):
        if len(curves) != 2:
            self.previous = None
            return curves
        if self.previous is not None and self.shape == shape:
            for side, curve in curves.items():
                ys = np.linspace(curve['low'], curve['high'], 12)
                current = np.polyval(curve['coeff'], ys)
                previous = np.polyval(self.previous[side], ys)
                if np.max(np.abs(current - previous)) < shape[1] * 0.10:
                    curve['coeff'] = 0.65 * curve['coeff'] + 0.35 * self.previous[side]
        self.previous = {side: curve['coeff'].copy() for side, curve in curves.items()}
        self.shape = shape
        return curves


def row_candidates(mask, top, bottom, step_override=None):
    height, width = mask.shape
    step = step_override or max(6, height // 60)
    rows = []
    for low in range(bottom - step, top - 1, -step):
        high = min(bottom, low + step)
        counts = np.count_nonzero(mask[max(top, low):high], axis=0)
        active = counts >= max(2, step // 4)
        padded = np.r_[False, active, False].astype(np.int8)
        starts = np.flatnonzero(np.diff(padded) == 1)
        ends = np.flatnonzero(np.diff(padded) == -1)
        points = []
        for start, end in zip(starts, ends):
            if not 2 <= end - start <= width * 0.09:
                continue
            weight = counts[start:end].sum()
            x = np.average(np.arange(start, end), weights=counts[start:end])
            points.append((float(x), float(weight)))
        rows.append(((low + high) / 2, sorted(points, key=lambda p: p[1], reverse=True)[:12]))
    return rows


def fit_path(points, height, width, require_measurement=True):
    ys, xs = np.array(points).T
    minimum_span=.10 if require_measurement else .04
    if len(points) < 5 or np.ptp(ys) < height * minimum_span:
        return None
    selected = np.ones(len(ys), dtype=bool)
    for _ in range(3):
        if selected.sum() < 5:
            return None
        coeff = np.polyfit(ys[selected] / height, xs[selected], 2)
        residual = np.abs(np.polyval(coeff, ys / height) - xs)
        selected = residual < max(5, width * 0.018)
    if selected.sum() < 5 or np.ptp(ys[selected]) < height * minimum_span:
        return None
    coeff = np.polyfit(ys[selected] / height, xs[selected], 2)
    low, high = ys[selected].min() / height, ys[selected].max() / height
    # A center measurement needs observed markings near the measurement row.
    if require_measurement and not low - 0.04 <= 0.72 <= high + 0.04:
        return None
    residual = np.abs(np.polyval(coeff, ys[selected] / height) - xs[selected])
    return {'coeff': coeff, 'low': low, 'high': high,
            'score': float(selected.sum() / (1 + residual.mean() / 5)),
            'points': np.column_stack((xs[selected], ys[selected]))}


def trace_curves(mask, top, bottom, require_measurement=True):
    height, width = mask.shape
    rows = row_candidates(mask, top, bottom,None if require_measurement else max(3,height//120))
    hypotheses = []
    # Seeds at several near-field rows handle dashed lines and boundaries that
    # leave the image near the bonnet. Neither side is classified by slope sign.
    for seed_index, (seed_y, seeds) in enumerate(rows):
        if seed_y < height * (.70 if require_measurement else .55):
            break
        for seed_x, _ in seeds[:6]:
            points = [(seed_y, seed_x)]
            misses = 0
            for y, candidates in rows[seed_index + 1:]:
                if len(points) >= 2:
                    recent = points[-min(4, len(points)):]
                    yy, xx = np.array(recent).T
                    slope, intercept = np.polyfit(yy, xx, 1)
                    prediction = slope * y + intercept
                else:
                    prediction = points[-1][1]
                margin = width * (0.085 if len(points) == 1 else 0.045) + misses * 4
                possible = [p for p in candidates if abs(p[0] - prediction) < margin]
                if possible:
                    chosen = min(possible, key=lambda p: abs(p[0] - prediction))
                    points.append((y, chosen[0]))
                    misses = 0
                else:
                    misses += 1
                    if misses > 5:
                        break
            curve = fit_path(points, height, width,require_measurement)
            if curve is not None:
                hypotheses.append(curve)
    distinct = []
    for curve in sorted(hypotheses, key=lambda c: c['score'], reverse=True):
        positions = np.polyval(curve['coeff'], [0.60, 0.72, 0.80])
        if all(np.max(np.abs(positions - np.polyval(c['coeff'], [0.60, 0.72, 0.80]))) > 12
               for c in distinct):
            distinct.append(curve)
        if len(distinct) >= 12:
            break
    return distinct


def detect_lanes(frame, with_measurement=False, tracker=None, with_curves=False, metric_mode=False):
    height, width = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, (15, 70, 80), (40, 255, 255))
    # Grey sunlit asphalt around V=170 must not merge with lane markings.
    white = cv2.inRange(hsv, (0, 0, 200), (179, 65, 255))
    top, bottom = int(height * 0.53), int(height * 0.84)
    polygon = np.array([[0, bottom], [int(width * 0.18), top],
                        [int(width * 0.82), top], [width - 1, bottom]], np.int32)
    roi = np.zeros((height, width), np.uint8)
    cv2.fillPoly(roi, [polygon], 255)
    mask = cv2.bitwise_and(cv2.bitwise_or(yellow, white), roi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    mask = cv2.bitwise_and(mask, roi)
    hypotheses = trace_curves(mask, top, bottom,require_measurement=not metric_mode)
    pairs = []
    for left in hypotheses:
        for right in hypotheses:
            low, high = max(left['low'], right['low']), min(left['high'], right['high'])
            if high - low < (.04 if metric_mode else .07):
                continue
            sample_y = np.linspace(low, high, 12)
            widths = np.polyval(right['coeff'], sample_y) - np.polyval(left['coeff'], sample_y)
            measurement_row=min(.72,high) if metric_mode else .72
            lx, rx = np.polyval(left['coeff'], measurement_row), np.polyval(right['coeff'], measurement_row)
            if not (np.all(widths > width * 0.025) and np.all(widths < width * 1.5)
                    and 50 < rx - lx < width * 1.4 and lx < width / 2 < rx):
                continue
            score = left['score'] + right['score']
            if tracker is not None and tracker.previous is not None and tracker.shape == frame.shape:
                shift = (abs(lx - np.polyval(tracker.previous['left'], 0.72))
                         + abs(rx - np.polyval(tracker.previous['right'], 0.72)))
                score /= 1 + shift / (width * 0.10)
            pairs.append((score, left, right))
    curves = {}
    if pairs:
        _, left, right = max(pairs, key=lambda pair: pair[0])
        curves = {'left': dict(left), 'right': dict(right)}
    elif hypotheses:
        strongest = hypotheses[0]
        side = 'left' if np.polyval(strongest['coeff'], 0.72) < width / 2 else 'right'
        curves = {side: dict(strongest)}
    if tracker is not None:
        curves = tracker.smooth(curves, frame.shape)
    output = frame.copy()
    cv2.polylines(output, [polygon], True, (255, 180, 0), 1)
    for curve in curves.values():
        ys = np.linspace(curve['low'], curve['high'], 60)
        xs = np.polyval(curve['coeff'], ys)
        points = np.column_stack((np.clip(xs, -width, width * 2), ys * height)).astype(np.int32)
        cv2.polylines(output, [points], False, (0, 255, 0), 3)
    found = list(curves)
    cv2.putText(output, 'Curves: ' + (', '.join(found) if found else 'none'),
                (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
    measurement = (float('nan'),) * 3
    if len(curves) == 2 and (not metric_mode or all(c['low']<=.72<=c['high'] for c in curves.values())):
        lx = np.polyval(curves['left']['coeff'], 0.72)
        rx = np.polyval(curves['right']['coeff'], 0.72)
        center = (lx + rx) / 2
        error = center - width / 2
        measurement = (float(error), float(error / (width / 2)), float(rx - lx))
        y = int(height * 0.72)
        cv2.line(output, (int(lx), y), (int(rx), y), (255, 255, 0), 2)
        cv2.circle(output, (int(center), y), 6, (255, 255, 0), -1)
        cv2.line(output, (width // 2, y - 18), (width // 2, y + 18), (0, 0, 255), 2)
        cv2.putText(output, f'Center offset: {error:+.0f} px (+right)', (12, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
        direction = 'LEFT' if error < -10 else 'RIGHT' if error > 10 else 'NEAR CENTER'
        cv2.putText(output, f'Lane center: {direction}', (12, 80),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
    else:
        cv2.putText(output, 'Center unavailable', (12, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
    if with_curves:return output,mask,found,measurement,curves
    return (output, mask, found, measurement) if with_measurement else (output, mask, found)
