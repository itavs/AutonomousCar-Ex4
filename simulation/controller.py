"""Image-only corridor following for the synthetic task-4 mat."""

from dataclasses import dataclass

import numpy as np


@dataclass
class Decision:
    steering: float
    throttle: float
    brake: float
    confidence: float
    reason: str
    centers: list
    boundaries: list


def intervals(mask, paint, max_gap=160):
    """Bridge narrow painted marks, retaining distinct neighboring corridors."""
    indices = np.flatnonzero(mask)
    if not len(indices):
        return []
    split = np.flatnonzero(np.diff(indices) > 1) + 1
    groups = [(int(group[0]), int(group[-1])) for group in np.split(indices, split)]
    merged = []
    for a, b in groups:
        if merged:
            previous_a, previous_b = merged[-1]
            gap = a - previous_b - 1
            if gap <= max_gap and (gap <= 10 or paint[previous_b+1:a].mean() > .45):
                merged[-1] = (previous_a, b)
                continue
        merged.append((a, b))
    return [(a, b) for a, b in merged if b - a >= 12]


class ImageController:
    def __init__(self, config=None):
        config = config or {}
        self.steering_gain = config.get('steering_gain', 1.)
        self.throttle_scale = config.get('throttle_scale', 1.)
        self.current_weight = config.get('steering_current_weight', .65)
        self.previous_steering = 0.0
        self.width_slope = None

    def update(self, image):
        h, w = image.shape[:2]
        rgb = image.astype(np.int16)
        chroma = rgb.max(axis=2) - rgb.min(axis=2)
        asphalt = (chroma < 35) & (rgb.max(axis=2) < 115) & (rgb.max(axis=2) > 8)
        neutral_paint = (chroma < 65) & (rgb.min(axis=2) > 60)
        rows = np.linspace(int(.95 * h), int(.53 * h), 14).astype(int)
        predicted = w / 2
        centers, boundaries, measured_widths = [], [], []
        single = 0
        for y in rows:
            row = asphalt[max(0, y - 1):y + 2].mean(axis=0) > .45
            paint = neutral_paint[max(0, y - 1):y + 2].mean(axis=0) > .4
            candidates = intervals(row, paint)
            if not candidates:
                continue
            def distance(pair):
                a, b = pair
                return max(a - predicted, predicted - b, 0)
            candidates.sort(key=distance)
            if (len(candidates) > 1 and distance(candidates[0]) > 0 and
                    distance(candidates[1])-distance(candidates[0]) < .02*w):
                # No supported choice between similarly close road fragments.
                continue
            a, b = candidates[0]
            if distance((a, b)) > .12 * w:
                continue
            clipped_left, clipped_right = a <= 2, b >= w - 3
            center = (a + b) / 2
            if self.width_slope is not None and clipped_left != clipped_right:
                expected_width = self.width_slope * (y - .46 * h)
                center = b - expected_width / 2 if clipped_left else a + expected_width / 2
                single += 1
            elif not clipped_left and not clipped_right and b - a > 25 and .73*h <= y <= .9*h:
                measured_widths.append((b - a) / (y - .46 * h))
            center = float(np.clip(center, 0, w-1))
            centers.append((float(center), int(y)))
            boundaries.append((a, b, int(y), clipped_left or clipped_right))
            predicted = center
        if len(measured_widths) >= 2:
            measured = float(np.clip(np.median(measured_widths), 2.5, 4.5))
            self.width_slope = measured if self.width_slope is None else .9 * self.width_slope + .1 * measured
        valid = [(x, y) for x, y in centers if .53 * h <= y <= .73 * h]
        confidence = min(1., len(centers) / len(rows))
        visible_edges = sum(a > 2 or b < w-3 for a, b, _, _ in boundaries)
        if len(valid) < 3 or len(centers) < 7 or visible_edges < 3:
            return Decision(0., 0., 1., confidence, "insufficient_visual_corridor", centers, boundaries)
        far = np.mean([x for x, y in valid[-3:]])
        near = np.mean([x for x, y in valid[:3]])
        error_far = (far - w / 2) / (w / 2)
        error_near = (near - w / 2) / (w / 2)
        raw = float(np.clip(self.steering_gain * (2.5 * error_far + .5 * error_near), -1., 1.))
        steering = self.current_weight * raw + (1-self.current_weight) * self.previous_steering
        self.previous_steering = steering
        throttle = .065 - .030 * min(1., abs(steering) * 1.5)
        if confidence < .8:
            throttle = min(throttle, .055)
        throttle = float(np.clip(throttle*self.throttle_scale, 0, 1))
        reason = "one_boundary_inferred" if single else "visual_corridor"
        return Decision(steering, throttle, 0., confidence, reason, centers, boundaries)
