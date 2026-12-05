"""Causal real-FPV corridor analysis; no simulator or physical actuation."""

from dataclasses import dataclass
import math

import numpy as np
from PIL import Image

from simulation.controller import intervals


def wheel_percent(steering):
    return 50*(1+float(np.clip(steering, -1, 1)))


@dataclass
class Analysis:
    status: str
    reason: str
    centers: list
    boundaries: list
    wheel: float | None
    speed: float
    rows_used: int
    two_edges: int
    rows_total: int


class LaneAnalyzer:
    """Follow the near connected road, treating internal dashes as paint."""

    def __init__(self, config=None):
        config = config or {}
        self.max_paint_gap = config.get('max_paint_gap_px', 50)
        self.width_weight = config.get('width_history_weight', .1)
        self.steering_tau = config.get('steering_tau_s', .08)
        self.width_model = None
        self.previous_steering = 0.
        self.previous_time = None
        self.last_valid = None

    def update(self, image, timestamp):
        rgb = np.asarray(Image.fromarray(image).resize((320, 180), Image.Resampling.BILINEAR)).astype(np.int16)
        h, w = rgb.shape[:2]
        maximum, minimum = rgb.max(2), rgb.min(2)
        # Real asphalt is often blue/chromatic, unlike the synthetic gray mask.
        road = ((maximum < 160) & (maximum > 8) &
                (rgb[:, :, 2] >= rgb[:, :, 0]-5) &
                (rgb[:, :, 1] >= rgb[:, :, 0]-8))
        scenery = ((rgb[:, :, 1]-rgb[:, :, 0] > 16) &
                   (rgb[:, :, 2]-rgb[:, :, 1] < 25))
        road &= ~scenery
        paint = (maximum-minimum < 45) & (minimum > 75) & ~scenery
        rows = np.linspace(int(.96*h), int(.53*h), 20).astype(int)
        centers, boundaries, widths = [], [], []
        predicted = w/2
        two_edges = 0
        if self.last_valid is not None and timestamp-self.last_valid > .5:
            self.width_model = None
            self.previous_steering = 0.
        for y in rows:
            candidates = intervals(road[y-1:y+2].mean(0) > .45,
                                   paint[y-1:y+2].mean(0) > .5, max_gap=self.max_paint_gap)
            def distance(pair):
                a, b = pair
                return max(a-predicted, predicted-b, 0)
            candidates.sort(key=distance)
            if not candidates or distance(candidates[0]) > 35:
                continue
            if (len(candidates)>1 and distance(candidates[0])>0 and
                    distance(candidates[1])-distance(candidates[0]) < 6):
                continue
            a, b = candidates[0]
            left, right = a <= 2, b >= w-3
            if left and right:
                continue  # no observed border; do not fabricate a midpoint
            partial = left or right
            if partial:
                if self.width_model is None:
                    continue
                width = float(np.clip(np.polyval(self.width_model, y), 25, 600))
                center = b-width/2 if left else a+width/2
                if not 0 <= center < w:
                    continue
            else:
                center = (a+b)/2
                two_edges += 1
                widths.append((y, b-a))
            centers.append((float(center), int(y), partial))
            boundaries.append((int(a), int(b), int(y), left, right))
            predicted = center
        if len(widths) >= 3:
            ys, values = np.array(widths).T
            model = np.polyfit(ys, values, 1)
            if 1 < model[0] < 8:
                self.width_model = model if self.width_model is None else (1-self.width_weight)*self.width_model+self.width_weight*model
        # Reject isolated fragments and fit only supported row midpoints.
        if len(centers) >= 7:
            xs, ys, flags = np.array(centers).T
            fit = np.polyfit(ys, xs, 2)
            keep = abs(xs-np.polyval(fit, ys)) <= 20
            if keep.sum() >= 7:
                fit = np.polyfit(ys[keep], xs[keep], 2)
                fitted = []
                for (x,y,p), (a,b,_,_,_), ok in zip(centers,boundaries,keep):
                    if not ok:
                        continue
                    center = float(np.clip(np.polyval(fit,y),a,b))
                    xx = int(round(center))
                    support = (road | paint)[max(0,y-1):y+2,max(0,xx-2):min(w,xx+3)].mean()
                    if support > .5:
                        fitted.append((center,int(y),bool(p)))
                centers = fitted
            else:
                centers = []
        valid = [(x, y, p) for x, y, p in centers if .57*h <= y <= .8*h]
        if len(centers) < 7 or len(valid) < 4 or (two_edges < 3 and self.width_model is None):
            self.previous_time = timestamp
            return Analysis('INVALID', 'insufficient_or_conflicting_boundaries', [], [],
                            None, 0., len(centers), two_edges, len(rows))
        far = float(np.median([x for x, y, p in valid[-4:]]))
        near = float(np.median([x for x, y, p in valid[:4]]))
        target = float(np.clip(2.5*(far-160)/160+.5*(near-160)/160, -1, 1))
        dt = .04 if self.previous_time is None else max(0, timestamp-self.previous_time)
        alpha = 1-math.exp(-dt/self.steering_tau)
        steering = alpha*target+(1-alpha)*self.previous_steering
        self.previous_steering, self.previous_time, self.last_valid = steering, timestamp, timestamp
        partial = any(p for x, y, p in centers) or len(centers) < 16
        status = 'PARTIAL' if partial else 'VALID'
        speed = 60-35*abs(steering)
        if partial:
            speed = min(speed, 25.)
        return Analysis(status, 'single_edge_inferred_or_sparse' if partial else 'two_edges',
                        centers, boundaries, wheel_percent(steering), speed,
                        len(centers), two_edges, len(rows))
