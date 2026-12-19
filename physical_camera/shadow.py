"""Straight-road image geometry and display-only steering. No control or transport API."""

from dataclasses import dataclass, fields
from math import exp, isfinite
from statistics import median

import numpy as np

from .observation import Calibration


PROFILE = Calibration(detector='kappa', max_age=.20)
NEAR, FAR = 145, 115
COUNT = 25


@dataclass(frozen=True)
class Road:
    near: float
    far: float
    width: float
    far_width: float

    @property
    def horizon_x(self):
        # Horizontal intersection of fitted left/right lines, in image pixels.
        return self.near + (self.far-self.near)*self.width/(self.width-self.far_width)

    def x(self, y):
        return self.near + (self.far-self.near)*(NEAR-y)/(NEAR-FAR)


def measure(result):
    """Require two coherent boundaries spanning both scan lines on a straight."""
    if (not result or result.status != 'VALID' or result.direction != 'S'
            or result.conflict or not all(result.confidence[:2])):
        return None
    pairs = [(y, l, r) for l, r, y, ml, mr in result.boundaries
             if not ml and not mr and FAR <= y <= NEAR]
    if len(pairs) < 6 or not {NEAR, FAR} <= {p[0] for p in pairs}:
        return None
    ys, left, right = np.array(pairs, dtype=float).T
    if not np.isfinite(pairs).all() or min(right-left) < 30:
        return None
    # Reject inconsistent edge assignments instead of extrapolating a bend.
    slopes, offsets = np.polyfit(ys, np.column_stack((left, right)), 1)
    if any(max(abs(ys*m+b-edge)) > 3 for m, b, edge in zip(slopes, offsets, (left, right))):
        return None
    lo, hi = slopes*NEAR+offsets
    a, b = slopes*FAR+offsets
    if not .3 < (b-a)/(hi-lo) < .82:
        return None
    return Road(float((lo+hi)/2), float((a+b)/2), float(hi-lo), float(b-a))


def stable_reference(samples):
    if len(samples) != COUNT:
        return None
    values = [[getattr(p, field.name) for p in samples] for field in fields(Road)]
    if any(max(series)-min(series) > 4 for series in values):
        return None
    return Road(*(median(series) for series in values))


@dataclass(frozen=True)
class Proposal:
    lateral_px: float
    heading_px: float
    correction_pct: float


class Shadow:
    """Positive means road to the right. Never hold a prediction over loss."""

    def __init__(self):
        self.last = None

    def update(self, road, reference, timestamp, attempt):
        prior = self.last
        self.last = None
        if road is None or reference is None or not isfinite(timestamp):
            return None
        if (abs(road.width/reference.width-1) > .15 or
                abs(road.far_width/reference.far_width-1) > .15):
            return None
        lateral = road.near-reference.near
        heading = road.horizon_x-reference.horizon_x
        # Project choices for shadow evaluation only. Both inputs use grid pixels.
        offset = .65*lateral + .35*heading
        target = float(np.clip(100*(offset-np.clip(offset, -3., 3.))/reference.width, -25, 25))
        if prior and prior[0] == attempt and prior[1] == reference:
            dt = timestamp-prior[2]
            if dt <= 0:
                return None
            if dt <= PROFILE.max_age and target*prior[3] > 0:
                target += exp(-dt/.10)*(prior[3]-target)
        self.last = attempt, reference, timestamp, target
        return Proposal(lateral, heading, target)


class Stationary:
    """Explicit centered reference, then independent physical left/right checks."""

    def __init__(self, reference=None):
        self.reference = reference
        self.checks = {}
        self.pose = None
        self.samples = []
        self.message = ('Reference loaded. Check CENTER at the centered pose' if reference else
                        'Center the car parallel to the borders, then press C')
        self.previous = None
        self.shadow = Shadow()
        self.road = self.proposal = None

    def begin(self, pose):
        if pose == 'C':
            self.reference = None
            self.proposal = None
            self.shadow = Shadow()
            self.checks.clear()
        elif pose not in ('L', 'R') or self.reference is None:
            self.message = 'Capture the center first'
            return
        self.checks.pop(pose, None)
        self.pose = pose
        self.samples.clear()
        self.message = 'Hold still with both borders in view'

    def observe(self, obs):
        road = measure(obs.analysis) if obs and obs.state == 'VALID' and isfinite(obs.received) else None
        self.road = road
        if not road:
            self.samples.clear()
            self.previous = self.proposal = None
            self.shadow = Shadow()
            return
        if self.previous:
            attempt, seq, ts = self.previous
            if (obs.attempt, obs.sequence) == (attempt, seq):
                return
            if attempt != obs.attempt or not 0 < obs.received-ts <= PROFILE.max_age:
                self.samples.clear()
        self.previous = obs.attempt, obs.sequence, obs.received
        self.proposal = self.shadow.update(road, self.reference, obs.received, obs.attempt)
        if not self.pose:
            return
        self.samples.append(road)
        if len(self.samples) < COUNT:
            return
        pose, sample = self.pose, stable_reference(self.samples)
        self.pose = None
        self.samples.clear()
        if not sample:
            self.message = f'Unstable pose. Hold still and repeat {pose}'
        elif pose == 'C':
            self.reference = sample
            self.message = 'Center captured. Move car left, parallel, then press L'
        else:
            check = Shadow().update(sample, self.reference, 0., 1)
            sign = 1 if pose == 'L' else -1
            if (not check or sign*check.lateral_px < .05*self.reference.width
                    or abs(check.heading_px) > .06*self.reference.width
                    or sign*check.correction_pct <= 0):
                self.message = f'{pose} failed. Check position, heading and borders, then repeat {pose}'
                return
            self.checks[pose] = check
            self.message = ('Both directions passed. Press S to save' if len(self.checks) == 2
                            else f'{pose} passed. Check the other side')
