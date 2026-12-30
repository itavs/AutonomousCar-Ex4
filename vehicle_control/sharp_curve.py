"""Recover a turn from separated center dashes and a continuous outside rail."""
from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np

from physical_camera.shadow import Proposal


@dataclass(frozen=True)
class Arc:
    direction: int
    center: float
    far: float
    rail: float
    proposal: Proposal
    inner: float | None

    def supports(self, path, axis, track_limit):
        """Only replace a missing fit or corroborate a displaced fit."""
        if path is None:
            return True
        rail = path.right if self.direction < 0 else path.left
        return (not path.limited and not path.near_only
                and path.corner in (0, self.direction)
                and self.direction*path.proposal.lateral_px > track_limit*axis.width
                and self.direction*path.proposal.correction_pct > 0
                and abs(path.road.near-self.center) < .14*axis.width
                and rail is not None and abs(rail-self.rail) < 5)

    def confirmed_by(self, prior):
        if prior.arc:
            return (prior.arc.direction == self.direction and abs(self.center-prior.arc.center) < 12
                    and abs(self.rail-prior.arc.rail) < 18)
        previous = prior.estimate
        return (self.inner is not None and previous and not prior.problem
                and previous.corner == self.direction and not previous.limited
                and abs(self.center-previous.road.near) < 12
                and abs(2*abs(self.center-self.rail)-previous.road.width) < 20)


def detect_arc(grid, axis):
    # Keep the gaps between strokes. Sparse scan lines can mistake their
    # centers for a solid border when the actual inside edge leaves view.
    gray = cv2.cvtColor(grid[90:], cv2.COLOR_RGB2GRAY)
    contrast = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, np.ones((11, 15), np.uint8))
    mask = ((contrast >= 32) & (gray < 180)).astype(np.uint8)
    _, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    strokes, rails = [], []
    for k, (x, y, w, h, area) in enumerate(stats[1:].tolist(), 1):
        if y <= 55 and y+h >= 66 and area >= 70 and h >= 32:
            rails.append(k)
        elif 3 <= h <= 32 and 2 <= w <= 36 and 10 <= area <= 240 and area >= 1.5*h:
            strokes.append((centers[k, 1], centers[k, 0], y, y+h))
    if not 1 <= len(rails) <= 2 or not 2 <= len(strokes) <= 12:
        return
    strokes.sort()
    detected = []
    for k in rails:
        # Measure the rail directly at the near plane and over the approach.
        ys, xs = np.where(labels == k)
        bottom = min(70, int(ys.max()))
        if ys.min() > 35 or any(np.ptp(xs[ys == y]) > 16 for y in (35, 55, bottom)):
            continue
        high, near, low = [float(np.median(xs[ys == y])) for y in (35, 55, bottom)]
        sign = -1 if high < near else 1
        if sign*(high-near) < 12 or sign*(near-low) < 6:
            continue
        candidates = []
        for cy, cx, top, end in strokes:
            first = max(top, int(ys.min()))
            last = min(end-1, int(ys.max()))
            if first > last:
                continue
            row = xs[ys == min(last, max(first, round(cy)))]
            if row.size and sign*(cx-np.median(row)) > 20:
                candidates.append((cy, cx, top, end))
        for a, b in combinations(candidates, 2):
            if b[0]-a[0] < 10 or b[2]-a[3] < 2 or b[3] <= 40 or a[2] > 47:
                continue
            slope = (b[1]-a[1])/(b[0]-a[0])
            if abs(slope) > 3:
                continue
            center = b[1]+(55-b[0])*slope
            far = b[1]+(25-b[0])*slope
            gap = sign*(center-near)
            if not .36*axis.width <= gap <= 1.45*axis.width:
                continue
            if sign*(far-axis.far) >= axis.width:
                continue
            if sign*(far-high) < 8:
                continue
            # On a displaced straight, the dashed line converges to the
            # vanishing point at the calibrated width ratio.
            lateral = center-axis.near
            heading = far-axis.far-lateral*axis.far_width/axis.width
            if sign*heading < 10 or not 0 < center < 320:
                continue
            # If the near dash is on the far side of the vehicle axis,
            # the inner rail must independently support the turn.
            inner = None
            for other in rails:
                if other == k:
                    continue
                ink = np.flatnonzero(labels[55] == other)
                if np.ptp(ink) <= 24:
                    pos = float(np.median(ink))
                    if (.70*gap < sign*(pos-center) < 1.3*gap
                            and sign*(pos-axis.near)>0):
                        inner = pos
            if inner is None and (b[3] <= 55 or abs(slope)>2 or b[0]-a[0]<12
                                  or sign*(center-axis.near) < .06*axis.width
                                  or sign*(far-axis.far) < .10*axis.width):
                continue
            support = sum(abs(x-center-(y-55)*slope) < 7 for y,x,_,_ in candidates)
            if inner is not None:
                center = (inner+near)/2
                lateral = center-axis.near
                heading = far-axis.far-lateral*axis.far_width/axis.width
                if sign*heading < 10:
                    continue
            proposal = Proposal(float(lateral), float(heading), sign*min(16., 4.+abs(float(heading))*.3))
            arc = Arc(sign, float(center), float(far), near, proposal, inner)
            detected.append((support, b[0]-a[0], arc))
    if detected:
        # A long chord between two non-adjacent dashes can cut across
        # the bend. Prefer assignments corroborated by both rails.
        paired = [item for item in detected if item[2].inner is not None]
        if paired:
            detected = paired
        support, _, result = max(detected, key=lambda item: item[:2])
        if all(s < support or (v.direction == result.direction and abs(v.center-result.center)<14)
               for s, _, v in detected):
            return result
