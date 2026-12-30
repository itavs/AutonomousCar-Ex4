"""White board with continuous black edges and separated center strokes.

All distances are image pixels on the observer's 320 x 180 grid.
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np

from video_overlay.analysis import Analysis, wheel_percent


@dataclass
class BoardAnalysis(Analysis):
    marks: tuple
    edge_rows: dict = field(default_factory=dict, kw_only=True, repr=False)
    strokes: tuple = field(default=(), kw_only=True, repr=False)


ROWS = range(170, 104, -5)


def recover_thin_borders(lines, ink):
    """Follow fragmented paint from a measured, flaring foreground pair.

    A one-pixel diagonal can split into many tiny connected components.
    Require a unique ink run at each scanline and never extrapolate a gap.
    """
    if any(len(lines[y]) != 2 for y in (170, 165, 160)):
        return
    left, right = lines[160]
    if not (left < 160 < right and 175 <= right-left <= 245):
        return
    for side, sign in ((0, 1), (1, -1)):
        x = lines[160][side]
        step = (x-lines[170][side])/2
        if not (3 <= sign*step <= 10 and abs(lines[165][side]+step-x) <= 1.5):
            continue
        path = []
        for y in range(155, 109, -5):
            target = x+step
            lo, hi = int(target)-4, int(target)+6
            if lo < 0 or hi > ink.shape[1]:
                break
            # Include components discarded by the shape classifier, but
            # reject forks and wide patches in the predicted narrow band.
            runs = np.flatnonzero(np.diff(np.pad(ink[y,lo:hi],1)))
            choices = [lo+(a+b-1)/2 for a,b in zip(runs[::2],runs[1::2])
                       if 0 < a < b < hi-lo and b-a <= 5
                       and abs(lo+(a+b-1)/2-target) <= 2]
            if len(choices) != 1:
                break
            # Isolated specks on scanlines are not evidence of a line.
            support = 0
            for offset in range(1,5):
                column = round(choices[0]+(x-choices[0])*offset/5)
                support += bool(ink[y+offset,column-2:column+3].any())
            if support < 3:
                break
            step = .6*step + .4*(choices[0]-x)
            x = choices[0]
            if not 3 <= sign*step <= 10:
                break
            path.append((y,x))
        if len(path) >= 4:
            for y,x in path:
                if all(abs(c-x)>3 for c in lines[y]):
                    lines[y].append(x)
                    lines[y].sort()


def markings(rgb, *, kappa=False, debug=None, strokes=None, distant=None):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    contrast = cv2.subtract(cv2.blur(gray, (21, 15)), gray)
    ink = ((contrast > 32) & (gray < 132)).astype('uint8')
    ink[:99] = 0
    count, labels, stats, centers = cv2.connectedComponentsWithStats(ink)
    if debug is not None:
        debug.update(gray=gray, contrast=contrast, ink=ink, labels=labels,
                     stats=stats, reasons=['background']+['small']*(count-1))
    edges = np.zeros(count, bool)
    dashes = []
    for i in range(1, count):
        x, y, w, h, area = map(int, stats[i])
        # A foreshortened 2x4 dash can lose one corner to compression.
        # Keep it separate so it cannot seed a path or replace a border.
        tiny = (kappa and distant is not None and area == 7 and w == 2
                and h == 4 and 107 <= y <= 113)
        if area < 8 and not tiny:
            continue
        cx, cy = map(float, centers[i])
        # Retain narrow, foreshortened components for the race path fit.
        # These are candidates only; the board detector keeps its original gates.
        if (strokes is not None and 106 <= cy <= 173 and y+h < 180
                and 3 <= w <= 24 and 2 <= h <= 28 and 10 <= area <= 220
                and area >= .16*w*h):
            strokes.append((cx,cy))
        scale = max(.55, (cy-95)/40)
        # A diagonal stroke occupies little of its axis-aligned box.
        # Check thickness normal to the stroke before treating it as an edge.
        diagonal = (kappa and cy >= 112 and 8 <= w <= 32*scale
                    and 3 <= h <= 23*scale and area >= 2*math.hypot(w,h)
                    and area >= 14*scale**2 and area < .6*w*h)
        reason = 'shape'
        if h >= 15 and (h >= 30 or w > 38 or area < .22*w*h) and not diagonal:
            edges[i] = True
            reason = 'edge'
        elif diagonal or (cy >= 108 and h >= 2 and 3*scale <= w <= 25*scale
              and h <= 15*scale and 16*scale**2 <= area <= 144*scale**2
              and area >= .23*w*h):
            patch = gray[y:y+h, x:x+w]
            ink_mean = cv2.mean(patch, (labels[y:y+h,x:x+w] == i).astype('uint8'))[0]
            surround = rgb[y-6:y+h+6, max(0,x-12):x+w+12]
            color = cv2.mean(surround)[:3]
            reason = 'contrast/color'
            if ink_mean < 102 and min(color)-ink_mean > 46 and max(color)-min(color)<34:
                if tiny:
                    distant.append((cx, cy))
                    reason = 'distant candidate'
                else:
                    dashes.append((cx, cy))
                    reason = 'dash'
        if debug is not None:
            debug['reasons'][i] = reason
    lines = {}
    for y in ROWS:
        transitions = np.flatnonzero(np.diff(np.pad(edges[labels[y]].astype(int), 1)))
        lines[y] = [(a+b-1)*.5 for a,b in zip(transitions[::2], transitions[1::2]) if b-a <= 16]
    if kappa:
        recover_thin_borders(lines, ink)
    return dashes, lines


def chain(dashes, prior):
    """Grow separated strokes from the foreground. Penalize sideways jumps."""
    paths = []
    for x,y in sorted(dashes, key=lambda p: -p[1]):
        best = 1+(y-140)/40-abs(x-prior)/125 if y >= 131 else -math.inf
        path = []
        for score, points in paths:
            a,b = points[-1]
            gap = b-y
            if not 3 <= gap <= 42 or abs(x-a) > min(70, 9*gap+3):
                continue
            slope = (x-a)/gap
            change = 0.
            if len(points)>1:
                u,v = points[-2]
                change = abs(math.atan(slope)-math.atan((a-u)/(v-b)))
                if change > .94:
                    continue
            value = score+1-.035*abs(slope)-.55*change
            if value > best:
                best, path = value, points
        if best > -math.inf:
            paths.append((best, path+[(x,y)]))
    return max(paths, default=(0, []), key=lambda p:p[0])[1]


def paired(lines, prior):
    """Fallback for worn or absent dashes. Require a connected flaring pair."""
    points = []
    for y, xs in lines.items():
        width = 45+2.5*(y-100)
        target = points[-1][0] if points else prior
        options = [((a+b)/2, b-a) for a,b in zip(xs,xs[1:])
                   if .58*width < b-a < 1.65*width and a < target < b]
        if not options:
            continue
        x,w = min(options, key=lambda p: abs(p[0]-target)+.25*abs(p[1]-width))
        if points and (abs(x-target)>18 or abs(w-points[-1][2])>32):
            continue
        points.append((x,y,w))
    if (len(points) < 6 or points[0][1] < 140 or points[-1][1] > 130
            or points[0][2] < points[-1][2]*1.15):
        return []
    return [(x,y) for x,y,_ in points]


def straight_pairs(lines, marks, prior):
    """Two distant dashes must not crop away a complete measured straight."""
    if (len(marks)!=2 or marks[0][1]>=137 or abs(marks[0][0]-marks[1][0])>3
            or not all(len(lines.get(y, ()))==2 for y in range(115,161,5))):
        return []
    points = paired(lines, prior)
    if not set(range(115,161,5)).issubset(y for x,y in points):
        return []
    centers = [x for x,y in points]
    if max(centers)-min(centers)>6 or any(abs(x-np.median(centers))>5 for x,y in marks):
        return []
    widths = [lines[y][1]-lines[y][0] for y in range(115,161,5)]
    if not all(5 <= b-a <= 20 for a,b in zip(widths,widths[1:])):
        return []
    return points


def estimate(points, lines):
    ys, xs = zip(*[(y,x) for x,y in reversed(points)])
    centers, bounds = [], []
    for y, columns in lines.items():
        if not ys[0]-7 <= y <= ys[-1]+8:
            continue
        x = float(np.interp(y,ys,xs))
        half = 22+1.25*(y-100)
        left = max((c for c in columns if c < x-.36*half), default=None)
        right = min((c for c in columns if c > x+.36*half), default=None)
        if left is not None and x-left > 1.9*half:
            left = None
        if right is not None and right-x > 1.9*half:
            right = None
        partial = left is None or right is None
        centers.append((x,y,partial))
        bounds.append((left,right,y,left is None,right is None))
    return centers, bounds


class BoardAnalyzer:
    def __init__(self, *, kappa=False):
        self.kappa = kappa
        self.previous = None

    def update(self, image, timestamp, *, debug=None):
        if self.previous and not 0 < timestamp-self.previous[0] <= .2:
            self.previous = None
        prior = self.previous[1] if self.previous else 160
        strokes = []
        distant = []
        dashes, lines = markings(image, kappa=self.kappa, debug=debug,
                                 strokes=strokes if self.kappa else None, distant=distant)
        marks = chain(dashes, prior)
        if len(marks)==2 and distant:
            (u,v),(x,y) = marks
            if v-y>=15 and abs(u-x)<=3 and 115<=y<=128:
                matches = [(a,b) for a,b in distant if 6<=y-b<=16
                           and abs(a-x-(x-u)*(y-b)/(v-y))<=2]
                if len(matches)==1:
                    extended = marks+matches
                    centers, bounds = estimate(extended,lines)
                    pairs = [(l,r) for l,r,row,ml,mr in bounds
                             if not ml and not mr and 115<=row<=145]
                    if len(pairs)>=6 and all(abs(x-(l+r)/2)<.1*(r-l) for l,r in pairs):
                        marks = extended
        rejection = ''
        if len(marks)<2:
            rejection = 'fewer than two linked strokes'
        elif marks[0][1]-marks[-1][1]<10:
            rejection = 'stroke span below 10'
        elif len(marks)==2 and abs(marks[0][0]-prior)>110:
            rejection = 'two strokes too far from prior'
        if rejection:
            marks = []
        points = marks or paired(lines, prior)
        if self.kappa and len(marks)==2:
            rails = straight_pairs(lines, marks, prior)
            if rails:
                # Apply the existing full edges-only validity checks.
                points, marks = rails, []
        substrate = cv2.mean(image[145:,100:220])[:3]
        if debug is not None:
            debug.update(lines=lines, dashes=dashes, marks=marks, prior=prior,
                         rejection=rejection, substrate=substrate, paired=bool(points and not marks))
        if not points or max(substrate)-min(substrate)>38 or min(substrate)<85:
            return Analysis('INVALID','no_supported_path',[],[],None,0.,0,0,len(ROWS))
        centers, bounds = estimate(points, lines)
        paired_rows = sum(not p for _,_,p in centers)
        # Perspective in a tight turn can move a dash well off the
        # scanline midpoint. Retain the trace but reduce confidence.
        agreement = [abs(x-(a+b)/2)/(b-a) for (x,y,p),(a,b,*_) in zip(centers,bounds)
                     if not p and 120 <= y <= 150]
        strong = (paired_rows >= 5 and len(centers) >= 7 and (len(marks)>=3 or not marks)
                  and len(agreement)>=3 and max(agreement)<.14
                  and abs(centers[-1][0]-centers[0][0]) < 105)
        near = min(centers,key=lambda p: abs(p[1]-145))[0]
        far = centers[-1][0]
        middle = centers[len(centers)//2][0]
        bend = abs(far-2*middle+centers[0][0])
        heading = (far-near)/max(15,145-centers[-1][1])
        # Anticipate a reversal of heading in a bend without magnifying jitter.
        approach = (far-middle)/max(10, centers[len(centers)//2][1]-centers[-1][1])
        target = float(np.clip((near-160)/195+.52*heading+.24*approach, -1, 1))
        if self.previous:
            weight = math.exp(-(timestamp-self.previous[0])/.045)
            target += weight*(self.previous[2]-target)
        self.previous = timestamp, near, target
        speed = max(12., 55-30*abs(target)-min(20,bend*.6))
        return BoardAnalysis('VALID' if strong else 'PARTIAL', 'dashes' if marks else 'edges',
                             centers,bounds,wheel_percent(target),speed if strong else min(speed,24.),
                             len(centers),paired_rows,len(ROWS),tuple(marks),
                             edge_rows=lines if self.kappa else {}, strokes=tuple(strokes))
