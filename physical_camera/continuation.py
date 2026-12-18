"""Extra image-plane lookahead for the board observer. No physical units."""
from dataclasses import dataclass
from math import atan, exp, hypot

import cv2
import numpy as np

from .board import BoardAnalysis, BoardAnalyzer


@dataclass
class Trace(BoardAnalysis):
    samples: tuple
    extension: tuple
    direction: str
    heading: float
    curvature: float
    contributions: tuple
    confidence: tuple
    conflict: bool


def extend(image, marks):
    """Follow small foreshortened strokes beyond the last accepted dash."""
    if len(marks) < 2 or marks[-1][1] > 142:
        return ()
    gray = cv2.cvtColor(image[:150], cv2.COLOR_RGB2GRAY)
    ink = (cv2.subtract(cv2.blur(gray, (17, 9)), gray) > 25).astype('uint8')
    ink[:99] = 0
    _, _, stats, centers = cv2.connectedComponentsWithStats(ink)
    candidates = [tuple(map(float, c)) for c, (x,y,w,h,size) in zip(centers[1:], stats[1:])
                  if 3 <= size <= 80 and 3 <= w <= 22 and h <= 7 and y >= 104]
    result = []
    (u,v),(x,y) = marks[-2:]
    angle = atan((x-u)/(v-y))
    for _ in range(2):
        options = []
        for a,b in candidates:
            dx, dy = a-x, y-b
            dist = hypot(dx,dy)
            if not (1 <= dy <= 17 and 6 <= dist <= min(40, 8+1.25*(y-100))):
                continue
            turn = atan(dx/dy)
            change = abs(turn-angle)
            if change < 1.35:
                options.append((dist+10*change, a, b, turn))
        if not options:
            break
        _,x,y,angle = min(options)
        result.append((x,y))
    return tuple(result)


def geometry(a, extra):
    points = a.marks or tuple((x,y) for x,y,_ in a.centers)
    path = points + extra
    near = min(a.centers, key=lambda p: abs(p[1]-145))[:2]
    mid = min(points, key=lambda p: abs(p[1]-130))
    far = path[-1]
    # Use supported chords. Short terminal segments alone amplify pixel jitter.
    anchor = next((p for p in reversed(path) if p[1]-far[1]>=17), path[0])
    start, end = points[0], points[max(1,len(points)//2)]
    heading = atan((end[0]-start[0])/max(8,start[1]-end[1]))
    slope = (far[0]-anchor[0])/max(12,anchor[1]-far[1])
    chord = (far[0]-start[0])/max(15,start[1]-far[1])
    terminal = atan(slope)
    curvature = terminal-heading
    trend = slope if abs(slope)>1.1 and abs(chord)<.6 else .6*chord+.4*slope
    conflict = heading*terminal < 0 and abs(curvature)>.65
    # At an S transition a whole-trace chord can be almost vertical.
    if conflict and len(extra)==2 and abs(chord)<.45 and abs(curvature)>.9:
        trend = slope
    direction = 'S' if abs(trend)<.52 else 'R' if trend>0 else 'L'
    confidence = (a.status=='VALID', len(points)>=3 and start[1]-points[-1][1]>=20,
                  len(path)>=4 and far[1]<=120 and len(extra)!=1)
    return (near,mid,far),direction,heading,curvature,confidence,conflict


class ContinuationAnalyzer:
    def __init__(self, *, kappa=False):
        self.board = BoardAnalyzer(kappa=kappa)
        self.last = None

    def update(self, image, timestamp):
        base = self.board.update(image,timestamp)
        if base.wheel is None:
            # Keep the board's bounded spatial prior, never reuse a lost proposal.
            self.last = None
            if self.board.previous:
                self.board.previous = (*self.board.previous[:2], 0.)
            return base
        extra = extend(image,base.marks)
        samples,direction,heading,curve,confidence,conflict = geometry(base,extra)
        lateral = (samples[0][0]-160)/300
        ahead = .70*heading
        bend = (.56 if confidence[2] else .35)*curve
        if direction=='S' and abs(heading)<.35 and abs(curve)<.5 and not conflict:
            ahead *= .5
            bend *= .5
        value = max(-1.,min(1.,lateral+ahead+bend))
        if self.last and 0 < timestamp-self.last[0] <= .12:
            tau = .04 if self.last[1]*value<0 else .065
            value += exp(-(timestamp-self.last[0])/tau)*(self.last[1]-value)
        certain = all(confidence) and not conflict and (
            direction == 'S' and abs(value)<=.1 or
            direction == 'R' and value>.1 or direction == 'L' and value<-.1)
        self.last = timestamp,value
        result = Trace(**vars(base), samples=samples, extension=extra, direction=direction,
                       heading=heading, curvature=curve, contributions=(lateral,ahead,bend),
                       confidence=confidence+(certain,), conflict=conflict)
        result.wheel = 50+50*value
        result.speed = min(base.speed, 55-25*abs(value), 55 if certain else 20)
        return result
