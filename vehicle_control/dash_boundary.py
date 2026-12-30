"""Observed outer stripe and dash clearance for the memory-only dash policy."""
from dataclasses import dataclass

import cv2
import numpy as np


def right_stripe(gray):
    """Return x at rows 233 and 255 of a 480x270 view, or no unique stripe."""
    patch = gray[226:264]
    ink = cv2.morphologyEx(patch, cv2.MORPH_BLACKHAT, np.ones((11,11), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(
        ((ink >= 32) & (patch < 170)).astype(np.uint8))
    candidates = []
    for k,(x,y,w,h,area) in enumerate(stats[1:].tolist(),1):
        if x+w<180 or y>7 or y+h<=29 or area<40:
            continue
        rows = [np.flatnonzero(labels[j]==k) for j in range(7,30,2)]
        if any(not len(xs) or np.ptp(xs)>17 for xs in rows):
            continue
        centers = np.array([(xs[0]+xs[-1])/2 for xs in rows])
        delta = np.diff(centers)
        if (centers[-1]-centers[0]<10 or delta.min() < -1 or delta.max()>18
                or np.max(abs(np.diff(delta)))>6):
            continue
        candidates.append((float(centers[0]),float(centers[-1])))
    return candidates[0] if len(candidates)==1 else None


@dataclass(frozen=True)
class Clearance:
    dash: float
    rail: float
    close: float
    offset: float


def clearance(rgb, axis, points, sign):
    """Check both planes on the outside of a turn. Never extend an unseen line."""
    if sign not in (-1,1) or len(points)<3:
        return None
    gray = cv2.cvtColor(cv2.resize(rgb,(480,270),interpolation=cv2.INTER_AREA),cv2.COLOR_RGB2GRAY)
    xy = np.asarray(points[:3],float)*.75
    ref = axis.near*1.5
    if sign>0:
        gray = cv2.flip(gray,1)
        xy[:,0] = 479-xy[:,0]
        ref = 479-ref
    x,y = xy.T
    if (not np.isfinite(xy).all() or min(x)<0 or max(x)>=ref
            or not y[0]>=233>=y[-1] or max(np.diff(y))>=-2
            or max(-np.diff(y))>50 or max(np.diff(x))>2 or x[0]-x[-1]<12):
        return None
    pair = right_stripe(gray)
    if pair is None:
        return None
    rail,close = pair
    dash = float(np.interp(233,y[::-1],x[::-1]))
    span = rail-dash
    width = axis.width*1.5
    if (not .4*width < span < 1.45*width or rail-ref < .18*width
            or close-ref < .18*width*1.35 or ref-dash < .22*width):
        return None
    # The dashed stripe bisects the road. Offset is a local image estimate.
    return Clearance(dash,rail,close,sign*(ref-dash)/(2*span))
