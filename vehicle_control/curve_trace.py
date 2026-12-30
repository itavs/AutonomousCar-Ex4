"""Perspective-aware paint association for the 320 x 180 physical camera grid.

Independent implementation of the row association and second-order search
described in mobilcar's ASG4 detector. See docs/RACE.md for differences.
"""
from dataclasses import dataclass
from statistics import median

import numpy as np

from physical_camera.shadow import Proposal, Road
from .board_core import ROWS, stripes


@dataclass(frozen=True)
class Trace:
    road: Road
    proposal: Proposal
    turn: int
    severity: float


def hypotheses(marks, half, axis):
    """Score a stripe as either boundary or a center mark, in half-width units."""
    if not marks or len(marks)>8:
        return []
    tol = .10*half + 1.5
    choices = {}
    for x in marks:
        for center in (x, x-half, x+half):
            if not 0 < center < 320:
                continue
            hits = []
            score = -.6*min(1.5, max(0., abs(center-axis)/half-1))
            for pos, weight in ((center-half,.8), (center,1.), (center+half,.8)):
                point = min(marks, key=lambda m: abs(m-pos))
                error = abs(point-pos)
                hits.append(point if error<=tol else None)
                if error<=tol:
                    score += weight*(1-.5*error/tol)
            score -= .5*sum(tol < abs(m-center) < half-tol for m in marks)
            left, dash, right = hits
            if left is not None and right is not None:
                center = (left+right)/2
            if tuple(hits) not in choices or choices[tuple(hits)][0]<score:
                choices[tuple(hits)] = score, center, left, dash, right
    # A tight corner widens the apparent road. Also score the observed
    # span itself when both rails are visible and perspective is changing.
    for j, left in enumerate(marks):
        for right in marks[j+1:]:
            ratio = (right-left)/(2*half)
            if not .70 <= ratio <= 1.95:
                continue
            mid = (left+right)/2
            inside = [m for m in marks if left+tol<m<right-tol]
            if len(inside)>1:
                continue
            dash = inside[0] if inside else None
            if dash is not None and abs(dash-mid)>.28*(right-left):
                continue
            key = (left,dash,right)
            score = 1.6 + float(dash is not None) - .75*abs(1-ratio)
            if key not in choices or choices[key][0]<score:
                choices[key] = score, mid, *key
    return sorted(choices.values(),key=lambda c:-c[0])[:8]


def follow(rows, axis, scale):
    # A path can skip up to three scan lines. Strong evidence at the bottom
    # must anchor it before any ambiguous upper rows are considered.
    paths = []
    for i, (y, marks) in enumerate(zip(ROWS, rows)):
        half = scale*(axis.width+(y-145)*(axis.width-axis.far_width)/30)/2
        active = []
        for gain,x,l,d,r in hypotheses(marks,half,axis.near):
            best = None
            if i<=4 and l is not None and r is not None and l<axis.near<r:
                best = (gain-.3*i,0.,[(i,x,l,d,r)])
            for score,velocity,path in paths:
                j,prev,*_ = path[-1]
                gap = i-j
                step = (x-prev)/gap
                if abs(step)>min(32,half*.55):
                    continue
                young = .5**(len(path)-1)
                vp = (axis.far-prev)*(axis.width-axis.far_width)*scale/(12*half)
                predicted = prev+gap*(young*vp+(1-young)*velocity)
                sigma = .18*half*(1+.35*(1-young)*abs(velocity)/5)
                penalty = ((x-predicted)/sigma)**2
                if penalty>=3:
                    continue
                value = score+gain-penalty-.3*(gap-1)
                if best is None or value>best[0]:
                    best = value, step if len(path)==1 else (step+velocity)/2, path+[(i,x,l,d,r)]
            if best:
                active.append(best)
        paths = [p for p in paths if i-p[2][-1][0]<4]+active
    if not paths:
        return []
    return max(paths,key=lambda p:p[0])[2]


def _paired(rows, axis):
    """Follow the outside pair from the foreground. Reject jumps to adjacent paint."""
    pairs = []
    for y, marks in zip(ROWS, rows):
        if y > 155 or y < 105:
            continue
        ink = [x for x, strength in marks if strength >= .4]
        if len(ink) < 2 or len(ink) > 5:
            continue
        l, r = ink[0], ink[-1]
        expected = axis.width + (y-145)*(axis.width-axis.far_width)/30
        if not .75*expected <= r-l <= 1.85*expected:
            continue
        if pairs:
            py, pl, pr, _ = pairs[-1]
            gap = py-y
            if gap > 15 or max(abs(pl-l),abs(pr-r)) > 4*gap:
                break
            if not -3 <= ((pr-pl)-(r-l))/gap <= 6:
                break
        elif y < 140:
            return
        dash = [x for x in ink[1:-1] if .22 < (x-l)/(r-l) < .78]
        pairs.append((y,l,r,dash[0] if len(dash)==1 else None))
    if len(pairs)<5 or pairs[-1][0]>130:
        return
    near = [p for p in pairs if p[0]>=130][:5]
    if len(near)<3 or any(not l < axis.near < r for _,l,r,_ in near):
        return
    y,l,r = np.array([p[:3] for p in near]).T
    slopes, origins = np.polyfit(y-145, np.column_stack((l,r)), 1)
    if np.max(abs((y-145)[:,None]*slopes+origins-np.column_stack((l,r))))>5:
        return
    left,right = origins
    mid = float((left+right)/2)
    width = float(right-left)
    lateral = mid-axis.near
    if not .75*axis.width <= width <= 1.45*axis.width:
        return
    # Measure the change from the near tangent, not the absolute image slope.
    # A diagonal straight has almost zero residual on both borders.
    far = pairs[-2:]
    residual = np.array([[a,b]-origins-(h-145)*slopes for h,a,b,_ in far])
    depth = 145-sum(p[0] for p in far)/2
    center = sum(a+b for _,a,b,_ in far)/4
    heading = float((center-mid)*30/depth+lateral*(1-axis.far_width/axis.width))
    dashes = [(h,x) for h,_,_,x in pairs if x is not None]
    if len(dashes)<2 or dashes[0][0]-dashes[-1][0]<10:
        return
    delta = dashes[-1][1]-dashes[0][1]
    sign = 1 if delta>0 else -1
    inner = float(min(sign*residual[:,0 if sign<0 else 1]))
    outer = float(min(sign*residual[:,1 if sign<0 else 0]))
    tip = sign*residual[-1,0 if sign<0 else 1]
    # At the apex the inner edge can already be nearly linear. Require
    # agreement from its tangent, the projected midpoint and the dash.
    tangent = sign*(far[-1][1 if sign<0 else 2] - (left if sign<0 else right))
    entry = (depth>=30 and tip>=10 and inner>=0 and outer>=-5
             and abs(delta)>=4 and sign*heading>=4)
    arc = inner>=5 and outer>=-5 and abs(delta)>=8 and sign*heading>=-4
    apex = len(pairs)>=6 and sign*heading>=18 and abs(delta)>=10 and tangent>=-6 and inner>=-5
    # On exit both the dash and the distant midpoint can still lie on
    # the same side. Ease off as they straighten, without a timed lock.
    exit_turn = (depth>=30 and sign*lateral>=0 and sign*heading>=14
                 and abs(delta)>=9 and abs(inner)<=5 and abs(outer)<=16
                 and sign*(dashes[-1][1]-axis.far)>0)
    bend = entry or arc or apex or exit_turn
    if bend:
        severity = min(1., (max(0.,inner)+abs(delta))/45)
        if not (arc or apex):
            severity = min(.25 if entry else .45, severity)
        correction = sign*(4+12*severity)
    elif (abs(heading)<=6 and abs(delta)<=8 and np.max(abs(residual))<=10
          and abs(lateral)<=.12*axis.width):
        severity = 0.
        # A straight fallback confirms release only. A new lateral maneuver
        # still needs the primary tracker.
        correction = 0.
    else:
        return
    return Trace(Road(mid,axis.far+heading+lateral,width,axis.far_width),
                 Proposal(lateral,heading,correction),sign if bend else 0,severity)


def measure(grid, axis):
    marks = stripes(grid)
    fit = _paired(marks, axis)
    if fit is not None:
        return fit
    return search([[x for x,q in row if q>=.4] for row in marks], axis)


def search(rows, axis):
    """Resolve ambiguous/missing stripes only when the simple pair fit failed."""
    # Estimate scale from the actual foreground before following the bend.
    ratios = []
    for y,row in zip(ROWS[:7],rows):
        if len(row)<2 or not row[0]<axis.near<row[-1]:
            continue
        nominal = axis.width+(y-145)*(axis.width-axis.far_width)/30
        ratio = (row[-1]-row[0])/nominal
        if .75<=ratio<=1.5:
            ratios.append(ratio)
    if len(ratios)<3:
        return
    path = follow(rows,axis,median(ratios))
    near = [(i,l,r) for i,x,l,d,r in path if 2<=i<=7 and l is not None and r is not None]
    near = near[:5]
    if len(near)<3 or near[0][0]>4 or near[-1][0]<4 or any(not l<axis.near<r for i,l,r in near):
        return
    idx,left,right = np.array(near).T
    slope,base = np.polyfit(idx-4,np.column_stack((left,right)),1)
    if np.max(abs((idx-4)[:,None]*slope+base-np.column_stack((left,right))))>6:
        return
    mid = float(base.mean())
    width = float(base[1]-base[0])
    lateral = mid-axis.near
    if not .75*axis.width<=width<=1.45*axis.width:
        return
    # Require actual interior ink plus boundary support at multiple depths.
    supported = [(i,x,l,d,r) for i,x,l,d,r in path if sum(m is not None for m in (l,d,r))>=2]
    dash = [(i,d) for i,_,_,d,_ in supported if d is not None]
    if len(supported)<6 or len(dash)<2 or dash[-1][0]-dash[0][0]<2:
        return
    far = [p for p in supported if p[0]>=8]
    if len(far)<2 or far[-1][0]<9:
        return
    delta = dash[-1][1]-dash[0][1]
    projected = [(x-mid)*6/(i-4) for i,x,*_ in far[-3:]]
    look = median(projected)
    heading = look+lateral*(1-axis.far_width/axis.width)
    sign = 1 if delta>0 else -1
    side = 2 if sign<0 else 4
    deviations = [sign*(p[side]-base[int(sign>0)]-(p[0]-4)*slope[int(sign>0)])
                  for p in far if p[side] is not None]
    arc = len(deviations)>=2 and sorted(deviations)[-2]>=5
    # Do not initiate a new turn on a far line contradicting the near position.
    aligned = sign*lateral >= -.08*axis.width
    tangent = sign*look>=5 and sign*heading>=14 and len(supported)>=7
    if aligned and abs(delta)>=8 and ((arc and sign*heading>=-4) or tangent):
        severity = min(1.,(abs(delta)+max(0.,sign*look))/50)
        correction = sign*(4+12*severity)
    elif abs(heading)<=6 and abs(delta)<=8 and abs(lateral)<=.12*axis.width:
        sign = 0
        severity = correction = 0.
    else:
        return
    return Trace(Road(mid,axis.far+heading+lateral,width,axis.far_width),
                 Proposal(lateral,heading,correction),sign,severity)


def reconfirm(grid, axis, prior):
    """Bridge up to three uncertain far fits using current measured paint only."""
    scale = prior.road.width/axis.width
    samples = []
    for y,row in zip(ROWS,stripes(grid)):
        if y>155 or y<110:
            continue
        xs = [x for x,q in row if q>=.4]
        if len(xs) not in (2,3):
            continue
        l,r = xs[0],xs[-1]
        width = scale*(axis.width+(y-145)*(axis.width-axis.far_width)/30)
        if abs(r-l-width)>.28*width:
            continue
        mid = .5*(l+r)
        if y>=135 and (not l<axis.near<r or abs(mid-prior.road.near)>16):
            return
        samples.append((y,mid,r-l,xs[1] if len(xs)==3 and abs(xs[1]-mid)<.22*width else None))
    near = [s for s in samples if 135<=s[0]<=155]
    far = [s for s in samples if s[0]<=125]
    if len(near)<3 or len(far)<2:
        return
    mid = median(s[1] for s in near)
    width = median(s[2] for s in near)
    aim = median(s[1] for s in far)
    sign = prior.turn
    dash = [s[3] for s in samples if s[3] is not None]
    if (len(dash)<2 or sign*(dash[-1]-dash[0])<4 or sign*(aim-mid)<8
            or abs(mid-prior.road.near)>10 or abs(width-prior.road.width)>18):
        return
    lateral = mid-axis.near
    heading = aim-axis.far-lateral
    return Trace(Road(mid,aim,width,axis.far_width), Proposal(lateral,heading,4.*sign),
                 sign,0.)


class CurveTrace:
    def __init__(self):
        self.last = None
        self.confirmed = None
        self.grace = 0

    def update(self, grid, axis, now):
        previous = self.last
        fit = measure(grid,axis) if grid is not None else None
        if fit is None and grid is not None and previous and self.confirmed and self.grace<3:
            if 0 < now-previous[0] < .1 and now-self.confirmed[0] <= .15:
                fit = reconfirm(grid,axis,self.confirmed[1])
                if fit:
                    self.grace += 1
        else:
            self.grace = 0
        self.last = (now,fit) if fit else None
        if (fit and previous and 0 < now-previous[0] < .1
                and (not fit.turn or fit.turn == previous[1].turn or
                     (fit.turn and not previous[1].turn and
                      fit.turn*previous[1].proposal.heading_px>=0))
                and abs(fit.road.near-previous[1].road.near)<12
                and abs(fit.road.width-previous[1].road.width)<20):
            if not self.grace:
                self.confirmed = (now,fit) if fit.turn else None
            return fit
        self.confirmed = None

