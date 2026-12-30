"""Frame-local board geometry followed by a causal path filter. No actuator API."""
from dataclasses import dataclass
from math import isfinite, exp

import numpy as np

from .straight_vision import AGE_S


@dataclass(frozen=True)
class RoadEstimate:
    left: float
    right: float
    slope: float
    preview: float
    lead_px: float
    corner: int
    limited: bool
    approach: int = 0
    near_only: bool = False
    offset_curve: float = 0.
    measured_chain: bool = False
    crossing_arc: bool = False


def measured_chain(a, sign):
    """Resolve a broken dash chain only inside a verified offset corridor.

    A fast change of slope can split the ordinary chain at the apex.
    Check the raw ink independently against both edges, including the
    horizon row. Discard forks rather than choosing the most useful tip.
    """
    raw = a.edge_rows
    tip = raw.get(115,())
    if len(tip)!=2 or not 0<=tip[0]<tip[1]<320:
        return False
    side = int(sign>0)
    if not (0<sign*(tip[side]-raw[120][side])<=18
            and 0<sign*(tip[1-side]-raw[120][1-side])<=10):
        return False
    points = []
    for x,y in getattr(a,'strokes',()):
        if not (106<=y<=165 and 0<=x<320):
            continue
        row = min(160,max(115,5*round(y/5)))
        l,r = raw[row]
        fraction = (x-l)/(r-l)
        if .18<=fraction<=.82:
            points.append((x,y))
    points.sort(key=lambda p:-p[1])
    if len(points)<4:
        return False
    (x,y),(u,v),(w,z),(b,c) = points[:4]
    if not (y>=140 and 125<=v<y-8 and 115<=z<=v-6 and c<=114
            and 4<=z-c<=14 and abs(x-u)<=12
            and 9<=sign*(w-u)<=30 and 9<=sign*(b-w)<=30
            and abs((w-u)-(b-w))<=10):
        return False
    # Anchor to an accepted near mark. Competing tips invalidate the fit.
    return (any(abs(x-mx)<=2 and abs(y-my)<=2 for mx,my in a.marks)
            and all(sign*(px-b)>5 and py<c-2 for px,py in points[4:]))


def offset_corridor(a, ref, previous, confirmed):
    """Check whether perspective explains a change of dash direction.

    A displaced car sees a straight centre drift toward the vanishing
    point. Compare offsets in local widths and measure the inside edge's
    departure from its OWN foreground tangent, independently of Kappa.
    """
    raw = getattr(a,'edge_rows',{})
    marks = getattr(a,'marks',())
    extra = getattr(a,'extension',())
    if (a.status not in ('VALID','PARTIAL') or len(marks)<2
            or not (a.conflict or a.status=='PARTIAL')
            or not np.isfinite((*marks,*extra)).all()):
        return None
    rows = []
    for y in range(160,119,-5):
        xs = raw.get(y,())
        width = ref.width+(y-145)*(ref.width-ref.far_width)/30
        if (len(xs)!=2 or not 0<=xs[0]<xs[1]<320
                or not .86*width<=xs[1]-xs[0]<=1.45*width):
            return None
        rows.append((y,*xs))
    fit = tangent(rows[:6],continuing=True)
    if fit is None:
        return None
    origins, slopes = fit
    center = float(origins.mean())
    sign = 1 if center>ref.near else -1
    side = int(sign>0)
    if (not slopes[0]<0<slopes[1] or abs(center-previous)>9
            or not 12<=abs(center-ref.near)<=.22*ref.width
            or a.direction not in ('S','L' if sign<0 else 'R')
            or confirmed not in (0,sign)):
        return None
    (x,y),(u,v) = marks[:2]
    if not (180>y>=140 and 120<=v<y-8 and sign*(u-ref.far)>0):
        return None
    for px,py in ((x,y),(u,v)):
        level = min(160,5*round(py/5))
        l,r = raw[level]
        if not abs(px-(l+r)/2)<=.15*(r-l):
            return None
    edges = np.asarray(rows)[:,1:]
    error = edges-origins-np.arange(15,-26,-5)[:,None]*slopes
    inner = sign*error[-3:,side]
    outer = sign*error[-3:,1-side]
    parallel_turn = (0<outer[0]<outer[1]<outer[2] and np.all(outer<=inner+1)
                     and np.max(abs(outer-inner))<=4)
    if (np.max(abs(error[:6]))>2 or (np.max(abs(outer))>4 and not parallel_turn)
            or np.max(abs(np.diff(edges,axis=0)))>15):
        return None
    far = edges[-1]
    axis = ref.near+(ref.far-ref.near)*25/30
    if sign*(far.mean()-axis)/(far[1]-far[0]) < abs(center-ref.near)/ref.width-.015:
        return None
    # Require a unique continuation into the horizon. Never cross a
    # competing edge or use an extrapolated sample for this decision.
    tip = [p for p in raw.get(115,()) if 0<=p<320 and abs(p-far[side])<=18]
    if len(tip)!=1:
        return None
    residual = sign*(tip[0]-origins[side]+30*slopes[side])
    if (min(inner)<-2 or min(np.diff(inner)) < -2 or residual<inner[-1]-2):
        return None
    left,right = map(float,origins)
    slope = float(slopes.mean())
    if (a.status=='VALID' and a.direction=='S' and not confirmed and len(marks)>=3
            and len(extra)==1 and sign*(extra[0][0]-u)>0
            and abs(residual)<=8 and max(abs(inner))<=3):
        # One distant conflicting stroke cannot cancel the measured straight.
        return RoadEstimate(left,right,slope,0.,0.,0,False)
    if confirmed!=sign or residual<7 or sign*(a.samples[-1][0]-axis)<12:
        return None
    if a.status=='VALID':
        if (len(marks)<3 or not extra or sign*(a.samples[-1][0]-u)<18
                or (len(extra)<2 and (sign*(marks[-1][0]-u)<3
                    or any(sign*(q[0]-p[0]) < -2 or q[1]>=p[1]
                           for p,q in zip(marks[2:],marks[3:]))))
                or any(sign*(q[0]-p[0])<4 or q[1]>=p[1]
                       for p,q in zip((marks[-1],*extra),extra))):
            return None
    elif inner[-1]<12 or inner[-2]<5:
        return None
    recovered = a.status=='PARTIAL' and measured_chain(a,sign)
    return RoadEstimate(left,right,slope,sign*residual,sign*min(27.,residual),
                        sign,False,offset_curve=float(residual),measured_chain=recovered)


def dash_preview(a, sign, ref):
    """Signed offset in local road widths at a measured lookahead dash.

    Use the closest observation to row 120, never the extrapolated tip.
    Require a consistent chain spanning near and far road sections.
    """
    marks = getattr(a, 'marks', ())
    if (len(marks)<3 or a.status!='VALID' or a.conflict
            or a.direction!=('L' if sign<0 else 'R')):
        return 0.
    (x,y),(u,v),(w,z) = marks[:3]
    if not (180>y>=140 and y>v>z and y-z>=26 and sign*(u-x)>=6
            and sign*(w-u)>=6 and 36<=sign*(w-x)<=75):
        return 0.
    px,py = min(((u,v),(w,z)), key=lambda p: abs(p[1]-120))
    if not 115<=py<=130:
        return 0.
    depth = (145-py)/30
    width = ref.width + depth*(ref.far_width-ref.width)
    axis = ref.near + depth*(ref.far-ref.near)
    offset = sign*(px-axis)/width
    return float(offset) if 0<offset<=.5 else 0.


def bend_severity(a, sign):
    """Normalised excess inner-edge deflection on the 320 x 180 grid.

    Compare each border with its own near tangent. Common lateral motion
    and perspective taper cancel. Only use connected, paired observations.
    """
    raw = getattr(a, 'edge_rows', {})
    if sign not in (-1,1) or a.conflict or a.status != 'VALID':
        return 0.
    rows = []
    for y in range(160,114,-5):
        xs = raw.get(y, ())
        if len(xs)!=2 or not all(map(isfinite,xs)) or not 0 <= xs[0]<xs[1]<320:
            break
        if rows and max(abs(x-prev) for x,prev in zip(xs,rows[-1]))>20:
            break
        rows.append(xs)
    if len(rows)<8:
        return 0.
    side = int(sign>0)
    # Compare deflections at a common 20-pixel depth using a quadratic
    # approximation. Two depths must agree, so one stray edge cannot steer.
    scores = []
    for i in range(6,len(rows)):
        depth = (i-4)/4
        inner,outer = [sign*(rows[i][k]-rows[4][k]-depth*(rows[4][k]-rows[0][k]))
                       for k in (side,1-side)]
        scores.append((inner-abs(outer))/depth**2 if inner>2*abs(outer) else 0.)
    # 8 and 22 pixels are project tuning points, not measured wheel angles.
    return float(min(1.,max(0.,(sorted(scores)[-2]-8)/14)))


def approach_direction(a, pairs, origins, slopes):
    """Confirm an approaching bend before the near tangent itself rotates."""
    by_row = {y:(l,r) for y,l,r in pairs}
    if not all(y in by_row for y in range(120,151,5)):
        return 0
    marks = list(getattr(a, 'marks', ())) + list(getattr(a, 'extension', ()))
    center, slope = float(origins.mean()), float(slopes.mean())
    if not marks:
        # Only use isolated strokes inside the projected approach corridor.
        marks = sorted(((x,y) for x,y in getattr(a,'strokes',())
                        if abs(x-center-slope*(y-145)) < 38), key=lambda p:-p[1])
    if len(marks)<3 or marks[0][1]<135 or marks[-1][1]>116:
        return 0
    x0,y0 = marks[0]
    if abs(x0-center-slope*(y0-145))>18:
        return 0
    # Measure curvature relative to the first two dashes, independent of yaw.
    x1,y1 = marks[1]
    if y0-y1<8:
        return 0
    x,y = marks[-1]
    departure = x-x0-(x1-x0)*(y0-y)/(y0-y1)
    sign = 1 if departure>0 else -1
    if (abs(departure)<5 or sign*(x-x0)<4 or sign*(x-marks[-2][0])<3
            or any(v-u<2 or sign*(b-a0)<-2 for (a0,v),(b,u) in zip(marks,marks[1:]))):
        return 0
    # A curling edge must connect back to the measured inner border.
    # Reject a detached parallel stripe or a single endpoint at the horizon.
    side = int(sign>0)
    raw = getattr(a,'edge_rows',{})
    paths = [(by_row[135][side], -5*sign*slopes[side], 0)]
    for row in (130,125,120,115,110,105):
        next_paths = []
        for prev, step, support in paths:
            for v in raw.get(row,()):
                delta = sign*(v-prev)
                if abs(delta)>16 or abs(delta-step)>12 or delta < step-3:
                    continue
                residual = sign*(v-origins[side]-slopes[side]*(row-145))
                count = support + int(residual>=3)
                if row<=110 and count>=2 and residual>=12 and delta>=0:
                    return sign
                if row==115 and count>=3 and residual>=22 and delta>=6 and abs(departure)>=10:
                    return sign
                next_paths.append((v,delta,count))
        paths = next_paths[:12]
    return 0


def tangent(rows, *, continuing=False):
    # Local coordinates keep the axis intercept independent of lookahead.
    if (len(rows) < 4 or rows[0][0] < 135 or rows[-1][0] > (140 if continuing else 130)
            or rows[0][0]-rows[-1][0] < 15):
        return None
    points = np.asarray(rows)
    dy = points[:, 0] - 145
    edges = points[:, 1:]
    centered = dy-dy.mean()
    slopes = centered @ edges / (centered @ centered)
    origins = edges.mean(axis=0)-slopes*dy.mean()
    if np.max(abs(dy[:,None]*slopes+origins-edges)) > 6:
        return None
    return origins, slopes


def reconnect_near(a, pairs, ref):
    """Recover measured edges below the nearest dash when its chain shortens."""
    if (a.status != 'VALID' or a.conflict or len(getattr(a,'marks',())) < 3
            or len(pairs) < 3 or pairs[0][0] >= 150):
        return pairs
    y, left, right = pairs[0]
    if y < 135 or [p[0] for p in pairs[1:3]] != [y-5, y-10]:
        return pairs
    if any(row > y for _,_,row,_,_ in a.boundaries):
        return pairs  # Never override an explicitly partial measurement.
    raw = getattr(a,'edge_rows',{})
    extended = []
    dl, dr = left-pairs[1][1], right-pairs[1][2]
    for row in range(y+5,161,5):
        xs = raw.get(row,())
        if len(xs) < 2 or not all(map(isfinite,xs)):
            return pairs
        # A parallel stripe outside the corridor is not a branch if only
        # the inner pair continues both measured slopes without a jump.
        center = (left+right)/2
        lo = [x for x in xs if x < center]
        hi = [x for x in xs if x > center]
        if not lo or not hi or len(lo)+len(hi)!=len(xs):
            return pairs
        l,r = float(max(lo)),float(min(hi))
        if (sum(abs(x-left-dl)<=3 for x in lo)!=1
                or sum(abs(x-right-dr)<=3 for x in hi)!=1):
            return pairs
        width = ref.width+(row-145)*(ref.width-ref.far_width)/30
        if (not .72*width <= r-l <= 1.38*width or not l < left < right < r
                or abs(l-left-dl)>3 or abs(r-right-dr)>3):
            return pairs
        extended.append((row,l,r))
        dl,dr = l-left,r-right
        left,right = l,r
    return extended[::-1]+pairs


def continuing_edge(a, sign, origins, slopes, last_y):
    """Trace the inner edge beyond the last reliable horizontal width measurement."""
    if (a.conflict or a.direction != ('L' if sign < 0 else 'R')
            or len(getattr(a,'marks',())) < 3 or len(a.samples)<3):
        return False
    near, middle, far = a.samples[0], a.samples[1], a.samples[-1]
    if not (near[1] > middle[1] > far[1] and abs(near[0]-origins.mean()) < 18
            and sign*(middle[0]-near[0]) >= 5 and sign*(far[0]-middle[0]) >= 10):
        return False
    side = int(sign>0)
    last = origins[side]+(last_y-145)*slopes[side]
    for y in range(last_y-5,110,-5):
        candidates = [x for x in getattr(a,'edge_rows',{}).get(y,()) if abs(x-last)<=24]
        if len(candidates)!=1 or sign*(candidates[0]-last)<2:
            return False
        last = candidates[0]
    return sign*(last-origins[side]) >= 20


def edge_of_view(a, sign, ref, previous):
    """Verify a confirmed bend whose inner edge curls out of the image.

    Move the eight paired scanlines one step closer to the camera. Require
    the inner edge to turn back toward the image edge on the current frame.
    No missing rows are synthesized from the previous pose.
    """
    raw = a.edge_rows
    # Follow the visible span. If the inner edge reaches the margin
    # earlier, require an extra measured pair at the foot of the image.
    side = int(sign>0)
    tip = 125
    at130 = raw.get(130,())
    if len(at130)==2 and abs(at130[side]-319*side)<=24:
        if not any(abs(x-at130[side])<=24 for x in raw.get(125,())):
            tip = 130
    rows = []
    for y in range(tip+40,tip,-5):
        xs = raw.get(y,())
        if len(xs)!=2 or not all(map(isfinite,xs)) or not 0 <= xs[0]<xs[1]<320:
            return None
        rows.append((y,*xs))
    fit = tangent(rows, continuing=True)
    if fit is None:
        return None
    origins, slopes = fit
    left,right = map(float,raw[145])
    center = (left+right)/2
    near,far = a.samples[0],a.samples[-1]
    if (abs(center-previous)>9 or abs(near[0]-center)>.14*ref.width
            or sign*(far[0]-near[0])<40 or len(a.marks)<3):
        return None
    # Horizontal width grows on a diagonal. Convert its slope to road
    # coordinates using the same linear perspective scale as the axis.
    slope = float(slopes.mean())
    depth = (ref.width-ref.far_width)/30
    normal = np.hypot(1., slope-depth*(center-ref.near)/ref.width)
    if not .76*ref.width <= (right-left)/normal <= 1.28*ref.width:
        return None
    if any(abs(row[2-side]-origins[1-side]-slopes[1-side]*(row[0]-145))>2
           for row in rows):
        return None
    inner = [sign*row[1+side] for row in rows]
    steps = np.diff(inner)
    if (steps[0]>=0 or steps[-1]<1 or min(steps)<-8 or max(steps)>8
            or min(np.diff(steps)) < -1.5 or steps[-1]-steps[0]<4):
        return None
    if not all(isfinite(x) and 0<=x<320 for y in (tip,tip-5) for x in raw.get(y,())):
        return None
    tail = [x for x in raw.get(tip,()) if abs(sign*x-inner[-1])<=24]
    if len(tail)!=1 or not 3<=sign*tail[0]-inner[-1]<=12:
        return None
    horizon = [x for x in raw.get(tip-5,()) if abs(x-tail[0])<=24]
    if len(horizon)>1 or (horizon and sign*(horizon[0]-tail[0])<2):
        return None
    # Test the last connected observation, not an arbitrary row. A border
    # that reaches the margin one scanline later is still measured.
    endpoint = horizon[0] if horizon else tail[0]
    if (endpoint if sign<0 else 319-endpoint)>24:
        return None
    return left,right,slope,float(far[0]-near[0])


def wrapping_corridor(a, sign, ref, previous):
    """Continue a confirmed turn as its inside border leaves the image.

    Use three actual dashes instead of the extrapolated horizon sample.
    Require both foreground edges and trace the inside edge to the margin.
    """
    marks = getattr(a, 'marks', ())[:3]
    if (sign not in (-1,1) or a.conflict or a.status not in ('VALID','PARTIAL')
            or a.direction != ('L' if sign<0 else 'R') or len(marks)!=3
            or not np.isfinite(marks).all()):
        return None
    (x,y),(u,v),(w,z) = marks
    if not (180>y>v>z>=115 and y>=140 and z<=135 and y-z>=28
            and sign*(u-x)>=6 and sign*(w-u)>=6 and sign*(w-x)>=38):
        return None
    raw = getattr(a,'edge_rows',{})
    rows = []
    for depth in range(160,135,-5):
        xs = raw.get(depth,())
        if len(xs)!=2 or not 0<=xs[0]<xs[1]<320:
            return None
        rows.append((depth,*xs))
    fit = tangent(rows, continuing=True)
    if fit is None:
        return None
    origins, slopes = fit
    side = int(sign>0)
    outer = 1-side
    left,right = map(float,raw[145])
    center = (left+right)/2
    slope = float(slopes.mean())
    taper = (ref.width-ref.far_width)/30
    normal = np.hypot(1.,slope-taper*(center-ref.near)/ref.width)
    # The projected sample can drift toward the inside edge. Check the
    # measured first dash against the two borders at its own scanline.
    level = 5*round(min(160,y)/5)
    lo,hi = raw[level]
    if (abs(center-previous)>9 or abs(x-(lo+hi)/2)>.14*ref.width
            or not .76*ref.width <= (right-left)/normal <= 1.28*ref.width
            or abs(slopes[side])>.55 or -sign*slopes[outer]<1
            or any(abs(row[1+outer]-origins[outer]-slopes[outer]*(row[0]-145))>2
                   for row in rows)):
        return None
    edge = raw[145][side]
    for depth in range(140,119,-5):
        candidates = [p for p in raw.get(depth,()) if 0<=p<320 and abs(p-edge)<=20]
        if not candidates and depth==120 and abs(edge-319*side)<=10:
            break
        if len(candidates)!=1 or sign*(candidates[0]-edge)<0:
            return None
        edge = candidates[0]
    if abs(edge-319*side)>25 or sign*(edge-raw[145][side])<20:
        return None
    # Check dash alignment at its own depth against the measured inner edge.
    for px,py in marks[:2]:
        level = 5*round(min(160,py)/5)
        xs = raw.get(level,())
        if not len(xs) or not .32 <= sign*(xs[0 if sign<0 else -1]-px)/(ref.width+taper*(level-145)) <= .72:
            return None
    return left,right,slope,float(w-x)


def faded_outer_edge(a, sign, ref, previous, rgb, *, displaced=False):
    """Verify a blurred outside stripe against the board-to-floor transition.

    Left turns on the white physical board only. Never fill missing rows
    from history. Every row needs both an ink edge and a current transition.
    """
    marks = getattr(a, 'marks', ())
    if (sign != -1 or a.conflict or a.direction != 'L' or len(marks) < (2 if displaced else 3)
            or rgb.shape != (180, 320, 3) or rgb.dtype != np.uint8):
        return None
    x,y = marks[0]
    w,z = marks[min(len(marks),3)-1]
    # With four marks the closest can be below the fit. Check the
    # fourth mark as well and compare at the actual reference depth.
    extended = (displaced and len(marks)>=4 and 165<y<=175
                and 105<=marks[3][1]<z and 8<=w-marks[3][0]<=35
                and marks[3][0]<ref.far-15)
    if not ((140 <= y <= 165 or extended) and 105 <= z < y and y-z >= 24):
        return None
    if displaced:
        # The far dash can still be near the optical axis on an inside line.
        if (previous-ref.near < (.09 if extended else .12)*ref.width or not 35 <= x-w <= 65
                or w >= ref.far or a.status!='PARTIAL'):
            return None
    if len(marks)>=3:
        u,v = marks[1]
        if not (z<v<y and 10<=x-u<=40 and 8<=u-w<=35 and (displaced or w<ref.far-15)):
            return None
        if extended:
            if v>145:
                return None
            x = u+(x-u)*(145-v)/(y-v)
    rows = []
    floor = []
    for depth in range(155, 129, -5):
        xs = a.edge_rows.get(depth, ())
        if len(xs) not in (1,2) or not 0 <= xs[0] < ref.near:
            return None
        # Locate a unique brightness drop backed by a warmer floor.
        line = rgb[depth].astype(float)
        light = line.mean(axis=1)
        warm = line[:,0]-line[:,2]
        candidates = np.arange(180,304 if displaced else 303)
        before, after = candidates-7, candidates+16
        rim = np.maximum.reduce([light[candidates+k] for k in range(2,6)])
        # At the image margin absolute floor colour varies. Require a
        # deeper ink trough, a brighter rim and a warm transition on
        # every row, then verify the floor colour across the six rows.
        mask = ((light[before] > 125) & (light[before]-light[after] > 32)
                & (warm[after] >= (0 if displaced else 9)) & (warm[after]-warm[before] >= 12)
                & (light[before]-light[candidates] >= (35 if displaced else 25))
                & (rim-light[candidates] >= (23 if displaced else 12)))
        if displaced:
            mask &= rim>125
        hits = candidates[mask]
        if not len(hits) or hits[-1]-hits[0] > 5:
            return None
        edge = float(np.median(hits))
        floor.append(np.median(warm[hits+16]))
        if len(xs)==2 and abs(xs[1]-edge)>4:
            return None
        rows.append((depth, xs[0], xs[1] if len(xs)==2 else edge))
    if displaced and (np.median(floor)<9 or
                      (len(marks)==2 and sum(len(a.edge_rows[d])==2 for d,_,_ in rows)<4)):
        return None
    fit = tangent(rows)
    if fit is None:
        return None
    origins, slopes = fit
    left,right = map(float,origins)
    center = (left+right)/2
    if displaced and (right<265 or center-ref.near<(.10 if extended else .12)*ref.width):
        return None
    if (abs(center-previous)>9 or abs(x-center)> .09*ref.width
            or not .9*ref.width <= right-left <= 1.2*ref.width
            or not 1 <= slopes[1] <= 2 or slopes.mean()<.3
            or any(abs(r-right-slopes[1]*(d-145))>2 for d,_,r in rows)):
        return None
    return RoadEstimate(left,right,float(slopes.mean()),float(w-x),-10.5,-1,False)


def crossing_arc(a, sign, ref, previous):
    """Confirm an existing bend across the camera axis using current paint."""
    marks = getattr(a, 'marks', ())
    if (sign not in (-1, 1) or a.conflict or len(marks) < 2
            or a.direction != ('L' if sign < 0 else 'R')):
        return None
    (x, y), (u, v) = marks[:2]
    if not (0 <= x < 320 and 0 <= u < 320 and 145 <= y < 180
            and 115 <= v < y and 12 <= y-v <= 40 and 18 <= sign*(u-x) <= 55
            and any(105 <= my <= 135 and sign*(mx-ref.far) >= 15
                    for mx, my in marks)):
        return None
    raw = getattr(a, 'edge_rows', {})
    rows = []
    for depth in range(155, 129, -5):
        xs = raw.get(depth, ())
        if len(xs) != 2 or not 0 <= xs[0] < xs[1] < 320:
            return None
        rows.append((depth, *xs))
    fit = tangent(rows, continuing=True)
    if fit is None:
        return None
    origins, slopes = fit
    left, right = map(float, raw[145])
    center = (left+right)/2
    slope = float(slopes.mean())
    lo, hi = raw[min(155, 5*round(y/5))]
    if not .32 <= (x-lo)/(hi-lo) <= .68:
        return None
    # Check width perpendicular to the perspective-adjusted tangent,
    # as in wrapping_corridor. Horizontal spans grow in a tight bend.
    taper = (ref.width-ref.far_width)/30
    normal = np.hypot(1., slope-taper*(center-ref.near)/ref.width)
    if (not 0 < -sign*(center-ref.near) <= .16*ref.width
            or abs(center-previous) > 9 or -sign*slope < .5
            or not .76*ref.width <= (right-left)/normal <= 1.28*ref.width
            or abs(a.samples[0][0]-center) > .14*ref.width):
        return None
    inner = int(sign > 0)
    outer = 1-inner
    if (-sign*slopes[outer] < 1 or
            any(abs(row[1+outer]-origins[outer]-slopes[outer]*(row[0]-145)) > 2
                for row in rows)):
        return None
    # The outer edge can leave the trace at the horizon. Follow only a
    # unique inner edge there and require it to curl in the same direction.
    edge = raw[130][inner]
    for depth in (125, 120):
        xs = raw.get(depth, ())
        if len(xs) not in (1, 2) or any(not 0 <= p < 320 for p in xs):
            return None
        if len(xs) == 2 and xs[1]-xs[0] < .75*ref.width:
            return None
        tip = xs[inner] if len(xs) == 2 else xs[0]
        if not 2 <= sign*(tip-edge) <= 20:
            return None
        edge = tip
    if sign*(edge-raw[145][inner]) < 12:
        # At entry the inner stripe may still be almost straight at 120.
        # Verify the turn one row farther out with both edges and a dash.
        pair = raw.get(115, ())
        if (len(pair)!=2 or not 0 <= pair[0] < pair[1] < 320
                or not 2 <= sign*(pair[inner]-edge) <= 20
                or sign*(pair[inner]-raw[145][inner]) < 12
                or abs(pair[outer]-(origins[outer]-30*slopes[outer])) > 3
                or not any(abs(my-115)<=3 and abs(mx-sum(pair)/2)<.12*ref.width
                           for mx,my in marks)):
            return None
    return RoadEstimate(left, right, slope, float(u-x), sign*10.5, sign, False,
                        crossing_arc=True)


def curved_corridor(a, sign, ref, previous, *, require_dashes=False):
    """Reacquire a foreshortened bend only from a full current two-edge trace.

    The dash chain may end above the car or the inner border may leave the
    image at the horizon. Measure the foreground independently of both cuts.
    """
    if (not sign or a.conflict or a.direction != ('L' if sign < 0 else 'R')
            or len(getattr(a,'marks',())) < 2 or len(a.samples)<3):
        return None
    near, mid, far = a.samples[0], a.samples[1], a.samples[-1]
    if not (near[1] > mid[1] > far[1] and near[1]>=140 and far[1]<=116
            and sign*(mid[0]-near[0])>=(0 if require_dashes else 12)
            and sign*(far[0]-mid[0])>=16):
        return None
    raw = getattr(a,'edge_rows',{})
    if raw and not require_dashes:
        clipped = edge_of_view(a,sign,ref,previous)
        if clipped is not None:
            return clipped
    rows = []
    for y in range(160,120,-5):
        xs = raw.get(y,())
        if len(xs)!=2 or not all(map(isfinite,xs)) or not xs[0]<xs[1]:
            return None
        rows.append((y,*xs))
    fit = tangent(rows[:6],continuing=True)
    if fit is None:
        return None
    origins, slopes = fit
    # Use the measured width on the reference row. On a curved boundary
    # a least-squares intercept is biased towards the outside of the bend.
    left,right = map(float,raw[145])
    center = (left+right)/2
    if (abs(center-previous)>9 or not ref.width <= right-left <= 1.28*ref.width
            or abs(near[0]-center)>.14*ref.width or -sign*slopes.mean()<.4):
        return None
    side = int(sign>0)
    # On a tight bend the outer edge curves too. Check the measured
    # dashed centre against BOTH borders through the visible arc instead
    # of requiring one border to remain linear beyond the near field.
    if len(a.marks)>=4 and a.marks[0][1]>=145 and a.marks[3][1]<=125:
        xy = np.asarray(a.marks[:4],dtype=float)
        movement = np.diff(xy,axis=0)
        if (np.all((movement[:,1]<=-3) & (movement[:,1]>=-40))
                and np.all((movement[:,0]*sign>=8) & (movement[:,0]*sign<=42))
                and 105<=xy[-1,1] and xy[0,1]<180):
            measured = np.array(rows)
            y,l,r = measured.T
            middle = np.interp(y[3:],xy[::-1,1],xy[::-1,0])
            outside = sign*np.diff(measured[:,2-side])
            inside = sign*np.diff(measured[:,1+side])
            if (np.all((outside>=3) & (outside<=18))
                    and np.all((inside>=-5) & (inside<=14))
                    and inside[-1]>=4 and np.all(inside[-3:]>0)
                    and np.all((l>=0) & (r<320) & (r-l>=.75*ref.width))
                    and np.all(abs(middle-(l[3:]+r[3:])/2)<.09*(r[3:]-l[3:]))
                    and sign*(middle[-1]-middle[0])>=18):
                return left,right,float(slopes.mean()),float(middle[-1]-middle[0])
    if require_dashes:
        return None
    for y,l,r in rows:
        outside = (l,r)[1-side]
        if abs(outside-origins[1-side]-slopes[1-side]*(y-145))>4:
            return None
    inner = [row[1+side] for row in rows[4:]]
    tail = [x for x in raw.get(120,()) if abs(x-inner[-1])<=24]
    if len(tail)!=1 or not isfinite(tail[0]):
        return None
    inner.extend(tail)
    if (not all(2<=sign*(b-a0)<=24 for a0,b in zip(inner,inner[1:]))
            or sign*(inner[-1]-origins[side])<20):
        return None
    return left,right,float(slopes.mean()),float(far[0]-near[0])


def quadratic(points):
    """Fit displacement from the approach tangent with a continuous join.

    Try different depths for the start of curvature. Return displacement
    at the last observed depth only. Never extrapolate beyond the image.
    """
    if len(points) < 2:
        return 0.
    best, result = float('inf'), 0.
    for join in (145, 140, 135, 130, 125, 120, 115):
        basis = [max(0., (join-y)/15)**2 for y,_ in points]
        scale = sum(x*x for x in basis)
        if not scale:
            continue
        coeff = sum(x*d for x,(_,d) in zip(basis,points))/scale
        residual = [abs(x*coeff-d) for x,(_,d) in zip(basis,points)]
        cost = sum(r*r for r in residual)
        if cost < best and max(residual) <= 6:
            best, result = cost, coeff*basis[-1]
    return result


def stroke_curve(a, origins, slopes):
    """Separate a displaced dash chain from its change of heading."""
    marks = list(getattr(a,'marks',())) + list(getattr(a,'extension',()))
    if not marks:
        # Thin diagonal strokes can miss the board component shape test.
        # They may corroborate a border, never establish a road by themselves.
        marks = []
        for x,y in sorted(getattr(a,'strokes',()), key=lambda p:-p[1]):
            left,right = origins + slopes*(y-145)
            if left+4 < x < right-4 and (not marks or marks[-1][1]-y >= 4):
                marks.append((x,y))
    if len(marks) < 3 or marks[0][1]-marks[-1][1] < 20:
        return 0., False
    x0,y0 = marks[0]
    slope = float(slopes.mean())
    points = [(y,x-x0-slope*(y-y0)) for x,y in marks]
    curve = quadratic(points)
    # Two distinct displacements must corroborate the terminal direction.
    sign = 1 if curve > 0 else -1
    coherent = (abs(curve) >= 8 and abs(x0-origins.mean()-slope*(y0-145)) <= 18
                and abs(marks[1][0]-x0) <= 2
                and sign*(marks[-1][0]-marks[-2][0]) >= 5
                and sign*(marks[-2][0]-x0) >= 5
                and all(sign*(x-x0) >= -1 for x,_ in marks))
    return curve, coherent


def follow_fork(a, pairs, origins, slopes):
    """Resolve a disappearing edge by fitting connected alternatives backwards.

    A single endpoint cannot choose a branch. Require a curved boundary,
    the opposite tangent and an independent chain of interior strokes.
    """
    raw = getattr(a,'edge_rows',{})
    strokes = getattr(a,'strokes',())
    if len(strokes)<3 or not raw:
        return 0,0.
    for side,sign in enumerate((-1,1)):
        for y,l,r in pairs:
            if y>125:
                continue
            expected = origins+slopes*(y-145)
            residual = (l,r)-expected
            if sign*residual[side]<12 or abs(residual[1-side])>4:
                continue
            # Walk towards the vehicle from the far observation. Require
            # smooth contact with the near border instead of a lateral jump.
            paths = [(0., [(y,(l,r)[side])])]
            for row in range(y+5,146,5):
                options = []
                for cost,path in paths:
                    x = path[-1][1]
                    step = x-path[-2][1] if len(path)>1 else 0.
                    for v in raw.get(row,()):
                        if abs(v-x)<=12:
                            options.append((cost+abs(v-x-step),path+[(row,v)]))
                paths = sorted(options)[:6]
                if not paths:
                    break
            if not paths:
                continue
            _,path = min(paths,key=lambda item:item[0]+abs(item[1][-1][1]-origins[side]))
            if abs(path[-1][1]-origins[side])>10:
                continue
            points = [(row,v-origins[side]-slopes[side]*(row-145))
                      for row,v in reversed(path)]
            curve = quadratic(points)
            if sign*curve<12:
                continue
            # Restrict thin components to the projected interior of the bend.
            inside = []
            for x,row in sorted(strokes,key=lambda p:-p[1]):
                offset = sign*(x-origins.mean()-slopes.mean()*(row-145))
                if 108<=row<=170 and -5<=offset<=min(60,24+2*max(0,145-row)):
                    inside.append((offset,row))
            # The bottom stroke can still lie on the straight. Test the
            # last three strokes for a sustained turn beyond the join.
            inside = inside[-3:]
            if (len(inside)>=3 and inside[0][0]<=20 and inside[0][1]>=125
                    and inside[-1][1]<=120 and inside[-1][0]-inside[0][0]>=16
                    and all(u-v>=4 and b-a>=2 for (a,u),(b,v) in zip(inside,inside[1:]))):
                return sign,curve
    return 0,0.


def border_curve(a, pairs, origins, slopes):
    """Follow each boundary outwards from the same near corridor."""
    by_y = {y:(l,r) for y,l,r in pairs}
    raw = getattr(a,'edge_rows',{})
    evidence = []
    for side,sign in enumerate((-1,1)):
        points = []
        for y in range(130,109,-5):
            expected = origins[side]+slopes[side]*(y-145)
            if y in by_y:
                x = by_y[y][side]
            else:
                # Missing or excessively wide pairs cannot anchor the vehicle.
                # Follow an unambiguous continuation only for bend evidence.
                if not points:
                    break
                predicted = expected + points[-1][1]
                choices = [x for x in raw.get(y,()) if abs(x-predicted) <= 24]
                if len(choices) != 1:
                    break
                x = choices[0]
            points.append((y,float(x-expected)))
        curve = quadratic(points)
        if sign*curve >= 6:
            support = sum(sign*d >= 2 for _,d in points)
            if support == 1 and abs(curve)>12:
                # A jump to a parallel line needs a connected alternative,
                # even if one quadratic basis interpolates it exactly.
                continue
            evidence.append((sign,curve,support))
    return evidence


class NearSupport:
    """Shared centered-only permission for a brief loss of distant paint."""
    def __init__(self, axis):
        self.axis = axis
        self.last = self.strong = None

    def _near_only(self, a, pairs, previous, now):
        """Bridge a bad horizon fit with current measured near edges only."""
        if (not previous or self.strong is None or now-self.strong > .10
                or len(getattr(a, 'marks', ())) < 3
                or abs(a.samples[0][0]-a.samples[1][0]) > 3):
            return None
        # Match the primary tangent's near field. A complete local corridor
        # must not be rejected twice by the same distant edge at the bend.
        near = [row for row in pairs if row[0] >= 130]
        if len(near) < 7:
            near = [row for row in pairs if row[0] >= 120]
        raw = getattr(a,'edge_rows',{})
        if len(near)==2 and [row[0] for row in near]==[155,150] and len(raw.get(160,()))==2:
            near.insert(0,(160,*raw[160]))
        if (len(near)<3 or near[0][0]<140 or near[-1][0]>150
                or near[0][0]-near[-1][0]<10):
            return None
        if (a.conflict or a.direction != 'S') and len(near)<7:
            return None
        # A short fit can locate the car but must never authorize a turn.
        dy = np.array([y-145 for y,_,_ in near])
        edges = np.array([(l,r) for _,l,r in near])
        centered = dy-dy.mean()
        slopes = centered @ edges / (centered @ centered)
        left,right = edges.mean(axis=0)-slopes*dy.mean()
        if len(near)==3 and not any(abs(x-left)<3 for x in raw.get(145,())):
            return None
        center = (left+right)/2
        if (abs(center-previous[1])>3 or abs(center-self.axis.near)>.08*self.axis.width
                or abs((right-left)-self.axis.width)>.12*self.axis.width
                or abs(a.samples[0][0]-center)>.14*self.axis.width):
            return None
        if (not slopes[0]<0<slopes[1] or np.max(abs(edges-(left,right)-dy[:,None]*slopes))>4
                or abs(slopes.mean())>.5):
            return None
        self.last = now,center
        return RoadEstimate(left,right,float(slopes.mean()),0.,0.,0,True,near_only=True)


class RoadPath(NearSupport):
    """Current measured support is mandatory even with a strong temporal prior."""
    def __init__(self, axis):
        super().__init__(axis)
        self.resolve_offset = False
        self.pending = None
        self.confirmed = 0
        self.approach = (0,0)

    def update(self, a, now, image=None):
        confirmed, self.confirmed = self.confirmed, 0
        prior_hint, self.approach = self.approach, (0,0)
        previous, self.last = self.last, None
        pending, self.pending = self.pending, None
        if previous is None or not 0 < now-previous[0] <= AGE_S:
            previous = self.strong = None
        if (not a or a.status not in ('VALID','PARTIAL') or len(getattr(a,'samples',()))<2
                or not isfinite(now) or not all(isfinite(x) and isfinite(y) for x,y in a.samples)):
            return None
        ref = self.axis
        if self.resolve_offset and previous and self.strong is not None and now-self.strong<=.16:
            offset = offset_corridor(a,ref,previous[1],confirmed)
            if offset:
                center = (offset.left+offset.right)/2
                self.last = now,center
                if a.status=='VALID' or offset.measured_chain:
                    self.strong = now
                if offset.corner:
                    self.pending = now,offset.corner,center,abs(offset.lead_px)
                    self.confirmed = offset.corner
                return offset
        if self.resolve_offset and previous and pending and confirmed == pending[1]:
            arc = crossing_arc(a, confirmed, ref, previous[1])
            if arc:
                center = (arc.left+arc.right)/2
                self.last = now,center
                self.strong = now
                self.pending = now,confirmed,center,abs(arc.lead_px)
                self.confirmed = confirmed
                return arc
        pairs = []
        for l,r,y,ml,mr in a.boundaries:
            if ml or mr or not 110 <= y <= 160:
                continue
            expected = ref.width+(y-145)*(ref.width-ref.far_width)/30
            if .72*expected <= r-l <= 1.38*expected:
                pairs.append((y,float(l),float(r)))
        pairs.sort(reverse=True)
        if len({y for y,_,_ in pairs}) != len(pairs):
            return None
        if previous:
            pairs = reconnect_near(a,pairs,ref)
        local = [row for row in pairs if row[0] >= 130]
        fit = tangent(local if len(local)>=4 else pairs)
        if (previous and pending and confirmed==pending[1]
                and (fit is None or a.status=='PARTIAL')):
            corridor = curved_corridor(a, confirmed, ref, previous[1], require_dashes=fit is not None)
            if corridor is None and fit is None:
                corridor = wrapping_corridor(a, confirmed, ref, previous[1])
            if corridor is not None:
                left,right,slope,preview = corridor
                center = (left+right)/2
                strength = min(27.,.8*abs(preview))
                self.last = now,center
                self.strong = now
                self.pending = now,confirmed,center,strength
                self.confirmed = confirmed
                return RoadEstimate(left,right,slope,preview,confirmed*strength,confirmed,False)
        if (fit is None and previous and pending and confirmed==pending[1]
                and [row[0] for row in local] in ([160,155,150,145,140,135], [160,155,150,145,140])
                and (a.status=='VALID' or (self.strong is not None and now-self.strong<=.16))):
            close = tangent(local, continuing=True)
            if close is not None:
                origins, slopes = close
                left,right = map(float,origins)
                center = (left+right)/2
                sign = pending[1]
                if (abs(center-previous[1])<=9 and .76*ref.width <= right-left <= 1.28*ref.width
                        and continuing_edge(a,sign,origins,slopes,local[-1][0])):
                    preview = float(a.samples[-1][0]-a.samples[0][0])
                    strength = min(27.,.8*abs(preview))
                    self.pending = now,sign,center,strength
                    self.confirmed = sign
                    self.last = now,center
                    if a.status=='VALID':
                        self.strong = now
                    return RoadEstimate(left,right,float(slopes.mean()),preview,sign*strength,sign,False)
        if fit is None:
            if (self.resolve_offset and image is not None and previous and pending
                    and confirmed == pending[1] == -1 and self.strong is not None
                    and 0 < now-self.strong <= .16 and a.status == 'PARTIAL'):
                arc = faded_outer_edge(a, confirmed, ref, previous[1], image())
                if arc:
                    center = (arc.left+arc.right)/2
                    self.last = now,center
                    self.pending = now,confirmed,center,abs(arc.lead_px)
                    self.confirmed = confirmed
                    # Only normal two-border tracking renews the time budget.
                    return arc
            if local and (local[0][0]==140 or (local[-1][0]>130 and len(local)==len(pairs))):
                return self._near_only(a,pairs,previous,now)
            return None
        origins, slopes = fit
        left,right = map(float,origins)
        center = (left+right)/2
        if not .76*ref.width <= right-left <= 1.28*ref.width:
            return None
        preview = float(a.samples[-1][0]-a.samples[0][0])
        if not all(map(isfinite,(left,right,*slopes,preview))):
            return None
        dash, coherent = stroke_curve(a, origins, slopes)
        edges = border_curve(a,pairs,origins,slopes)
        if len(edges)>1:
            edges.sort(key=lambda p:abs(p[1]), reverse=True)
            if abs(edges[0][1]) < 2*abs(edges[1][1]):
                # Opposing far edges cannot authorize either turn. Only
                # bridge if the current near corridor is independently stable.
                if {row[0] for row in pairs}.issuperset(range(120,151,5)):
                    return self._near_only(a,pairs,previous,now)
                return None
            edges = edges[:1]
        # A lone peripheral edge cannot override a coherent dash chain.
        edges = [e for e in edges if e[0]*preview>=5 or (coherent and e[0]*dash>0)]
        sign,curve,count = edges[0] if edges else (0,0.,0)
        dense = {row[0] for row in pairs}.issuperset(range(120,151,5))
        marked = bool(getattr(a,'marks',()))
        if not marked and not sign and dense:
            sign,curve = follow_fork(a,pairs,origins,slopes)
        if not sign and coherent and dense and marked and slopes[0]<0<slopes[1]:
            sign = 1 if dash>0 else -1
        if sign and (sign*preview < -4 or (coherent and sign*dash < -6)):
            return None
        if sign and not (count>=2 or (marked and sign*dash>=10) or
                         (dense and sign*preview>=5 and sign*curve>=7)):
            sign = 0
        # Keep a distant curve separate from an immediate turn. Perspective
        # makes the last few rows especially sensitive to border thickness.
        distant = (sign and marked and abs(preview)<10 and not coherent
                   and not a.conflict and a.direction=='S' and dense
                   and tangent([row for row in pairs if row[0]>=120]) is not None)
        if a.status != 'VALID' or distant:
            sign = 0
        band = [row for row in pairs if row[0]>=115]
        unlinked = False
        if not sign and not distant and tangent(pairs) is None:
            if len(band)<6 or band[-1][0]!=115 or tangent(band) is None:
                return self._near_only(a,pairs,previous,now)
            if not marked:
                # One disagreement at the horizon. Require a fresh, dense
                # straight corridor and independent interior paint at depth.
                if (not dense or a.status != 'VALID' or a.conflict or a.direction != 'S'
                        or not previous or abs(center-previous[1])>3):
                    return None
                offsets = [(y,x-center-slopes.mean()*(y-145))
                           for x,y in getattr(a,'strokes',()) if 110<=y<=155]
                interior = [(y,d) for y,d in offsets if abs(d)<=12]
                if (len(interior)<3 or np.ptp([d for y,d in interior])>5
                        or not all(any(lo<=y<hi for y,d in interior)
                                   for lo,hi in ((110,117),(120,131),(135,156)))):
                    return None
                unlinked = True
        # A discontinuity in the foreground is still a loss, even on a bend.
        if any(max(abs(origins+slopes*(y-145)-(l,r)))>6
               for y,l,r in pairs if y>=125) and not (sign and count>=2):
            return None
        corner = 0
        strength = min(27.,max(.8*abs(preview),.8*abs(dash),1.5*abs(curve)))
        if sign:
            if (pending and 0 < now-pending[0] <= AGE_S and sign==pending[1]
                    and abs(center-pending[2])<=9):
                corner = sign
                strength += exp(-(now-pending[0])/.1)*(pending[3]-strength)
            self.pending = now,sign,center,strength
        limited = unlinked or len(pairs)<5 or a.status!='VALID' or (a.conflict and not corner)
        if limited:
            if self.strong is None or now-self.strong>.16 or abs(previous[1]-center)>9:
                return None
        else:
            self.strong = now
        hint = 0 if limited else approach_direction(a,pairs,origins,slopes)
        # Let the confirmed near corner take over as the distant marks
        # leave view. A missing frame or opposite cue breaks the chain.
        if (not hint and not limited and previous and corner and prior_hint[0]==corner
                and prior_hint[1]>=2 and abs(previous[1]-center)<=9):
            hint = corner
        if hint and (corner in (0,hint) and hint*preview>=-2 and
                     hint*(-30*slopes.mean())>=2):
            same = previous and abs(previous[1]-center)<=9 and prior_hint[0]==hint
            self.approach = hint,min(3,prior_hint[1]+1) if same else 1
        self.last = now,center
        self.confirmed = corner
        return RoadEstimate(left,right,float(slopes.mean()),preview,corner*strength,corner,limited,
                            self.approach[0] if self.approach[1]>=(2 if corner else 3) else 0)
