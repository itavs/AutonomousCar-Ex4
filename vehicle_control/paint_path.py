"""One current-frame lane model for the physical dashed board."""
from collections import deque
from math import isfinite
from types import SimpleNamespace

import numpy as np

from .road_path import (NearSupport, RoadEstimate, bend_severity, border_curve,
                        faded_outer_edge, tangent, wrapping_corridor)
from .straight_vision import AGE_S


def dash_trace(a):
    """Use actual dash centroids, excluding synthetic horizon extensions."""
    marks = a.marks
    if len(marks) < 2 or marks[0][1]-marks[-1][1] < 15:
        return None
    if any(not (0 <= x < 320 and 0 <= y < 180) for x,y in marks):
        return None
    if any(y <= v or abs(x-u) > 70 for (x,y),(u,v) in zip(marks,marks[1:])):
        return None
    xs, ys = zip(*reversed(marks))
    if ys[-1] < 135 or ys[0] > 135:
        return None
    near, look = np.interp([145, 115], ys, xs)
    return float(near), float(look-near)


def split_bend(a, origins, slopes, sign, *, approaching=False):
    """Distinguish a bending inner stripe from the straight board seam."""
    if (not sign or a.status!='VALID' or a.conflict or len(a.samples)<3
            or sign*(a.samples[-1][0]-a.samples[0][0])<(2 if approaching else 15)):
        return False
    side = int(sign>0)
    chain = []
    for y in range(135,109,-5):
        expected = origins[side]+slopes[side]*(y-145)
        distances = [sign*(x-expected) for x in a.edge_rows.get(y,())]
        # Follow only the innermost diverging stripe. Never jump across
        # a second stripe or a missing scanline to complete the bend.
        delta = min((d for d in distances if d>=3),default=None)
        if delta is None:
            if chain:
                break
            continue
        if not chain:
            if delta>10:
                return False
        elif not 1 <= delta-chain[-1][0] <= 21:
            return False
        chain.append((delta,sign*expected+delta,any(abs(d)<3 for d in distances)))
    if (len(chain)<2 or not chain[0][2] or chain[-1][0]<10
            or chain[-1][1]-chain[-2][1]<2):
        return False
    # A short fork on the horizon needs actual curving dashes. With no
    # dashes require a continuous arc beyond the end of the seam.
    if len(a.marks)>=3 and sign*(a.marks[-1][0]-a.marks[-2][0])>=5:
        return True
    return len(chain)>=4 and not chain[-1][2] and chain[-1][0]>=24


class Approach:
    """Measure an advancing inner stripe without extending lane validity."""
    def __init__(self):
        self.history = deque(maxlen=9)
        self.pending = 0
        self.advanced = None

    def update(self, a, now, origins, slopes, direction, curves, lateral):
        # Orient both turns alike. Use the same depth across time, never
        # the synthetic endpoint that can jump between board markings.
        sign = 1 if slopes.mean()<0 else -1
        side = int(sign>0)
        rows = [sorted(sign*x for x in a.edge_rows.get(y,())
                       if sign*(x-origins.mean())>25) for y in (120,115,110)]
        marked = len(a.marks)>=3
        depth = 110 if marked else 115
        raw = rows[-1] if marked else rows[1]
        if (not raw or not rows[1] or not rows[0] or direction not in (0,sign)
                or -sign in curves or not 3 <= -30*sign*slopes.mean() <= 12):
            self.history.clear()
            self.pending = 0
            return 0
        tip = raw[-1]
        expected = sign*(origins[side]+slopes[side]*(depth-145))
        key = sign,depth
        if self.history and (self.history[-1][1]!=key or abs(tip-self.history[-1][2])>9):
            self.history.clear()
            self.pending = 0
        if not self.history:
            self.advanced = None
        self.history.append((now,key,tip,rows[1][-1],tip-expected))
        while now-self.history[0][0]>.25:
            self.history.popleft()
        # Distinguish a stationary distant bend from a stripe growing
        # into the near field. Require two consecutive supported views.
        start,_,old_tip,old_near,old_gap = self.history[0]
        # During yaw the whole image can shift. Check the growing
        # separation from the fitted tangent as well as image motion.
        advancing = (now-start>=.08 and (
            (rows[1][-1]>=old_near and (tip-old_tip>=1.5 or rows[1][-1]-old_near>=1.5))
            or (marked and tip-expected-old_gap>=3 and tip>=old_tip)))
        if marked:
            x,y = a.marks[-1]
            u,v = a.marks[-2]
            # Anticipate only when the proximal chord is still straight
            # and the near midpoint has yet to swing into the bend.
            # On a developed arc the regular tangent already leads it.
            approaching = (abs(u-a.marks[0][0])<=3 and sign*lateral<=0)
            evidence = (direction==sign and 105<=y<=119 and v-y>=7
                        and (approaching or self.pending==sign)
                        and sign*(x-u)>=5 and sign*(x-a.marks[0][0])>=5
                        and sign*x<tip-18 and tip-expected>=5
                        and -2<=tip-rows[1][-1]<=12)
        else:
            evidence = (not a.marks and tip-expected>=24
                        and split_bend(a,origins,slopes,sign,approaching=True))
        old = self.pending
        if advancing and evidence:
            self.advanced = now
        recent = old==sign and self.advanced is not None and now-self.advanced<=.16
        self.pending = sign if evidence and (advancing or recent) else 0
        return self.pending if old==sign else 0


def recover_arc(a, sign, ref, previous, rgb):
    """Run the same outside-stripe pixel checks in either turn direction."""
    if sign == -1:
        return (faded_outer_edge(a, sign, ref, previous, rgb)
                or faded_outer_edge(a, sign, ref, previous, rgb, displaced=True))
    if sign != 1 or a.direction != 'R':
        return None
    reflected = SimpleNamespace(
        direction='L', status=a.status, conflict=a.conflict,
        marks=[(319-x,y) for x,y in a.marks],
        edge_rows={y:tuple(319-x for x in reversed(xs)) for y,xs in a.edge_rows.items()})
    axis = SimpleNamespace(near=319-ref.near,far=319-ref.far,width=ref.width)
    arc = recover_arc(reflected,-1,axis,319-previous,rgb[:,::-1])
    if arc is None:
        return None
    return RoadEstimate(319-arc.right,319-arc.left,-arc.slope,-arc.preview,
                        -arc.lead_px,1,arc.limited)


def inner_arc(a, sign, ref, previous):
    """Continue a confirmed bend where perspective widens the outer pair."""
    if (sign not in (-1, 1) or a.status not in ('VALID','PARTIAL') or a.conflict
            or a.direction != ('L' if sign < 0 else 'R') or len(a.marks) < 2):
        return None
    xs, ys = np.asarray(a.marks, dtype=float).T
    if (not np.isfinite([xs, ys]).all() or min(xs)<0 or max(xs)>=320
            or not 145 <= ys[0] < 180 or not 110 <= ys[-1] <= 140
            or ys[0]-ys[-1]<20 or any(np.diff(ys)>=0)
            or not np.all((sign*np.diff(xs) >= 4) & (sign*np.diff(xs) <= 70))):
        return None
    slope, dash = np.polyfit(ys-145, xs, 1)
    if not .8 <= -sign*slope <= 2.2 or max(abs(xs-dash-slope*(ys-145)))>4:
        return None
    inner, outer = {}, {}
    for l,r,y,ml,mr in a.boundaries:
        if sign>0:
            l,r,ml,mr = r,l,mr,ml
        if not ml and l is not None:
            inner[y] = l
        if not mr and r is not None:
            outer[y] = r
    rows = range(130,161,5)
    if not all(y in inner and 0<=inner[y]<320 for y in rows):
        return None
    # The inside edge bends toward the dashes in the distance.
    shifts = -sign*np.diff([inner[y] for y in rows])
    if (min(shifts)<-2 or max(shifts)>15 or sum(shifts[:3])<10
            or sum(shifts[:3])-sum(shifts[3:])<5):
        return None
    paired = [y for y in rows if y in outer]
    if len(paired)<2 or min(paired)>150:
        return None
    if abs(outer[min(paired)]-inner[min(paired)]) < 1.15*ref.width:
        return None
    for y in rows:
        mark = dash+slope*(y-145)
        if not .34*ref.width <= sign*(inner[y]-mark) <= .75*ref.width:
            return None
        if y in outer and not (0<=outer[y]<320 and sign*(outer[y]-ref.near)<0
                               and .38*ref.width <= sign*(mark-outer[y]) <= .95*ref.width):
            return None
    center = .8*dash + .2*(inner[145]-sign*ref.width/2)
    if (abs(center-ref.near)>.22*ref.width or abs(center-previous)>.16*ref.width
            or sign*(inner[145]-ref.near)<=0):
        return None
    half = float(abs(center-inner[145]))
    center = float(center)
    return RoadEstimate(center-half,center+half,float(slope),float(-30*slope),sign*10.5,sign,False)


class PaintPath(NearSupport):
    """History confirms a direction, never substitutes for visible paint."""
    def __init__(self, axis):
        super().__init__(axis)
        self.arc_center = None
        self.candidate = self.confirmed = 0
        self.severity = 0.
        self.boost = 0.
        self.offset_bend = False
        self.fork = False
        self.approach = Approach()

    def update(self, a, now, image=None):
        previous, self.last = self.last, None
        last_arc, self.arc_center = self.arc_center, None
        pending, self.candidate = self.candidate, 0
        held, self.confirmed = self.confirmed, 0
        prior, self.severity = self.severity, 0.
        self.boost = 0.
        self.offset_bend = False
        self.fork = False
        if previous is None or not 0 < now-previous[0] <= AGE_S:
            previous = self.strong = None
            self.approach = Approach()
            held = pending = 0
        if not a or a.status not in ('VALID','PARTIAL') or not isfinite(now):
            return None
        ref = self.axis
        if held and previous and now-previous[0]<.1:
            arc = inner_arc(a,held,ref,previous[1] if last_arc is None else last_arc)
            if arc is not None:
                # Compare like with like on exit. The normal fit checks
                # border midpoint jumps, not jumps in the dash target.
                self.arc_center = (arc.left+arc.right)/2
                midpoint = next(((l+r)/2 for l,r,y,ml,mr in a.boundaries
                                 if y==145 and not ml and not mr and l is not None
                                 and r is not None), self.arc_center)
                self.last = now,midpoint
                self.candidate = self.confirmed = held
                self.approach = Approach()
                return arc
        trace = dash_trace(a)
        # Kappa selects borders around the trace. At the ends of the
        # trace accept only unique pairs. All rows must fit one tangent.
        paired = {y:(l,r) for l,r,y,ml,mr in a.boundaries if not ml and not mr}
        rows = []
        for y in range(160, 109, -5):
            xs = paired.get(y, a.edge_rows.get(y, ()))
            if len(xs)==2 and 0 <= xs[0] < xs[1] < 320:
                rows.append((y,*xs))
        near = [r for r in rows if r[0]>=130]
        recent = previous and self.strong is not None and now-self.strong <= .16
        fit = tangent(near, continuing=True) if len(near)>=5 else tangent(rows)
        short = fit is None
        if (fit is None and recent and held and trace and not a.conflict
                and held*trace[1]>=18 and len(a.marks)>=3):
            # Four consecutive pairs can confirm an already established
            # turn briefly. They must span the reference row.
            if any(y==145 for y,_,_ in near):
                fit = tangent(near, continuing=True)
        if fit is None:
            self.approach = Approach()
            if a.direction=='S' and near and near[-1][0]>130:
                return self._near_only(a, rows, previous, now)
            if not (recent and held and trace and image and a.status=='PARTIAL'):
                return None
            arc = recover_arc(a, held, ref, previous[1], image())
            if arc is None:
                return None
            # Short recovery using current pixels cannot renew its own time budget.
            self.last = now, (arc.left+arc.right)/2
            self.candidate = self.confirmed = held
            return arc

        origins, slopes = fit
        left, right = map(float, origins)
        center, slope = (left+right)/2, float(slopes.mean())
        taper = (ref.width-ref.far_width)/30
        normal = np.hypot(1., slope-taper*(center-ref.near)/ref.width)
        width = right-left
        if (width < .76*ref.width or width > 1.28*ref.width*normal
                or width > 1.28*ref.width and not (held and trace and len(near)>=6
                                                  and width/normal >= .76*ref.width)
                or previous and abs(center-previous[1])>9):
            return None
        if trace and abs(trace[0]-center)>.14*ref.width:
            # On oblique boards check marks at their own measured depths.
            if not previous or not held or not wrapping_corridor(a,held,ref,previous[1]):
                return None
        # Estimate the heading from the dashes and verify the turn with
        # the independently measured tangent or a bending boundary.
        # A parallel road converges toward the horizon. Remove that
        # perspective component from both independently measured chords.
        def projected(x, delta):
            return delta + (x-ref.near)*(1-ref.far_width/ref.width) - (ref.far-ref.near)
        heading = projected(center, -30*slope)
        preview = projected(*trace) if trace else heading
        curves = {s for s,_,count in border_curve(a, rows, origins, slopes) if count>=2}
        sign = int(preview>0)-int(preview<0)
        # Kappa's extension may disagree with the local heading. Ignore
        # the extension only when measured paint independently agrees.
        dense = len(near)>=6 and len(rows)>=8
        direction = {'L':-1, 'R':1}.get(a.direction,0)
        if (dense and direction and not curves and abs(heading)<4
                and abs(center-ref.near)<.09*ref.width and direction*preview>=-2):
            self.fork = split_bend(a, origins, slopes, direction)
        # Near and far offsets can straddle the axis mid-turn. A bending
        # border must still agree with the measured or projected tangent.
        self.offset_bend = bool(dense and trace and curves == {sign}
                                and sign*(center-ref.near)>=.065*ref.width
                                and sign*(trace[0]-ref.near)>0
                                and sign*preview>=12 and sign*heading>=0)
        corroborated = self.offset_bend or (
            sign in curves and max(sign*heading,-30*sign*slope)>=3)
        aligned = dense and trace and (abs(preview-heading)<12 or corroborated)
        ambiguous = (a.conflict and not aligned) or len(curves)>1
        if trace and abs(preview)>=12:
            ambiguous |= -sign in curves or sign*heading < -6
        if ambiguous:
            if not recent or abs(center-previous[1])>3:
                return None
        elif self.fork:
            self.candidate = direction
        elif (trace and sign and sign*preview>=8
              and (corroborated or (not a.conflict and sign*heading>=7 and sign*preview>=12))
              and a.direction == ('L' if sign<0 else 'R')):
            self.candidate = sign
        elif (dense and a.status=='VALID' and (trace or not a.conflict) and curves == {sign}
              and sign*heading>=8 and -30*sign*slope>=10
              and a.direction == ('L' if sign<0 else 'R')):
            # A short dash chord can confirm the next frame's evidence.
            # It cannot start a turn without a full view.
            self.candidate = sign
            if held != sign:
                pending = 0
        elif (held and not trace and held in curves and held*heading>=4
              and a.direction in ('S', 'L' if held<0 else 'R')):
            self.candidate = held

        if self.candidate and pending==self.candidate and (held or a.status=='VALID'):
            self.confirmed = self.candidate
        if short and self.confirmed != held:
            return None
        limited = ambiguous or (a.status!='VALID' and not self.confirmed)
        paired_turn = (self.confirmed and trace and len(near)>=6
                       and sign*heading>=12 and sign*preview>=18)
        if (limited or (a.status!='VALID' and not paired_turn)) and not recent:
            return None
        if not short and not limited and (a.status=='VALID' or paired_turn):
            self.strong = now
        self.last = now, center
        if trace and not short and not self.fork:
            self.severity = bend_severity(a, self.confirmed)
        self.boost = min(prior,self.severity)
        early = 0
        if (not limited and dense and a.status=='VALID' and abs(center-ref.near)<.09*ref.width
                and (not a.conflict or aligned)):
            early = self.approach.update(a,now,origins,slopes,direction,curves,center-ref.near)
        else:
            self.approach = Approach()
        return RoadEstimate(left,right,slope,trace[1] if trace else -30*slope,
                            self.confirmed*10.5,self.confirmed,
                            bool(limited),approach=early)
