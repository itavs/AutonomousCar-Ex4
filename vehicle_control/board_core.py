"""Paper-board race core. All geometry is measured on the current RGB grid."""
from itertools import combinations
from math import exp

import cv2
import numpy as np

from physical_camera.shadow import FAR, NEAR, Proposal, Road
from .pd import RoadPD

ROWS = tuple(range(165, 99, -5))
KERNEL = np.ones((1, 17), np.uint8)


def stripes(image):
    # Black top-hat uses local paper colour, including the faint outer stripe.
    gray = cv2.cvtColor(image[100:166:5], cv2.COLOR_RGB2GRAY)
    contrast = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, KERNEL)
    mask = (contrast >= 14) & (gray < 180)
    rows, starts = np.where(mask & ~np.pad(mask[:, :-1], ((0, 0), (1, 0))))
    _, ends = np.where(mask & ~np.pad(mask[:, 1:], ((0, 0), (0, 1))))
    result = [[] for _ in ROWS]
    for i, a, b in zip(rows.tolist(), starts.tolist(), ends.tolist()):
        if b-a > 12 or a < 2 or b > 317:
            continue
        strength = int(contrast[i, a:b+1].max())
        if strength >= 34 or b > a:
            result[-1-i].append(((a+b)/2, min(1., strength/80)))
    return result


def corridor(rows, widths, prior):
    """Second-order beam search. Score edges and interior ink together."""
    beam = [(0., 0., 0., [])]
    for i, marks in enumerate(rows):
        width = widths[i]
        pairs = []
        for (l, a), (r, b) in combinations(marks, 2):
            ratio = (r-l)/width
            mid = (l+r)/2
            if (not .78 <= ratio <= 1.32 or abs(mid-prior[i]) > .34*width
                    or max(a, b) < .6):
                continue
            dash = max((q for x, q in marks if abs(x-mid)<.12*width), default=0.)
            score = 1+a+b+.6*dash-4*abs(ratio-1)-3*abs(mid-prior[i])/width
            pairs.append((l, r, score))
        paths = []
        for score, dl, dr, path in beam:
            if path:
                j, left, right = path[-1]
                gap = i-j
                if gap <= 2:
                    paths.append((score-1., dl, dr, path))

            for l, r, gain in pairs:
                sl = sr = penalty = 0.
                if path:
                    sl, sr = (l-left)/gap, (r-right)/gap
                    if max(abs(sl),abs(sr)) > 17 or (i<=7 and not 5<=sl-sr<=21):
                        continue
                    if len(path) > 1:
                        penalty = .24*(abs(sl-dl)+abs(sr-dr))
                        if penalty > 3.5:
                            continue
                paths.append((score+gain-penalty, sl, sr, path+[(i,l,r)]))
        if i < 3:
            paths = [p for p in paths if p[-1]]
            beam = sorted(paths, key=lambda p: -p[0])[:5]+[(-.5*(i+1),0.,0.,[])]
            continue
        if not paths:
            break
        beam = sorted(paths, key=lambda p: -p[0])[:5]
    return beam[0][-1]


def inner_edge(rows, near, side):
    """Follow the same border beyond the last reliable pair into a bend."""
    k = 1 if side<0 else 2
    i0, i1 = near[0][0], near[-1][0]
    x = near[-1][k]
    rate = (x-near[0][k])/(i1-i0)
    start = x
    drift = rate
    points = {}
    last = i1
    for i in range(i1+1,len(rows)):
        guess = x+(i-last)*rate
        choices = [u for u,q in rows[i] if q>=.55 and -6<=side*(u-guess)<=16]
        if not choices:
            if i-last>=2:
                break
            continue
        z = min(choices,key=lambda u:abs(u-guess))
        rate = (z-x)/(i-last)
        last, x = i,z
        points[i] = side*(z-start-drift*(i-i1))
    return points


class BoardCore:
    """Track the two edges, then follow centre ink through the perspective turn."""
    app_range = paint = True

    def __init__(self, axis):
        self.axis = axis
        self.widths = [axis.width+(y-NEAR)*(axis.width-axis.far_width)/(NEAR-FAR)
                       for y in ROWS]
        self.reset()

    def reset(self):
        self.t = self.position = None
        self.velocity = np.zeros(3)
        self.direction = 0
        self.scale = 1.
        self.rejection = ''

    def fit(self, rgb, prediction):
        rows = stripes(rgb)
        widths = [w*self.scale for w in self.widths]
        prior = [self.axis.x(y) for y in ROWS]
        if prediction is not None:
            prior = np.interp(ROWS, [115,130,145], prediction[::-1]).tolist()
        path = corridor(rows, widths, prior)
        near = [(i,l,r) for i,l,r in path if i <= 7]
        if len(near)<5 or near[0][0]>3 or near[-1][0]<5:
            return
        indices, left, right = np.array(near).T
        scale = float(np.median((right-left)/np.take(self.widths,indices.astype(int))))
        if not .80 <= scale <= 1.26:
            return
        slope, origin = np.polyfit(indices-4,(left+right)*.5,1)
        if np.max(np.abs(origin+slope*(indices-4)-(left+right)*.5))>5:
            return
        # Dash positions may be displaced from the geometric midpoint.
        # Follow changes in their offset, never substitute a dash for an edge.
        offsets = []
        for i,l,r in near:
            m = (l+r)*.5
            ink = [x-m for x,q in rows[i] if q>=.75 and abs(x-m)<.12*(r-l)]
            if ink:
                offsets.append(min(ink,key=abs))
        bias = float(np.median(offsets)) if offsets else 0.
        edges = [inner_edge(rows,near,d) for d in (-1,1)]
        def support(edge):
            return sorted([0.,0.,*edge.values()])[-2]
        arc = support(edges[1])-support(edges[0])
        points = {i:(l+r)*.5 for i,l,r in path}
        x, dx = origin+3*slope, slope
        if abs(arc)>16 and abs(slope)>2:
            # Seed the far search from the last interior mark on a widening road.
            ink = [u for u,q in rows[7] if q>.7 and abs(u-x)<32]
            if ink:
                x = min(ink,key=lambda u:abs(u-x))
                dx = (x-origin)/3
        trace = []
        for i in range(8,len(rows)):
            guess = x+dx
            w = self.widths[i]*scale
            ink = [u-bias*w/self.axis.width for u,q in rows[i]
                   if q>=.65 and abs(u-guess)<min(27,.30*w)]
            dash = min(ink,key=lambda u:abs(u-guess)) if ink else None
            center = points.get(i)
            if dash is not None and (center is None or abs(dash-center) < .21*w):
                z = dash if center is None else .65*dash+.35*center
            elif center is not None and abs(center-guess)<14:
                z = center
            else:
                x = guess
                continue
            trace.append((i,z))
            dx = .5*dx+.5*(z-x)
            x = z
        # At a sharp apex the centre line can run sideways. Re-anchor on
        # a dark mark separated from the tracked inside edge by a half-road.
        side = 1 if arc>0 else -1
        edge = edges[int(side>0)]
        if abs(arc)>20 and 10 in edge and edge[10]>20:
            anchor = origin+6*slope+side*edge[10]
            dashes = [(i,u) for i in (9,10,11) for u,q in rows[i]
                      if q>=.65 and abs(u-anchor)<23 and side*(u-origin)>15
                      and abs(u-(anchor+side*self.widths[10]/2))>26]
            if dashes:
                z = min(dashes,key=lambda p:abs(p[0]-10))[1]
                return np.array([origin,origin+3*slope,z]),scale,[(10,z)],arc
        if len(trace)<2 or trace[-1][0]<9:
            return
        distant = [z-(i-10)*dx for i,z in trace if 9<=i<=11]
        if not distant:
            return
        far = sum(distant)/len(distant)
        # A distant dash bending away from its near offset can confirm
        # entry even while the near boundaries are still nearly straight.
        if abs(arc)<16 and len(offsets)>=2:
            for d in (-1,1):
                deviations = []
                for i in (11,12):
                    projected = origin+slope*(i-4)+bias*self.widths[i]/self.axis.width
                    delta = [d*(u-projected) for u,q in rows[i]
                             if q>.8 and 0 < d*(u-projected) < .39*self.widths[i]]
                    deviations.append(min(delta,default=0))
                if deviations[0]>5 and deviations[1]>14 and d*(far-origin)>4:
                    arc = d*17.
        return np.array([origin,origin+3*slope,far]),scale,trace,arc

    def recover(self, rgb, prediction):
        """Resolve a widening curve with paired near edges and a current dash chain."""
        direction = self.direction
        if not direction or direction*(prediction[2]-prediction[0])<22:
            return
        rows = stripes(rgb)
        path = corridor(rows, [w*self.scale for w in self.widths],
                        np.interp(ROWS,[115,130,145],prediction[::-1]))
        near = [(i,l,r) for i,l,r in path if i<=7]
        if len(near)<5 or near[0][0]>2 or near[-1][0]<4:
            return
        idx, left, right = np.array(near).T
        centers = .5*(left+right)
        slope, origin = np.polyfit(idx-4,centers,1)
        if (max(abs(centers-origin-slope*(idx-4)))>4 or direction*slope<=0
                or abs(origin-prediction[0])>10):
            return
        # Exclude either outer line. Require continuation in two distinct
        # rows across the midpoint and far bands, never a held prediction.
        chain = []
        for i in range(7,12):
            expected = prediction[1]+(prediction[2]-prediction[1])*(i-7)/3
            ink = [x for x,q in rows[i] if q>.68 and abs(x-expected)<.19*self.widths[i]
                   and direction*(x-origin)>10]
            if ink:
                chain.append((i,min(ink,key=lambda x:abs(x-expected))))
        if len(chain)<2 or chain[0][0]>8 or chain[-1][0]<9:
            return
        i,x = chain[0]
        j,y = chain[-1]
        rate = (y-x)/(j-i)
        if not 2<=direction*rate<=21:
            return
        far = y+(10-j)*rate
        if abs(far-prediction[2])>18:
            return
        return np.array([origin,origin+3*slope,far]),self.scale,chain,0.

    def widening_turn(self, rgb, prediction):
        """Resolve a tight turn when perspective flattens the inside border.

        Require paired borders and a distinct chain of current interior
        ink. Never extend the previous tangent across missing far paint.
        """
        side = self.direction
        if not side or side*(prediction[2]-prediction[0]) < 22:
            return
        rows = stripes(rgb)
        pairs = []
        marks = []
        for i, row in enumerate(rows[:9]):
            expected = prediction[0]+(i-4)*(prediction[1]-prediction[0])/3
            choices = [(l, r) for (l,a),(r,b) in combinations(row,2)
                       if min(a,b) >= .65 and .9 <= (r-l)/self.widths[i] <= 1.6
                       and abs((l+r)/2-expected) <= 12]
            if len(choices) != 1:
                continue
            l, r = choices[0]
            pairs.append((i,l,r))
            ink = [x for x,q in row if q>=.7 and abs(x-(l+r)/2)<.18*(r-l)]
            if len(ink)==1:
                marks.append((i,ink[0]))
        if (len(pairs)<6 or pairs[0][0]>2 or pairs[-1][0]<6
                or len(marks)<3 or marks[-1][0]<6):
            return
        idx,left,right = np.array(pairs).T
        if (max(np.diff(idx))>2 or max(abs(np.diff(left)/np.diff(idx)))>17
                or max(abs(np.diff(right)/np.diff(idx)))>17):
            return
        center = (left+right)/2
        slope, origin = np.polyfit(idx-4,center,1)
        if (side*slope<2 or max(abs(center-origin-slope*(idx-4)))>5
                or abs(origin-prediction[0])>10):
            return
        # The inside edge bends away while the dash runs between borders.
        edge = left if side<0 else right
        if side*(edge[-1]-edge[0])<4:
            return
        i,x = marks[-1]
        if any(side*(b-a)<1 for (_,a),(_,b) in zip(marks,marks[1:])):
            return
        # Require two more marks, bracketing or directly sampling FAR.
        trace = []
        for j in (9,10,11):
            ink = [u for u,q in rows[j] if q>=.7 and 3<=side*(u-x)/(j-i)<=30
                   and abs(u-prediction[2])<=.38*self.axis.far_width+25*abs(j-10)]
            if len(ink)==1:
                trace.append((j,ink[0]))
                i,x = trace[-1]
        far = dict(trace).get(10)
        if far is None and len(trace)==2:
            far = (trace[0][1]+trace[1][1])/2
        if len(trace)>=2 and far is not None and side*(far-origin)>=22:
            return np.array([origin,origin+3*slope,far]),self.scale,trace,0.

    def dash_chain(self, analysis, prediction):
        """Corroborate a widening corridor with current connected ink components."""
        side = self.direction
        if (not analysis or analysis.conflict or analysis.direction != ('L' if side<0 else 'R')
                or not side or side*(prediction[2]-prediction[0])<20):
            return
        pairs = [(y,(l+r)*.5,r-l) for l,r,y,ml,mr in analysis.boundaries
                 if not ml and not mr and 135<=y<=165 and l is not None and r is not None]
        if len(pairs)<4:
            return
        y, centers, widths = np.array(pairs).T
        if min(y)>NEAR or max(y)<NEAR or min(widths)<.85*self.axis.width:
            return
        rate, origin = np.polyfit(y-NEAR,centers,1)
        if (abs(origin-prediction[0])>10 or max(abs(centers-origin-rate*(y-NEAR)))>4
                or max(widths)>1.6*self.axis.width):
            return
        marks = sorted([(v,x) for x,v in analysis.marks if 105<=v<=170],reverse=True)
        if (len(marks)<3 or marks[0][0]<135 or marks[-1][0]>125
                or any(side*(b[1]-a[1])<3 for a,b in zip(marks,marks[1:]))):
            return
        far = float(np.interp(FAR,*np.array(marks[::-1]).T))
        if abs(far-prediction[2])<=24 and side*(far-origin)>=22:
            return np.array([origin,origin-15*rate,far]),self.scale,[],0.

    def update(self, analysis, now, image=None):
        dt = now-self.t if self.t is not None else 0.
        if not np.isfinite(now) or (self.t is not None and dt<=0):
            self.reset()
            return None
        if not 0 < dt <= .15:
            self.reset()
        prediction = None if self.t is None else self.position+dt*self.velocity
        rgb = image() if image else None
        if not isinstance(rgb,np.ndarray) or rgb.shape!=(180,320,3) or rgb.dtype!=np.uint8:
            self.reset()
            return None
        fit = self.fit(rgb,prediction)
        if fit is None and prediction is not None:
            fit = self.recover(rgb,prediction) or self.dash_chain(analysis,prediction)
        if prediction is not None and (fit is None or (
                abs(fit[0][2]-prediction[2])>.38*self.axis.far_width
                and abs(fit[0][0]-self.axis.near)<=.22*self.axis.width
                and abs(fit[0][0]-prediction[0])<=10)):
            fit = self.widening_turn(rgb,prediction) or fit
        if fit is None:
            self.reset()
            return None
        measured, scale, trace, arc = fit
        ref = self.axis
        if prediction is None:
            self.position = measured
        else:
            residual = measured-prediction
            if abs(residual[0])>.13*ref.width or abs(residual[2])>.38*ref.far_width:
                self.reset()
                return None
            self.velocity = np.clip(.8*self.velocity+.08*residual/max(.01,dt),-120,120)
            self.position = prediction+(1-exp(-dt/.039))*residual
        self.scale = .7*self.scale+.3*scale
        self.t = now
        near, mid, far = map(float,self.position)
        lateral = near-ref.near
        self.rejection = ''
        if abs(measured[0]-ref.near)>.22*ref.width:
            self.reset()
            self.rejection = 'excessive deviation'
            return None
        heading = far-ref.far-lateral
        curve = far-2*mid+near
        ahead = [z-near-(i-4)*(mid-near)/3 for i,z in trace if i>=11]
        preview = sum(ahead)/len(ahead) if len(ahead)>=2 else 0.
        turn = heading+.55*curve+.55*preview+max(-20.,min(20.,.85*arc))
        sign = 1 if turn>0 else -1
        bend = sign*turn>=10 and (sign*heading>=3 and (sign*(far-ref.far)>=-.045*ref.far_width or sign*heading>=12)
                                    and (sign*arc>=16 or sign*heading>=8 or sign*preview>=6))
        corner = sign if bend and self.direction==sign else 0
        self.direction = sign if bend else 0
        severity = min(1.,max(0.,(abs(heading)-18)/30)) if corner else 0.
        return self.control(near, far, scale, bend, corner, severity, analysis)

    def control(self, near, far, scale, bend, corner, severity, analysis):
        """Translate filtered geometry into a proposal before packet gating."""
        from .racing import PathEstimate
        ref = self.axis
        lateral = near-ref.near
        heading = far-ref.far-lateral
        lead = max(-6.,min(6.,float(self.velocity[0])*RoadPD.delay))
        # When offset and tangent agree, use the full forward error.
        # Otherwise avoid turning across the path to chase the far point.
        tracking = .36*lateral+(.36 if heading*lateral>0 else .18)*heading
        outward = lateral*lead>0 and abs(lateral)>4 and abs(lead)>1.5
        if outward:
            tracking += .55*lead
            if tracking*lateral>0:
                tracking = np.copysign(max(4.25, abs(tracking)), tracking).item()
        # Both lookahead points can still demand a straight correction
        # before the road turns back towards the reference axis.
        if (corner and corner*lateral < -.065*ref.width
                and corner*(lateral+heading)<-.025*ref.far_width):
            corner, severity = 0, 0.
        # Predict one camera delay ahead. React before the old pixel
        # deadband only while both offsets agree and displacement grows.
        # For slow drift require perspective agreement. A parallel shift
        # moves both centers together even before heading grows.
        parallel = abs(heading)<1.
        aligned = heading*lateral>0 or abs(heading)<.25*abs(lateral)
        growing = (abs(lead)>=1.2 or (parallel and abs(lead)>.35)
                   or (aligned and abs(lead)>.7))
        outside = (not bend and lateral*lead>0 and growing
                   and abs(lateral) >= max(3., .014*ref.width)
                   and abs(lateral+lead) >= .024*ref.width
                   and lateral*(lateral+heading)>0)
        # A near-parallel offset already above 5% of lane width needs
        # less additional drift to confirm that it is moving outward.
        persistent = (not bend and abs(lateral)>.05*ref.width
                      and abs(heading)<.25*abs(lateral)
                      and lateral*lead>0 and abs(lead)>.15 and lateral*heading<=0)
        if outside or persistent:
            tracking = float(np.copysign(max(4.25, abs(tracking)), lateral))
        # On a confirmed turn, a large offset towards the outside
        # consumes the room needed for entry before heading peaks.
        if corner and corner*heading >= 3 and corner*lead >= -1:
            outside_fraction = corner*lateral/ref.width
            severity = max(severity, min(.5, 4*(outside_fraction-.08)))
        value = corner*(4.25+3*severity) if corner else max(-6.,min(6.,tracking))
        # A preview needs a second, independent component-chain vote.
        preview_vote = bool(corner and analysis and analysis.status=='VALID' and not analysis.conflict
                            and analysis.direction==('L' if corner<0 else 'R')
                            and abs(lateral)<.08*ref.width and abs(heading)<12
                            and analysis.samples and corner*(analysis.samples[-1][0]-ref.far)>=6)
        width = scale*ref.width
        return PathEstimate(Road(near,far,width,ref.far_width),Proposal(lateral,heading,value),
                            bend,False,near-width/2,near+width/2,corner,corner if preview_vote else 0,
                            drift=persistent or outward or abs(lateral)>10 or (outside and abs(lead)>.7), severity=severity)


class BoardPD(RoadPD):
    """Use signed feedback on bends too, under the same independent caps."""
    def __init__(self, axis):
        super().__init__(axis)
        self.trim = 0.

    def _predict(self, e, now):
        previous = self.last
        fresh, _ = super()._predict(e, now)
        t = self.last[1]
        dt = t-previous[1] if previous else 0.
        x = e['lateral_px']/self.axis.width
        far = (e['lateral_px']+e['heading_px'])/self.axis.far_width
        if fresh:
            if not .01 <= dt <= .15:
                self.trim = 0.
            elif (not e['bend'] and abs(x)<.10 and abs(e['heading_px'])<5
                  and x*far>0 and x*self.rate>=0):
                # Learn only after actuation, from small straight errors.
                if self.sent:
                    self.trim = max(-.125,min(.125,self.trim+dt*x*1.5))
            elif not e['bend']:
                self.trim *= exp(-dt/.6)

        # Project at actuation time. Integrate each accepted command
        # over the unobserved interval, weighting older commands more
        # because their yaw change has affected position for longer.
        horizon = self.delay + e["lane_age_ms"]/1000
        start = now-horizon
        end = now
        impulse = moment = 0.
        for when, turn in reversed(self.sent):
            width = max(0.,end-max(when,start))
            impulse += turn*width
            moment += turn*width*(now-end+.5*width)
            if when<=start:
                break
            end = when
        response = (.10*impulse/self.delay + .12*moment/self.delay**2)
        lead = max(-.045,min(.045,self.rate*horizon))
        projected = 1.6*(x+lead)+.24*self.rate+1.1*far-response+self.trim
        e.update(pd_raw=projected, trim=self.trim, predicted_offset=x+lead-response/1.6)
        return fresh, projected

    def sample(self,e,now,history,cap):
        if e.get('limited') or e.get('near_only') or not 0 <= e['lane_age_ms'] < 100:
            self.trim = 0.
        # Keep the reversal interlock. Wait centered while the preceding
        # straight correction is still in flight.
        if (cap and e['lateral_px']*e['corner'] < 0
                and all(abs(turn)<=.25 for turn in history[-7:])
                and any(turn*e['corner']<0 for turn in history[-7:])):
            return super().sample(e,now,history,0.)
        pulse = super().sample(e,now,history,cap)
        # Taper small corrections when earlier packets are still in flight.
        if (not cap and abs(pulse)==.25 and abs(e['lateral_px'])<8
                and abs(e['pd_pending'])>.14):
            return pulse*.5
        return pulse

    def bend_target(self, e, sign, u, target):
        # Feedforward for curvature plus delay-compensated image-space PD.
        # Fade the demand when the predicted trajectory cuts inside.
        requested = (.125 + .002*sign*e['heading_px'] +
                     .005*sign*e['lateral_px'] + .25*sign*u)
        # A second detector corroborates the preview. Taper after the
        # initial request instead of pulsing between lock and neutral.
        # Anticipate crossing the axis before the outstanding command
        # becomes visible. The forecast can only reduce the current turn.
        inward = sign*e['pd_rate']
        if inward < -.045 and sign*e['lateral_px'] < 0 and sign*u < -.015:
            return 0.
        if inward < -.04 and sign*e['lateral_px'] < 6 and sign*e['heading_px'] < 18:
            target = min(target, .125)
        if e.get('preview_direction') == sign:
            taper = sign*e['pd_pending'] >= .10 and sign*e['lateral_px'] < 5
            return min(.125 if taper else .25, target)
        # Without corroboration, don't tighten a turn when both near
        # and intermediate targets remain across the calibrated axis.
        if sign*e['lateral_px'] < -4 and sign*(e['lateral_px']+.65*e['heading_px'])<0:
            return 0.
        if sign*e['lateral_px']>=.035*self.axis.width and sign*u>=.12:
            requested = max(.25,requested)
        if sign*e['lateral_px'] < 1 and sign*e['heading_px']<14:
            return 0.
        return min(target, max(0., requested))
