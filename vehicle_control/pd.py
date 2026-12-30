"""Image-space PD for the physical app-range race, in fractions of full lock."""
from collections import deque
from math import exp, isfinite


class RoadPD:
    delay = .177  # Approximate glass-to-glass delay, not a servo measurement.

    def __init__(self, axis):
        self.axis = axis
        self.sent = deque(maxlen=8)
        self.last = self.response = self.reversal = None
        self.heading_origin = self.previous_pose = None
        self.rate = self.direction = self.failures = self.pending = 0

    def accepted(self, when, turn):
        self.sent.append((when, turn))

    def _predict(self, e, now):
        x = e['lateral_px']/self.axis.width
        far = (e['lateral_px']+e['heading_px'])/self.axis.far_width
        t = now-e['lane_age_ms']/1000
        if not all(map(isfinite, (x, far, t))):
            raise ValueError('Invalid PD observation')
        seq = e['frame_sequence']
        fresh = self.last is None or seq != self.last[0]
        if fresh:
            dt = t-self.last[1] if self.last else 0.
            if .01 <= dt <= .15:
                slope = max(-.6, min(.6, (x-self.last[2])/dt))
                self.rate += (1-exp(-dt/.11))*(slope-self.rate)
            else:
                self.rate = 0.
            self.last = seq,t,x
        # Integrate locally accepted commands still inside the camera delay.
        area, end = 0., now
        for start, turn in reversed(self.sent):
            area += turn*max(0., end-max(start, now-self.delay))
            end = start
        u = self._demand(e, x, far, area)
        e.update(pd_raw=float(u), pd_rate=float(self.rate), pd_pending=area/self.delay)
        return fresh, u

    def _demand(self, evidence, x, far, area):
        lead = max(-.045, min(.045, self.rate*self.delay))
        return 1.6*(x+lead) + .24*self.rate + 1.1*far - .16*area/self.delay

    def _response(self, e, now):
        if self.response and now >= self.response[0]:
            _, sign, value, lat, heading = self.response
            tracking = e.get('tracking_pct', e['correction_pct'])
            moved = (sign*(value-tracking)>=1 or sign*(lat-e['lateral_px'])>=2
                     or sign*(heading-e['heading_px'])>=2)
            # A gradual correction can be split between both response
            # windows. Require two distinct, closing, near-center samples.
            if (not moved and self.failures == 1 and self.heading_origin
                    and self.previous_pose and not e['bend'] and e.get('three_cues')
                    and not e.get('edge_correction') and not e.get('single_edge')):
                direction, start = self.heading_origin
                seq, last_x, last_h = self.previous_pose
                moved = (direction == sign and seq < e['frame_sequence']
                         and sign*start > sign*heading > 0 and 0 <= sign*last_h < sign*heading
                         and 0 <= sign*e['heading_px'] < sign*heading
                         and sign*(start-last_h)>=2 and sign*(start-e['heading_px'])>=2
                         and abs(e['lateral_px']) <= abs(last_x) <= .08*self.axis.width)
            self.heading_origin = None if moved or e['bend'] else (sign,heading)
            self.response = None
            self.failures = 0 if moved else self.failures+1
            if self.failures >= 2:
                raise ValueError('no corrective response')

    def bend_target(self, e, sign, u, target):
        return target

    def sample(self, e, now, history, cap):
        if not 0 <= e['lane_age_ms'] < 100:
            raise ValueError('Missing fresh steering evidence.')
        if e['limited'] or e.get('near_only'):
            self.heading_origin = self.previous_pose = None
            self.last = None
            self.rate = self.pending = 0
            return 0.
        fresh, u = self._predict(e, now)
        v = e['correction_pct']
        sign = 1 if v>0 else -1
        opposite = any(turn*sign<0 for turn in history[-7:])
        if cap:
            self.heading_origin = self.previous_pose = None
            if opposite:
                raise ValueError('Unsafe reversal')
            self.pending = 0
            self.response = None
            self.failures = 0
            # Feed forward only independently confirmed curvature. PD trims
            # the requested lock inside the existing geometry envelope.
            # A crossing near midpoint is expected during rotation.
            trim = min(.125, max(0., .12-sign*u)) if sign*e['heading_px'] < 6 else 0.
            target = max(.25, cap-trim)
            # On a mild bend, ease off the minimum lock when already
            # inside the curve and a short lookahead still points out.
            preview = e.get('preview_direction') == sign == e.get('corner')
            if (not preview and cap == .25 and sign*e['lateral_px'] < -9
                    and sign*(e['lateral_px']+.2*e['heading_px']) < 0):
                target = .125
            if not preview and cap > .25 and sign*e['lateral_px'] < 0:
                # The road can still bend sharply while the car cuts inside.
                # Anticipate further inward motion during camera delay, but
                # count only the part not explained by the near tangent.
                near = -sign*e['lateral_px']/self.axis.width
                inside = near-.4*sign*e['heading_px']/self.axis.width
                lead = min(.045, max(0., -sign*self.rate*self.delay))
                # Don't add lock back just because the rate decays while
                # the near midpoint remains far across the optical axis.
                risk = max(inside+lead, near-.03)
                release = max(0., min(1., (risk-.055)/.10))
                target = min(target, .75-.625*release)
            target = min(target, self.bend_target(e, sign, u, target))
            previous = abs(history[-1]) if history else 0.
            return sign*min(cap, previous+(.25 if fresh else 0.), round(8*target)/8)

        if not fresh:
            return 0.
        self._response(e, now)
        self.previous_pose = (e['frame_sequence'],e['lateral_px'],e['heading_px'])
        if opposite or abs(v)<4 or (sign*u<.055 and not e.get('approach')):
            self.pending = 0
            return 0.
        if self.pending != sign:
            self.pending = sign
            return 0.
        limit = 3 if e.get('drift') or (e['bend'] and not e.get('brief')) else 1
        # One neutral-propulsion setup slot plus one powered slot. Both
        # need current agreement, and the reversal interlock stays active.
        if limit == 1 and e.get('alignment') == sign and not e['bend']:
            limit = 2
        if len(history)>=limit and all(history[-limit:]):
            return 0.
        if self.direction and sign != self.direction:
            if self.reversal is not None and now-self.reversal < 1.5:
                raise ValueError('oscillation detected')
            self.reversal = now
        self.direction = sign
        if self.response is None:
            self.response = (now+.05*(limit+7), sign, e.get('tracking_pct',v),
                             e['lateral_px'], e['heading_px'])
        return sign*(.25 if (e['bend'] or e.get('drift')) and sign*u>=.11 else .125)
