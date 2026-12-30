"""Race-specific path estimates, steering schedule and bounded packet policy."""
from collections import deque
from dataclasses import dataclass, replace
from itertools import pairwise
from math import exp
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from physical_camera.shadow import Proposal, Road
from .keeping import LaneFrame, LaneVision
from .model import VehicleCommand
from .pd import RoadPD
from .board_core import BoardCore, BoardPD
from .curve_trace import CurveTrace
from .sharp_curve import Arc, detect_arc
from .paint_path import PaintPath
from .road_path import RoadPath, bend_severity, dash_preview
from .protocol import IPHONE_THROTTLE, encode_combined, encode_motor, app_packet, app_steering
from .straight_vision import AGE_S, MIN_FRAMES, SlowVision, SyntheticRoll
from .transport import STEERING_PULSE_MS, KeepingTransport, SlowStraightTransport


@dataclass(frozen=True)
class PathEstimate:
    road: Road
    proposal: Proposal
    bend: bool
    limited: bool
    left: float | None
    right: float | None
    corner: int = 0
    approach: int = 0
    near_only: bool = False
    drift: bool = False
    severity: float = 0.


class Tracker:
    """Convert filtered path geometry into a bounded steering proposal."""
    def __init__(self, axis, *, app_range=False, paint=False):
        self.axis = axis
        self.app_range = app_range
        self.turn = self.hold = 0
        self.last_severity = 0.
        self.last_preview = 0.
        self.entry_heading = None
        self.anticipating = 0
        self.last = None
        self.paint = paint
        self.path = PaintPath(axis) if paint else RoadPath(axis)
        self.track = deque(maxlen=10)

    def projected_offset(self, now, lateral):
        """Extrapolate sustained outward drift by at most two grid pixels."""
        while self.track and now-self.track[0][0] > .24:
            self.track.popleft()
        self.track.append((now, lateral))
        t, start = self.track[0]
        if len(self.track) < 4 or now-t < .12:
            return lateral
        change = lateral-start
        if change*lateral <= 0 or abs(change) < .6:
            return lateral
        if any((b-a)*change < -.4*abs(change) for (_, a), (_, b) in pairwise(self.track)):
            return lateral
        return lateral + float(np.clip(.177*change/(now-t), -2., 2.))

    def update(self, a, now, image=None):
        prior = self.last
        prior_severity, self.last_severity = self.last_severity, 0.
        prior_preview, self.last_preview = self.last_preview, 0.
        severity = 0.
        old, held = self.turn, self.hold
        approaching, self.anticipating = self.anticipating, 0
        previous_heading, self.entry_heading = self.entry_heading, None
        self.turn = self.hold = 0
        self.last = None
        if not self.paint:
            self.path.resolve_offset = self.app_range
        path = self.path.update(a, now, image)
        if path is None:
            self.track.clear()
            return None
        if prior is None or not 0 < now-prior[0] <= AGE_S:
            self.track.clear()
            old = held = 0
            approaching = 0
        ref = self.axis
        left, right = path.left, path.right
        near = (left+right)/2
        width = right-left
        far = near - 30*path.slope
        lateral = near-ref.near
        heading = (far-ref.far)-lateral
        preview, corner, limited = path.preview, path.corner, path.limited
        early = path.approach if self.paint and not limited and corner in (0,path.approach) else 0
        if self.paint and (corner or early) and not limited:
            corner = corner or early
            # Keep the established entry and lateral-load envelope. A
            # distant curve alone must not command full cornering early.
            x, h = corner*lateral, corner*heading
            projected = h+x*(1-ref.far_width/ref.width)
            # Lead only sustained outward drift. A steepening tangent
            # already anticipates the bend, so do not count it twice.
            self.entry_heading = heading
            predicted = corner*self.projected_offset(now,lateral)
            steady = previous_heading is not None and h <= corner*previous_heading
            if not steady:
                predicted = x
            entering = (self.path.fork or h>=12
                        or (self.path.offset_bend and corner*preview>=16)
                        or (x>=4 and projected>=5 and corner*preview>=12)
                        or (predicted>=4 and projected>=6 and corner*preview>=8)
                        or (steady and x>=0 and h>=4 and projected>=5 and corner*preview>=8))
            active = path.corner and (entering or held==corner or self.path.boost>0)
            # Hand off a live preview to a confirmed corner as the dash
            # chord lengthens. Do not bridge missing or contradictory paint.
            if (approaching and approaching==path.corner and a.status=='VALID' and not a.conflict
                    and h>=3 and corner*preview>=10 and projected>0):
                early = path.corner
            self.hold = corner if active else 0
            # Compensate an outward offset before the tangent straightens.
            # Require agreement in both raw and perspective-corrected heading.
            extra = .1*max(0.,x-22) if projected>=18 and h>=10 else 0.
            value = corner*min(8.,4.3+.1*max(0.,x-12)+extra) if active else 0.
            if early and not active:
                value = corner*4.3
                self.anticipating = early
            self.last = now,near,value
            return PathEstimate(Road(near,far,width,ref.far_width),
                                Proposal(lateral,heading,value),
                                True,False,left,right,corner,approach=0 if active else early,
                                severity=self.path.boost)
        if self.app_range and not limited and not self.paint:
            # At the exit the distant border straightens before the car
            # aligns. Continue only while the visible tangent and paint agree.
            allowance = 14 if old*heading >= 20 else 9
            if (old and not corner and a.status=='VALID' and not a.conflict
                    and old*heading>=7 and old*lateral>=-allowance and old*preview>=9):
                corner = old
            self.turn = corner
        bend = not limited and (bool(corner) or a.direction != 'S' or abs(preview)>14 or
                                (abs(heading)>10 and abs(preview)>9))
        drift = False
        if limited or bend:
            self.track.clear()
            error = 1.25*lateral + .35*heading + .17*preview
        else:
            projected = self.projected_offset(now, lateral)
            gain = .85 if projected != lateral else .7
            error = gain*projected + .85*heading + .17*preview
            # Use an outward trend over several frames, or independently
            # aligned near and far errors on a displaced straight. Never
            # store a permanent trim based on a single run.
            growing = abs(projected-lateral) >= 1.5
            aligned = abs(lateral)>=12 and lateral*heading>=0
            drift = bool(self.app_range and abs(lateral)>=4 and (growing or aligned)
                         and lateral*error>0)
            if drift:
                error = np.sign(lateral)*max(12.,abs(error))
        if corner:
            # The near midpoint already looks ahead. Avoid counting the
            # far curve twice or chasing an overshoot with opposite lock.
            lead = corner*max(10.5, .46*abs(path.lead_px))
            error = 1.25*lateral + .35*heading + lead
            if error*corner < 0:
                error = 0.
        value = float(np.clip((error-np.clip(error,-3.,3.))*100/ref.width,-25.,25.))
        if not drift and prior and 0 < now-prior[0] <= AGE_S and value*prior[2] > 0:
            value += exp(-(now-prior[0])/.085)*(prior[2]-value)
        if self.turn:
            # The projected near midpoint can cross the optical axis in a
            # bend. Use hysteresis with fresh heading and lookahead instead
            # of letting that crossing cancel the feed-forward request.
            x, h, ahead = corner*lateral, corner*heading, corner*preview
            maintaining = held == corner
            # Compare offsets in lane widths. The same lateral displacement
            # projects to fewer pixels at the far row. A raw pixel slope can
            # therefore point back toward the axis even as the road turns.
            far_offset = x+h
            projected_heading = far_offset-x*ref.far_width/ref.width
            follows_trace = (a.direction == ('L' if corner<0 else 'R')
                             and len(a.samples)>=3 and len(getattr(a,'marks',()))>=3
                             and corner*(a.samples[-1][0]-ref.far)>0
                             and abs(a.samples[0][0]-near)<.14*ref.width)
            offset_turn = (path.corner==corner and follows_trace and x>=7 and ahead>=16
                           and projected_heading>=3)
            supported = (h>=12 or (x>=4 and h>=3 and ahead>=18)
                         or (x>=7 and h>=-1 and ahead>=16) or (maintaining and h>=3)
                         or offset_turn or path.offset_curve>0)
            value = 0.
            trusted = (path.corner==corner and follows_trace and h>=3 and ahead>=30
                       and not limited and a.status=='VALID' and not a.conflict)
            look = dash_preview(a,corner,ref) if trusted and old==corner and h>=7 else 0.
            self.last_preview = look
            # Reacquire an established bend only inside the hold envelope,
            # with two far measurements and independently matching borders.
            shape = bend_severity(a,corner) if trusted else 0.
            reacquire = min(prior_preview,look)>=.20 and h>=12 and shape>=.75
            crossing = path.crossing_arc and maintaining and h>=12
            inside = x>=(-17 if maintaining or reacquire else -9)
            if supported and (inside or crossing) and (ahead>=9 or path.offset_curve>0):
                self.hold = corner
                # Carry a residual entry offset into the confirmed turn
                # before it approaches the independent deviation limit.
                value = corner*min(8.,4.3+.1*max(0.,x-14))
                if path.offset_curve and a.status=='VALID':
                    # Require consecutive corroborated observations. Keep
                    # partial observations at the base corner request.
                    self.last_severity = min(1.,path.offset_curve/26)
                    if old==held==corner:
                        severity = min(prior_severity,self.last_severity)
                elif trusted and inside:
                    # Fade the boost toward the existing hold boundary.
                    # Crossing the optical axis alone is not a curve exit.
                    if x>=0:
                        self.last_severity = shape
                    elif (maintaining or reacquire) and shape>=.75:
                        # Near and far errors can have opposite signs at entry.
                        # A measured far dash can retain part of the boost,
                        # bounded by current curvature and the near error.
                        fade = 1+x/17 if h>=12 else 0.
                        preview_gain = max(0.,2.5*look+x/ref.width)
                        self.last_severity = min(shape,max(shape*fade,preview_gain))
                    if old==corner and held==corner:
                        severity = min(prior_severity,self.last_severity)
        if not np.isfinite([near,far,value,width]).all():
            return None
        self.last = now,near,value
        return PathEstimate(Road(near,far,width,ref.far_width), Proposal(lateral,heading,value),
                            bend,limited,left,right,corner,path.approach,path.near_only,drift,severity)


def preview_turn(e, approach, width):
    """A distant turn can request one short pulse, never sustained lock."""
    age = e.get('progress_age_ms')
    if (approach and not e['limited'] and e['corner'] in (0, approach)
            and abs(e['lateral_px']) <= .08*width
            and 2 <= approach*e['heading_px'] <= 12
            and age is not None and 0 <= age < AGE_S*1000
            and -2 < approach*e['correction_pct'] < 4):
        e.update(approach=approach, tracking_pct=e['correction_pct'],
                 correction_pct=4.5*approach, bend=True, brief=True)


def sustained_corner(e, sign):
    return (not e['limited'] and e.get('bend') and e.get('corner') == sign
            and sign*e['heading_px'] > 12 and sign*e['correction_pct'] >= 7)


class RacePulses:
    """One straight slot, up to three for drift or ten for a sustained corner, seven centered."""
    def __init__(self):
        self.pending = self.turn = self.wait = self.failures = 0
        self.seq = self.previous = self.reversed_at = None
        self.slot = 0
        self.budget = 3
        self.used = 0

    def sample(self, e):
        self.slot += 1
        v = e['correction_pct']
        # Removing the preview bias is not evidence of vehicle response.
        tracking = e.get('tracking_pct', v)
        sign = 1 if v>0 else -1
        fresh = self.seq != e['frame_sequence']
        self.seq = e['frame_sequence']
        if self.used and self.used < self.budget:
            extended = self.used >= 3
            self.peak = max(self.peak, self.turn*v)
            if (fresh and not e['limited'] and self.turn*v>2
                    and (e.get('bend') or e.get('drift')) and e.get('corner',0) in (0,self.turn)
                    and (not extended or (sustained_corner(e,self.turn)
                                          and self.turn*v >= self.peak-1.5))):
                self.used += 1
                return .25*self.turn
            self.budget = self.used
        if self.wait:
            self.wait -= 1
            return 0.
        if self.previous and not e['limited']:
            old, lat, heading = self.previous
            self.previous = None
            response = (self.turn*tracking <= old-1 or self.turn*(lat-e['lateral_px']) >= 2
                        or self.turn*(heading-e['heading_px']) >= 2)
            self.failures = 0 if response else self.failures+1
            if self.failures >= 2:
                raise ValueError('no corrective response')
            # Compare after seven centered slots, beyond nominal camera delay.
            # Adjust by one slot only while tracing the same corner.
            change = self.turn*(lat-e['lateral_px'])
            if self.used >= 3 and e.get('corner') == self.turn:
                step = 1 if change < 3 else -1 if change > 6 else 0
                self.budget = min(10, max(3, self.used+step))
            else:
                self.budget = 3
            self.used = 0
        if abs(v)<4 or e['limited']:
            self.pending = 0
            return 0.
        if not fresh:
            return 0.
        if self.pending != sign:
            self.pending = sign
            return 0.
        if self.turn and sign != self.turn:
            if self.reversed_at and self.slot-self.reversed_at < 30:
                raise ValueError('oscillation detected')
            self.reversed_at = self.slot
        self.previous = sign*tracking,e['lateral_px'],e['heading_px']
        self.peak = abs(v)
        self.used = 1
        if sign != self.turn or e.get('corner') != sign:
            self.budget = 3
        if sustained_corner(e, sign) and abs(v) >= 12 and sign*e['lateral_px'] > 0:
            self.budget = 10
        if e.get('drift'):
            self.budget = 3
        elif not e.get('bend'):
            self.budget = 1
        elif e.get('brief'):
            self.budget = (2 if e.get('corner') == sign and sign*e['heading_px'] > 5
                           and abs(v) >= 6.5 else 1)
        self.turn,self.wait,self.pending = sign,7,0
        return .25*sign


class RaceLink(KeepingTransport):
    profile = 'RACE'
    race = True
    autonomous_turns = True
    max_turn_slots = 10

    def check_lane(self):
        session = super().check_lane()
        if (session and self.pulse_at is not None and not any(self.history[-20:])
                and self.evidence.get('progress_age_ms') is not None
                and self.clock()-self.pulse_at > self.evidence['progress_age_ms']/1000):
            preview_turn(self.evidence, self.evidence.get('preview_direction'), self.lane.reference.width)
        return session

    def _check_steering(self, steering):
        super()._check_steering(steering)
        if steering and self.evidence['limited']:
            raise PermissionError('Turn lost visual support.')
        if steering and self.history[-3:] == [steering]*3:
            if not sustained_corner(self.evidence, 1 if steering>0 else -1):
                raise PermissionError('Extended turn lost corner support.')

    @property
    def mode(self):
        return 'RACE / UDP' if self.physical else 'RACE / DRY RUN'

    def __init__(self, lane, *, seconds=60, **kwargs):
        if seconds not in (6,60) or not isinstance(lane,RaceVision):
            raise ValueError('Expected race vision and a 6 or 60 second window.')
        if isinstance(lane, CalibrationVision) != isinstance(self, SteeringCalibration):
            raise ValueError('Camera-only permission is exclusive to steering calibration.')
        super().__init__(lane, **kwargs)
        self.limit_s = seconds
        self.sequence = list(IPHONE_THROTTLE[:-1])+[138]*(seconds*20-8)+[128]
        self.pulses = RacePulses()
        self.slow_until = 0

    def disarm(self):
        self.lane.counter.finished = True
        super().disarm()

    def arm(self):
        super().arm()
        self.lane.counter.finished = False

    def correction(self):
        e = self.evidence
        i = self.active_packets
        if e['limited'] or e['bend'] or abs(e['correction_pct'])>=4:
            self.slow_until = i+6
        turn = super().correction()
        if i >= 8:
            # Keep the proven cruise request under steering load. Reduce
            # before turns and on partial support, never boost above E.3.
            loaded = turn or e.get('corner') or (abs(e['correction_pct']) >= 4 and not e['bend'])
            if e['limited']:
                drive = 135
            elif loaded or e.get('creeping'):
                drive = 138
            elif e['bend']:
                drive = 135
            else:
                drive = 137 if i < self.slow_until else 138
            self.sequence[i] = drive
        return turn

    def combined(self, demand):
        if not demand.throttle or self.active_packets < 8:
            return encode_combined(demand, min(self.active_packets,8))
        drive = self.sequence[self.active_packets]
        if drive not in (135,137,138):
            raise ValueError('Outside race cruise limits.')
        payload = bytearray(encode_motor(VehicleCommand(0,(drive-128)/10),drive-128))
        payload[9] = 128+round(64*demand.steering)
        payload[14] = payload[9]^payload[10]^128
        return bytes(payload)


def alignment_turn(reference, lateral, heading):
    """Signed straight-road tangent in lane widths, positive means steer right."""
    near = lateral / reference.width
    far = (lateral + heading) / reference.far_width
    tangent = far - near
    # Do not steer across the lane when heading and lookahead disagree.
    if abs(tangent) < .035 or tangent*far <= 0:
        return 0
    return 1 if tangent > 0 else -1


TRACK_LIMIT = .22
IMAGE_HEADING_LIMIT_DEG = 22.


def image_heading(heading_px):
    """Calibrated center displacement between grid rows 145 and 115."""
    return float(np.degrees(np.arctan2(heading_px, 30.)))


RECOVERY_LIMIT = .60
RECOVERY_MAX_S = 5.0


def two_cue_path(a, ref, *, bottom=False, limit=TRACK_LIMIT, continuing=False):
    """Fit actual middle strokes and check a single measured straight edge."""
    if (not a or a.status != 'PARTIAL' or a.conflict or a.direction != 'S'
            or len(a.marks) < 2):
        return None
    marks = np.asarray(a.marks, dtype=float)
    x,y = marks.T
    if (not np.isfinite(marks).all() or max(y)<140 or min(y)>123
            or max(y)-min(y)<20):
        return None
    slope,near = np.polyfit(y-145,x,1)
    far = near-30*slope
    if max(abs(x-near-slope*(y-145)))>3:
        return None
    edges = []
    for left,right,row,ml,mr in a.boundaries:
        if not 110<=row<=(170 if bottom else 160):
            continue
        if not ml and left is not None:
            edges.append((-1,row,left))
        if not mr and right is not None:
            edges.append((1,row,right))
    count = len({r for _,r,_ in edges})
    if len({s for s,_,_ in edges})!=1 or count<3:
        return None
    # Sparse evidence is only for normal tracking, never extended recovery.
    sparse = count<5
    if sparse and (bottom or len(marks)<3 or len(edges)!=count
                   or not any(125<=row<=140 for _,row,_ in edges)):
        return None
    side = edges[0][0]
    rows,cols = np.asarray([(r,c) for _,r,c in edges],dtype=float).T
    if not np.isfinite(cols).all() or max(rows)<145 or min(rows)>120:
        return None
    widths = ref.width+(rows-145)*(ref.width-ref.far_width)/30
    gaps = side*(cols-near-slope*(rows-145))/widths
    # Distinguish an exterior stripe from a dash or an adjacent road.
    if min(gaps)<.35 or max(gaps)>.65 or np.ptp(gaps)>.15:
        return None
    m,b = np.polyfit(rows-145,cols,1)
    if max(abs(cols-b-m*(rows-145)))>3:
        return None
    lateral = float(near-ref.near)
    heading = float(far-ref.far-lateral)
    if sparse and (abs(lateral)>TRACK_LIMIT*ref.width or max(abs(gaps-.5))>.08
                   or max(abs(cols-b-m*(rows-145)))>1.5):
        return None
    if abs(heading)>.16*ref.width:
        return None
    if bottom:
        # Only use the near-field crossing when the axis lies
        # between the measured stripe and actual center paint at the closest rows.
        if (len(marks)<3 or (not continuing and max(y)<155) or side*lateral>=0 or
                not bottom_contact(a,ref,side,near,slope)):
            return None
    elif abs(lateral)>limit*ref.width+1e-9 or side*(b-ref.near)<=0:
        return None
    turn = alignment_turn(ref,lateral,heading)
    if bottom and turn*lateral<=0:
        return None
    if turn and turn*lateral < -3:
        return None
    # Use a bounded heading request. Never promote this fit to a corner.
    value = float(np.clip(100*(.65*lateral+.35*heading)/ref.width,-6,6))
    if turn and turn*value<=0:
        return None
    return PathEstimate(Road(float(near),float(far),ref.width,ref.far_width),
                        Proposal(lateral,heading,value),False,False,
                        float(b) if side<0 else None, float(b) if side>0 else None,
                        drift=bottom)


def refit_edge(grid, road, single_edge, ref, *, launch=False):
    """Measure current paint independently of the primary detector row cutoff."""
    from physical_camera.board import markings
    strokes = []
    dashes, rows = markings(grid, kappa=True, strokes=strokes)
    side = -1 if single_edge=='left' else 1
    slope = (road.near-road.far)/30
    def close(x,y):
        return abs(x-road.near-slope*(y-145))<=6
    marks = [(x,y) for x,y in dashes if close(x,y)]
    if len(marks)<2:
        return None
    # Never launch from a weak third stroke or extrapolate to the cross.
    if launch and (len(marks)<3 or max(y for _,y in marks)<145):
        return None
    # Require two normal dashes plus a spatially separate current stroke.
    for x,y in strokes:
        if 140<=y<=170 and close(x,y) and all(abs(y-r)>9 for _,r in marks):
            marks.append((x,y))
    # A faint middle dash can fail the colour test even when both ends
    # of the dashed line are clear. Interpolate only to find current ink.
    if len(marks)==2:
        (x0,y0),(x1,y1) = sorted(marks,key=lambda point:point[1])
        if y0<=123 and y1>=140 and y1-y0>=20:
            middle = [(x,y) for x,y in strokes if y0+9<y<y1-9 and close(x,y)
                      and abs(x-(x0+(x1-x0)*(y-y0)/(y1-y0)))<=2]
            if len(middle)==1:
                marks.extend(middle)
    if len(marks)<3 or not any(y>=140 for _,y in marks):
        return None
    boundaries = []
    for y,points in rows.items():
        if not 110<=y<=170:
            continue
        width = ref.width+(y-145)*(ref.width-ref.far_width)/30
        center = road.near+slope*(y-145)
        hits = [x for x in points if .35<=side*(x-center)/width<=.65]
        if len(hits)!=1:
            if y in (145,155,160,165) or hits:
                return None
            continue
        x = hits[0]
        boundaries.append((x,None,y,False,True) if side<0 else (None,x,y,True,False))
    measured = SimpleNamespace(status='PARTIAL',direction='S',conflict=False,
                               marks=marks,boundaries=boundaries)
    if edge_position(measured,ref) is False:
        return None
    return two_cue_path(measured,ref,bottom=True,continuing=True)


def reacquire_pair(a, grid, prior, ref, *, previous_trace=None, recovery=False):
    """Verify both stripes against the current dash fit during straight handoff."""
    from .board_core import stripes
    from .road_path import tangent
    if (not a or a.status!='PARTIAL' or len(a.marks)<3 or max(y for _,y in a.marks)<145):
        return None
    if a.direction!='S' or a.conflict:
        # Only recheck a conflict introduced by one extrapolated tip.
        # Require the actual dashes and independently sampled edges below.
        if not recovery or len(getattr(a,'extension',()))!=1 or not a.conflict:
            return None
        from physical_camera.continuation import geometry
        _,direction,_,_,_,conflict = geometry(a,())
        if conflict or direction!='S':
            return None
    x,y = np.asarray(a.marks,dtype=float).T
    if not np.isfinite([x,y]).all() or min(y)>123:
        return None
    slope,near = np.polyfit(y-145,x,1)
    # Compare like with like when the previous tracker used the border
    # midpoint instead of the dashed reference on asymmetric paint.
    if prior is None and not recovery:
        return None
    anchor = previous_trace[0] if previous_trace else getattr(prior, "near", None)
    limit = RECOVERY_LIMIT if recovery else TRACK_LIMIT
    if (max(abs(x-near-slope*(y-145)))>3 or (anchor is not None and abs(near-anchor)>6)
            or abs(near-ref.near)>limit*ref.width):
        return None
    pairs = []
    ink = stripes(grid)
    measured = {row:(l,r,ml,mr) for l,r,row,ml,mr in a.boundaries}
    anchored = False
    # One measured point can seed a search, never authorize motion alone.
    for row in range(165,110,-5):
        l,r,ml,mr = measured.get(row,(None,None,True,True))
        center = near+slope*(row-145)
        width = ref.width+(row-145)*(ref.width-ref.far_width)/30
        pair = []
        for side,known,missing in ((-1,l,ml),(1,r,mr)):
            hits = [u for u,q in ink[(165-row)//5] if q>.4 and .35<=side*(u-center)/width<=.65]
            if len(hits)!=1:
                break
            if not missing and known is not None:
                if not np.isfinite(known) or abs(hits[0]-known)>3:
                    return None
                anchored = True
            pair.append(hits[0])
        if len(pair)==2:
            if not .85*width<=pair[1]-pair[0]<=1.15*width:
                return None
            pairs.append((row,*pair))
    if not anchored or len(pairs)<5:
        return None
    fit = tangent(pairs)
    if fit is None:
        # Peripheral ink can contaminate the nearest rows. Keep a local
        # fit only when all actual border observations still agree.
        local = [pair for pair in pairs if pair[0]<=150]
        fit = tangent(local) if len(local)>=5 else None
        if fit is None:
            return None
        for row,(l,r,ml,mr) in measured.items():
            for i,(u,missing) in enumerate(((l,ml),(r,mr))):
                if not missing and u is not None and abs(u-fit[0][i]-fit[1][i]*(row-145))>6:
                    return None
    (left,right),slopes = fit
    if recovery:
        # Check the current crossing itself, even if the original estimate
        # was conflicted. Never rely on a projected or remembered border.
        cross = next(((l,r) for row,l,r in pairs if row==145),None)
        if (not cross or not cross[0]<=ref.near<=cross[1]
                or abs((left+right)/2-near)>.10*ref.width
                or not any(y<=125 for y,_,_ in pairs)):
            return None
    if previous_trace and abs((left+right)/2-prior.near)>6:
        return None
    if not left<ref.near<right or not slopes[0]<0<slopes[1]:
        return None
    # Keep the same dash reference as during alignment. Switching to the
    # border midpoint here would introduce a lateral step on asymmetric paint.
    lateral = float(near-ref.near)
    far = float(near-30*slope)
    heading = float(far-ref.far-lateral)
    if abs(heading)>.16*ref.width:
        return None
    value = float(np.clip(100*(.65*lateral+.35*heading)/ref.width,-6,6))
    if recovery and (alignment_turn(ref,lateral,heading)*lateral<=0 or value*lateral<=0):
        return None
    return PathEstimate(Road(float(near),far,ref.width,ref.far_width),
                        Proposal(lateral,heading,value),False,False,float(left),float(right),
                        drift=recovery)


def three_cues(a):
    return bool(a and a.status=='VALID' and not a.conflict and len(a.marks)>=2
                and sum(not ml and not mr and l is not None and r is not None
                        for l,r,_,ml,mr in a.boundaries)>=4)


def bottom_contact(a,ref,side,near,slope):
    """Check the observed border against the axis at the closest rows."""
    samples = {}
    for l,r,y,ml,mr in a.boundaries:
        if y not in (155,160,165,170):
            continue
        x,missing = (l,ml) if side<0 else (r,mr)
        if missing or x is None or not np.isfinite(x):
            continue
        axis = round(ref.x(y))
        center = near+slope*(y-145)
        samples[y] = (side*(round(x)-axis)>=0 and side*(center-axis)<0)
    return (len(samples)>=3 and max(samples)>=165 and samples[max(samples)]
            and samples.get(max(samples)-5,False))


def edge_position(a, ref):
    """Near-axis membership in observed borders, inclusive at grid precision."""
    if not a or a.conflict:
        return None
    axis = round(ref.near)
    for left,right,y,ml,mr in a.boundaries:
        if y!=145:
            continue
        lo = round(left) if not ml and left is not None and np.isfinite(left) else None
        hi = round(right) if not mr and right is not None and np.isfinite(right) else None
        if (lo is not None and axis<lo) or (hi is not None and axis>hi):
            return False
        if lo is not None and hi is not None and lo<hi:
            return True
    return None


def recheck_far_stripes(pairs, grid, previous):
    """Resolve a distant stripe swap using independently measured near pairs."""
    from .board_core import stripes
    local = [(y,l,r) for y,l,r in pairs if y>=125]
    if len({y for y,_,_ in local})<6 or not any(y==145 for y,_,_ in local):
        return pairs
    rows = np.asarray(local,dtype=float)
    slope,origin = np.polyfit(rows[:,0]-145,rows[:,1:],1)
    if (np.max(abs(rows[:,1:]-origin-(rows[:,0:1]-145)*slope))>2
            or np.max(abs(origin-[previous.left,previous.right]))>4):
        return pairs
    ink = None
    checked = []
    for y,l,r in pairs:
        points = [l,r]
        if y in (115,120):
            for side,target in enumerate(origin+(y-145)*slope):
                if abs(points[side]-target)<=3:
                    continue
                if ink is None:
                    ink = stripes(grid())
                hits = sorted((abs(x-target),x,q) for x,q in ink[(165-y)//5]
                              if q>.4 and abs(x-target)<=3)
                if not hits:
                    return pairs
                distance,x,strength = hits[0]
                # Split ink is usable only when the closest candidate is
                # also distinctly stronger. Ties remain unsupported.
                if len(hits)>1 and (distance>1.5 or hits[1][0]-distance<1
                                    or strength<.8 or strength-max(h[2] for h in hits[1:])<.25):
                    return pairs
                points[side] = x
        checked.append((y,*points))
    return checked


def clipped_straight(a, ref):
    """Resolve foreshortening when one straight border leaves the near grid."""
    if (not a or a.status!='PARTIAL' or a.conflict or len(a.marks)!=2
            or a.direction not in ('L','R') or edge_position(a,ref) is not True):
        return None
    (x,y),(u,v) = a.marks
    if not (150<=y<=170 and 120<=v<=135 and y-v>=22 and 0<=x<320 and 0<=u<320):
        return None
    sign = 1 if a.direction=='L' else -1
    if not 0<sign*(x-u)<=.5*(y-v):
        return None
    pairs = {row:(l,r) for l,r,row,ml,mr in a.boundaries if not ml and not mr}
    rows = getattr(a,'edge_rows',{})
    if not all(row in pairs for row in range(125,146,5)):
        return None
    depth = np.arange(115,146,5)
    measured = []
    for row in depth:
        points = rows.get(row,())
        # A narrow stripe may split into two adjacent ink runs at distance.
        # Merge only a single cluster and still require the full line fit.
        if row<125 and len(points)==3:
            if 0<points[1]-points[0]<=3:
                points = ((points[0]+points[1])/2,points[2])
            elif 0<points[2]-points[1]<=3:
                points = (points[0],(points[1]+points[2])/2)
        if len(points)!=2 or not 0<=points[0]<ref.near<points[1]<320:
            return None
        if row in pairs and any(z is None or abs(z-q)>2 for z,q in zip(pairs[row],points)):
            return None
        measured.append(points)
    slopes,origins = np.polyfit(depth-145,measured,1)
    if (not slopes[0]<0<slopes[1] or
            np.max(abs(np.outer(depth-145,slopes)+origins-measured))>2):
        return None
    side = int(sign<0)
    for row in (150,155,160):
        points = rows.get(row,())
        if len(points)!=1 or not abs(points[0]-origins[side]-(row-145)*slopes[side])<=3:
            return None
    far = origins-30*slopes
    for pair,width in ((origins,ref.width),(far,ref.far_width)):
        if not .85*width<=pair[1]-pair[0]<=1.28*width:
            return None
    for col,row in a.marks:
        pair = origins+(row-145)*slopes
        if abs(col-pair.mean())>.15*(pair[1]-pair[0]):
            return None
    lateral = float(origins.mean()-ref.near)
    heading = float(far.mean()-ref.far-lateral)
    if (not TRACK_LIMIT<sign*lateral/ref.width<=RECOVERY_LIMIT
            or abs(heading)>.16*ref.width or sign*(lateral+heading)<=0
            or alignment_turn(ref,lateral,heading)*sign<0
            or sign*(u-ref.far)/ref.far_width<=sign*(x-ref.near)/ref.width):
        return None
    return PathEstimate(Road(float(origins.mean()),float(far.mean()),float(origins[1]-origins[0]),ref.far_width),
                        Proposal(lateral,heading,5.*sign),False,False,*map(float,origins),drift=True)


def straight_offset(a, ref, p):
    """Check the measured corridor even when perspective tilts the near chord."""
    if (not a or a.status!='VALID' or a.direction!='S' or a.conflict
            or p.bend or p.limited or p.approach or p.near_only or p.corner):
        return False
    x = p.proposal.lateral_px
    sign = 1 if x>0 else -1
    if (not .08*ref.width<abs(x)<=TRACK_LIMIT*ref.width
            or sign*p.proposal.correction_pct<4
            or sign*(x+p.proposal.heading_px)<.08*ref.far_width):
        return False
    pairs = {y:(l,r) for l,r,y,ml,mr in a.boundaries if not ml and not mr}
    for y in range(115,146,5):
        l,r = pairs.get(y,(None,None))
        if l is None or r is None or not 0<=l<ref.near<r<320:
            return False
        expected = p.road.near+(p.road.far-p.road.near)*(145-y)/30
        if abs((l+r)/2-expected)>3:
            return False
    return all(sign*(u-ref.near)>0 for u,_ in a.marks)


def centered_straight(a, ref, p):
    """Resolve a small midpoint bias only with centered, parallel dash paint."""
    if (not three_cues(a) or a.direction!='S' or len(a.marks)<3
            or p.bend or p.corner or p.approach or p.limited or p.near_only
            or abs(p.proposal.lateral_px)>.11*ref.width or edge_position(a,ref) is not True):
        return None
    xs,ys = np.asarray(a.marks,dtype=float).T
    if (not np.isfinite([xs,ys]).all() or min(ys)>115 or max(ys)<145
            or not np.all(np.diff(ys)<0)):
        return None
    slope,near = np.polyfit(ys-145,xs,1)
    far = near-30*slope
    if (max(abs(xs-near-slope*(ys-145)))>2 or abs(near-ref.near)>.04*ref.width
            or abs(far-ref.far)>.06*ref.far_width):
        return None
    pairs = {y:(l,r) for l,r,y,ml,mr in a.boundaries if not ml and not mr}
    for y in range(115,161,5):
        l,r = pairs.get(y,(None,None))
        width = ref.width+(y-145)*(ref.width-ref.far_width)/30
        if (l is None or r is None or not 0<=l<ref.near<r<320
                or abs((r-l)/width-1)>.08
                or abs((r+l)/2-near-slope*(y-145))>.13*width):
            return None
    # Retain the measured boundaries. Use the same target before and after Start.
    near = float((near+p.road.near)/2)
    far = float((far+p.road.far)/2)
    x = near-ref.near
    h = far-ref.far-x
    return PathEstimate(Road(near,far,p.road.width,ref.far_width),
                        Proposal(x,h,100*(.7*x+.85*h)/ref.width),False,False,p.left,p.right)


def offset_turn(a, ref, p):
    """A bending dash chord and inside border must independently agree."""
    if (not three_cues(a) or not p or not p.bend or p.limited or p.near_only
            or p.approach or edge_position(a,ref) is not True or len(a.marks)<3):
        return 0
    sign = {'L':-1,'R':1}.get(a.direction,0)
    if (not sign or p.corner not in (0,sign) or sign*p.proposal.correction_pct<4
            or not .15*ref.width <= sign*p.proposal.lateral_px <= RECOVERY_LIMIT*ref.width):
        return 0
    # The fourth dash can enter at the horizon. Anchor to the
    # reference row instead of shifting the entire chord one dash ahead.
    mid, far, tip = a.marks[:3]
    if not (mid[1]>=135 and 115<=far[1]<=135 and 105<=tip[1]<far[1]-5
            and sign*(tip[0]-far[0])>=9 and sign*(far[0]-mid[0])>=-3
            and sign*(mid[0]-ref.near)>0):
        return 0
    pairs = {y:(l,r) for l,r,y,ml,mr in a.boundaries if not ml and not mr}
    side = int(sign>0)
    for row in range(120,146,5):
        l,r = pairs.get(row,(None,None))
        if l is None or r is None or not (0<=l<ref.near<r<320):
            return 0
    inner = [pairs[y][side] for y in (145,135,125,120)]
    if (sign*(inner[0]-inner[1])<8 or sign*(inner[2]-inner[3])< -4
            or abs(sum(pairs[145])/2-p.road.near)>4
            or abs(mid[0]-p.road.near)>.08*ref.width):
        return 0
    return sign


def edge_path(a, ref, grid=None, *, previous=None, diagonal=0):
    """Require a coherent straight, not just one thresholded image pixel."""
    expected = {-1:'L', 0:'S', 1:'R'}[diagonal]
    if not three_cues(a) or a.direction!=expected or edge_position(a,ref) is not True:
        return None
    pairs = [(y,l,r) for l,r,y,ml,mr in a.boundaries
             if not ml and not mr and l is not None and r is not None and 115<=y<=160]
    if grid is not None and len(pairs)>=4 and min(row for row,_,_ in pairs)>130:
        # Recheck faint border fragments against the measured near pair.
        # Only a unique, current ink run can extend the fit.
        from .board_core import stripes
        ys,ls,rs = np.array(pairs).T
        m,b = np.polyfit(ys-145,np.column_stack((ls,rs)),1)
        ink_rows = stripes(grid())
        for l,r,y,ml,mr in a.boundaries:
            if y not in (125,130) or ml==mr:
                continue
            target = (m*(y-145)+b)[0 if ml else 1]
            ink = [x for x,q in ink_rows[(165-y)//5] if q>.4 and abs(x-target)<3]
            if len(ink)==1:
                pairs.append((y,ink[0] if ml else l,ink[0] if mr else r))
    if len({y for y,_,_ in pairs})<5:
        return None
    y,left,right = np.array(pairs,dtype=float).T
    if not np.isfinite([y,left,right]).all() or min(y)>130 or max(y)<145:
        return None
    if grid is not None and previous is not None:
        pairs = recheck_far_stripes(pairs,grid,previous)
        y,left,right = np.asarray(pairs,dtype=float).T
    widths = ref.width+(y-145)*(ref.width-ref.far_width)/30
    if max(abs((right-left)/widths-1))>.15:
        return None
    slopes,origins = np.polyfit(y-145,np.column_stack((left,right)),1)
    if np.max(abs(np.outer(y-145,slopes)+origins-np.column_stack((left,right))))>3:
        return None
    near = float(origins.mean())
    far = near-30*float(slopes.mean())
    # A dash can cross row 165 before the next dash becomes visible.
    # Keep its centroid only where the closest measured pair confirms it.
    ink = [(x,row) for x,row in a.marks if 110<=row<=165]
    for x,row in a.marks:
        if 165<row<=175 and any(
                not ml and not mr and l is not None and r is not None
                and abs(y-row)<=5 and l<x<r and abs(x-(l+r)/2)<=.05*ref.width
                for l,r,y,ml,mr in a.boundaries):
            ink.append((x,row))
    # At the bottom of the image the outer stripe can leave the grid
    # before the dash does. Project at most two scan steps, only while
    # continuing a verified, converging pair with two other visible marks.
    if (previous is not None and previous.left is not None and previous.right is not None
            and len(ink)>=2 and 12<=np.ptp([row for _,row in ink])<18
            and len(set(y))>=6 and min(y)<=125 and max(y)>=155
            and slopes[0]<0<slopes[1] and origins[0]<ref.near<origins[1]
            and np.max(abs(origins-[previous.left,previous.right]))<=4
            and (near-ref.near)*(previous.road.near-ref.near)>0
            and abs(near-ref.near)<=abs(previous.road.near-ref.near)):
        bottom = [(x,row) for x,row in a.marks if 165<row<=175]
        if len(bottom)==1 and bottom[0][1]-max(y)<=10:
            ink.extend(bottom)
    if len(ink)<2 or max(row for _,row in ink)-min(row for _,row in ink)<18:
        return None
    if not all(abs(x-near-(row-145)*slopes.mean())<.1*ref.width for x,row in ink):
        return None
    x = near-ref.near
    h = far-ref.far-x
    if abs(x)<=.08*ref.width or abs(h)>.16*ref.width or x*(x+h)<=0:
        return None
    if alignment_turn(ref,x,h)*x<0:
        return None
    if diagonal:
        # A straight seen obliquely has a slanted dash chord but two
        # straight projected borders. A diverging far edge vetoes launch.
        if (set(y)!=set(range(115,161,5)) or not slopes[0]<0<slopes[1]
                or np.max(abs(np.outer(y-145,slopes)+origins-np.column_stack((left,right))))>2
                or alignment_turn(ref,x,h)!=diagonal or diagonal*h<=0
                or len(ink)<3 or len(ink)!=len(a.marks)):
            return None
        for row in range(105,161,5):
            points = getattr(a,'edge_rows',{}).get(row,())
            if len(points)!=2 or not np.all(abs(points-origins-(row-145)*slopes)<=4):
                return None
        marks, depths = np.asarray(ink).T
        if (max(depths)<145 or min(depths)>125 or not np.all(np.diff(depths)<0)
                or not np.all(diagonal*np.diff(marks)>0)):
            return None
        m,b = np.polyfit(depths-145,marks,1)
        if (max(abs(marks-b-m*(depths-145)))>3 or diagonal*(b-ref.near)<=0
                or abs(m-slopes.mean())>.35):
            return None
    return PathEstimate(Road(near,far,float(origins[1]-origins[0]),ref.far_width),
                        Proposal(x,h,float(np.copysign(5.,x))),False,False,
                        *map(float,origins),drift=True)


class AppRaceLink(RaceLink):
    """Full app travel only on a confirmed live corner. No timed turn replay."""
    profile = 'APP RANGE'
    manual_drive = None
    steering_limit = 1.
    steering_codes = {i/8: 128 + round(i*(128 if i < 0 else 127)/8) for i in range(-8,9)}
    cruise = (138, 142, 146)

    def __init__(self, lane, *, seconds, board_core=None, align=False, edge_align=False,
                 anchor=False, direct=False, single_core=False, mobilcar=False, dash_core=False, **kwargs):
        if dash_core:
            if kwargs.get("physical") or mobilcar:
                raise ValueError("Dash policy is for memory-only comparisons")
            mobilcar = True
        if mobilcar:
            if anchor or direct or single_core or board_core or seconds==4 or edge_align or align:
                raise ValueError('Mobilcar requires its own app-range policy')
            anchor = direct = True
        if single_core:
            if anchor or direct or board_core or kwargs.get('physical') or seconds==4:
                raise ValueError('Single core requires a memory-only race.')
            board_core = False
        if direct and not anchor:
            raise ValueError('Direct control requires Anchor')
        if anchor:
            if seconds == 4 or board_core:
                raise ValueError('Anchor requires a regular app race.')
            from .anchor import Anchor, AnchorLimiter, DirectLimiter
            lane.anchor = Anchor(lane.reference, native=True) if mobilcar else Anchor(lane.reference)
            board_core = False
        if edge_align and (not align or seconds!=12):
            raise ValueError("Edge recovery requires short alignment mode")
        if align and seconds == 4:
            raise ValueError("Alignment requires lane keeping.")
        if board_core is None:
            board_core = not kwargs.get('physical', False)
        if board_core and kwargs.get('physical'):
            raise ValueError('Board core is under offline evaluation.')
        if seconds not in (4, 12, 60):
            raise ValueError('Expected speed check, curve or race.')
        lane.dash_core = self.dash_core = dash_core
        lane.mobilcar = self.mobilcar = mobilcar
        lane.single_core = self.single_core = single_core
        lane.direct = self.direct = direct
        lane.offline_pose = (single_core or direct) and not kwargs.get('physical', False)
        super().__init__(lane, **kwargs)
        self.limit_s = seconds
        self.sequence = self.sequence[:seconds*20] + [128]
        self.edge_align = lane.edge_align = edge_align
        lane.ground = bool(kwargs.get('physical', False))
        self.edge_start = None
        self.edge_samples = deque(maxlen=3)
        self.edge_deadline = 0.
        self.align = lane.align = align
        self.setup_slot = self.setup_frame = None
        self.setup_direction = 0
        self.recovery_start = self.recovery_side = None
        self.handoff_deadline = None
        self.full_count = 0
        self.full_frame = None
        self.launch_slots = 8
        self.speed_check = seconds == 4
        if not self.speed_check:
            lane.tracker = (BoardCore(lane.reference) if board_core else
                            Tracker(lane.reference, app_range=True, paint=True))
            if board_core:
                lane.launch = Tracker(lane.reference, app_range=True, paint=True)
            lane.observer.keep_grid = True
        self.renew_turn = False
        self.last_corner_frame = None
        self.pd = (BoardPD if board_core and not self.speed_check else RoadPD)(lane.reference)
        if anchor:
            self.pd = (DirectLimiter if direct else AnchorLimiter)(lane.reference)
        if single_core:
            from .single import SingleController
            self.pd = SingleController(lane.reference)
        if mobilcar:
            lane.observer.image_only = True
            lane.observer.keep_grid = False
        if self.speed_check:
            self.steering_codes = {0.:128}
            self.profile = 'SPEED CHECK'

    @staticmethod
    def supported(e, direction):
        return (not e['limited'] and e['bend'] and e['corner'] == direction
                and direction*e['correction_pct'] >= 4 and e['lane_age_ms'] < 100)

    @staticmethod
    def corner_target(e):
        base = min(8, max(2, round(abs(e['correction_pct'])/2)))
        # The median left byte at throttle >=146 in the reference capture
        # rounds from 31 to 32 (six of eight app steps).
        severity = e.get('severity',0.)
        if not np.isfinite(severity) or not 0<=severity<=1:
            raise ValueError('Invalid bend severity.')
        if e.get('preview_direction') and e['preview_direction']==e.get('corner'):
            return .25
        # Use more of the existing range on developing bends when the
        # near midpoint and heading agree. At 12 px the tangent already
        # triggers normal entry. Never double count it or boost inside drift.
        direction = e.get('corner', 0)
        if (direction and 4<=direction*e.get('heading_px',0)<12
                and direction*e.get('lateral_px',0)>=0):
            severity += .5*severity*(1-severity)
        target = max(base, 2+round(4*severity))/8
        if e.get('mobilcar'):
            # Limit lock as the near target crosses toward the outside of
            # the bend. Eight grid pixels remove two app steering steps.
            inside = max(0., -direction*e['lateral_px'])
            target = min(target, max(.25, round(8*(.625-inside/32))/8))
        return target

    def _packet(self, demand, expires_at):
        if self.manual_drive is not None:
            return self.manual_drive.packet(self,demand,expires_at)
        return super()._packet(demand,expires_at)

    def submit(self, demand, *, expires_at=None):
        if self.manual_drive is not None:
            # Centered idle between key presses does not terminate the session.
            from .transport import ReferenceTransport
            sent = ReferenceTransport.submit(self,demand,expires_at=expires_at)
            if demand.throttle or demand.steering:
                if self.pulse_at is None:
                    self.pulse_at = self.last_accepted_at
                self.active_packets += 1
            return sent
        before = self.accepted
        result = super().submit(demand, expires_at=expires_at)
        if self.accepted != before and (demand.throttle or demand.steering):
            if getattr(self.lane, 'anchor', None) is not None:
                self.lane.anchor.handoff = (self.last_accepted_at, demand.steering, self.last_packet[10])
            # The steering setup slot encodes neutral despite a drive request.
            if demand.throttle and self.last_packet[10] > 128:
                self.lane.launch = None
                self.lane.driving = True
            self.pd.accepted(self.last_accepted_at, demand.steering)
        return result

    def check_lane(self):
        if self.manual_drive is not None:
            # Optical flow is telemetry in Manual. Camera, preview and
            # recording continuity still determine the operator session.
            session, self.evidence = self.lane()
            return session
        session = super().check_lane()
        # A fresh motion sample may arrive between 20 Hz command slots.
        # Count it once during an active paired correction, never after expiry.
        if (session and session == self.started_session and self.edge_start is not None
                and self.evidence.get('edge_correction') and self.evidence.get('three_cues')
                and not self.evidence.get('single_edge') and self.recovery_start is None):
            now = self.clock()
            if now < self.edge_deadline:
                try:
                    self._edge_progress(self.evidence,now)
                except ValueError as exc:
                    self.evidence = dict(self.evidence,gate=str(exc))
                    return None
        return session

    def _border_deadline(self):
        if self.handoff_deadline is not None:
            return self.handoff_deadline
        if self.edge_start is not None and self.edge_start <= self.recovery_start:
            return self.edge_deadline
        return self.recovery_start + 1.

    def _edge_progress(self, e, now):
        # The one-second window may slide only on distinct, fresh images
        # with measured motion. Never extend from time or throttle alone.
        offset = e['lateral_px'] / self.lane.reference.width
        if not np.isfinite(offset) or abs(offset)>RECOVERY_LIMIT+1e-9:
            raise ValueError('Invalid recovery offset')
        if self.edge_start is None:
            if not e.get('alignment') or offset*e['alignment'] <= 0:
                raise ValueError('Unconfirmed edge correction')
            self.edge_start = now
            self.edge_deadline = now+1.
            self.edge_sign = e['alignment']
            self.edge_best = self.edge_anchor = abs(offset)
            self.edge_samples.clear()
        if offset*self.edge_sign <= 0 or e.get('alignment',0)*self.edge_sign < 0:
            raise ValueError('Edge correction direction changed')
        if abs(offset)>self.edge_best+.02:
            raise ValueError('Edge deviation worsening')
        seq = e['frame_sequence']
        if self.edge_samples and seq<=self.edge_samples[-1][0]:
            e['edge_remaining_ms'] = round((self.edge_deadline-now)*1000)
            return
        if not 0<=e['lane_age_ms']<100:
            self.edge_samples.clear()
            return
        self.edge_samples.append((seq,now,abs(offset)))
        motion = e.get('progress_age_ms')
        if (len(self.edge_samples)==3 and now-self.edge_samples[0][1]<=.2
                and motion is not None and 0<=motion<=150 and motion/1000<now-self.edge_start):
            median = sorted(x[2] for x in self.edge_samples)[1]
            self.edge_best = min(self.edge_best,median)
            if max(median,abs(offset)) <= self.edge_anchor-.015:
                self.edge_anchor = median
                self.edge_deadline = min(self.edge_start+RECOVERY_MAX_S,max(self.edge_deadline,now+.55))
        e['edge_remaining_ms'] = round((self.edge_deadline-now)*1000)

    def _check_recovery(self, e):
        if self.edge_align:
            now = self.clock()
            if self.recovery_start is not None and now >= self._border_deadline():
                raise ValueError('Edge correction timeout' if self.edge_start is not None else 'Missing border not reacquired')
            if self.edge_start is not None and now >= self.edge_deadline:
                raise ValueError('Edge correction timeout')
            if e.get('edge_correction'):
                self.full_count = 0
                self._edge_progress(e,now)
            elif self.edge_start is not None:
                if (not (e.get('three_cues') or e.get('single_edge')) or e.get('limited')
                        or abs(e['lateral_px'])>TRACK_LIMIT*self.lane.reference.width):
                    raise ValueError('Edge support lost')
                if self.recovery_start is not None and self.handoff_deadline is None:
                    self.handoff_deadline = min(now+1.,self.recovery_start+RECOVERY_MAX_S)
                self.edge_start = None
                e['alignment_phase'] = 'tracking'
        side = e.get('single_edge')
        if self.recovery_start is not None and self.clock() >= self._border_deadline():
            raise ValueError('Missing border not reacquired')
        if side:
            if self.recovery_start is None:
                if not e.get('alignment'):
                    raise ValueError('No confirmed two-cue heading')
                self.recovery_start, self.recovery_side = self.clock(), side
            if side != self.recovery_side:
                raise ValueError('Visible edge changed during alignment')
            self.full_count = 0
        elif self.recovery_start is not None:
            if not e.get('three_cues'):
                raise ValueError('Alignment evidence lost')
            if self.full_frame != e['frame_sequence']:
                self.full_count += 1
                self.full_frame = e['frame_sequence']
            if self.full_count >= 2 and not e.get('edge_correction'):
                self.edge_start = None
                self.recovery_start = self.recovery_side = self.handoff_deadline = None
        if self.recovery_start is not None:
            e.setdefault('alignment_phase','recovering border')

    def correction(self):
        i, e = self.active_packets, self.evidence
        if self.dash_core:
            if e.get('edge_correction'):
                if self.edge_start is not None and self.clock() >= self.edge_deadline:
                    raise ValueError('Edge correction timeout')
                self._edge_progress(e,self.clock())
            elif self.edge_start is not None:
                if abs(e['lateral_px'])>TRACK_LIMIT*self.lane.reference.width or e['limited']:
                    raise ValueError('Edge support lost')
                self.edge_start = None
        if self.align:
            self._check_recovery(e)
        self.renew_turn = self.corner_supported = False
        if self.speed_check:
            if e['limited'] or e['bend'] or abs(e['correction_pct']) >= 4:
                raise ValueError('Speed check requires a clear aligned straight')
            turn = 0.
            drive = 146 if i < 32 else 142 if i < 56 else 138
        else:
            corner = e['corner']
            supported = corner and self.supported(e, corner) and not e.get('near_only')
            cap = self.corner_target(e) if supported else 0.
            direction = e.get('alignment', 0) if self.align else 0
            if self.align and not i and (not e.get('alignment_visible') or e.get('diagonal') != direction):
                raise ValueError('Wait for confirmed straight orientation')
            if self.setup_frame is not None:
                if (e['frame_sequence'] <= self.setup_frame or e['limited']
                        or e.get('near_only') or not e.get('alignment_visible')
                        or e.get('diagonal',0)*self.setup_direction<0
                        or (self.setup_slot==0 and not self.lane.aligned(e))):
                    raise ValueError('Alignment requires a new confident frame')
                self.setup_frame = None
            # A developing bend can make the near center point opposite
            # the tangent. Do not start a new straight correction into it.
            if (self.align and e['bend'] and not corner and not e.get('preview_direction')
                    and e['correction_pct']*e['heading_px'] < 0):
                e['tracking_pct'] = e['correction_pct']
                e['correction_pct'] = 0.
            if direction and not i:
                # Two distinct, current images have already agreed before Start.
                self.pd.pending = direction
            turn = self.pd.sample(e, self.clock(), self.history, cap)
            if e.get('anchor_drive'):
                # Direct mode maps a confirmed bend before limiting. The
                # envelope may reduce the result but never reverse a veto.
                requested = round((e['anchor_wheel']-50)*8/50)/8
                if self.mobilcar and not supported and abs(e['correction_pct']) < 4:
                    requested = 0.
                if self.direct and not self.mobilcar and supported and e.get('direct_path') and requested*corner>0:
                    requested = corner*cap
                turn = (np.sign(turn)*min(abs(turn),abs(requested))
                        if requested*turn>0 else 0.)
                turn = float(turn)
            if direction and not i and direction*turn <= 0:
                raise ValueError('Align vehicle before Start')
            if supported:
                self.corner_supported = True
                self.renew_turn = e['frame_sequence'] != self.last_corner_frame
                self.last_corner_frame = e['frame_sequence']
            if self.single_core:
                drive = self.pd.throttle(e)
            else:
                drive = (138 if e['limited'] or e.get('near_only') else
                         142 if e['bend'] and not supported else 146)
            if self.mobilcar:
                drive = e['anchor_drive']
                if drive not in self.cruise:
                    raise ValueError('Missing ASG drive permission')
            elif e.get('anchor_drive'):
                drive = min(drive,e['anchor_drive'])
        if i >= self.launch_slots:
            self.sequence[i] = drive
        # Let a started propulsion ramp finish without repeated interruptions.
        # PD still cycles steering and centering on fresh frames throughout.
        if (self.align and direction*turn > 0 and not cap
                and (not self.edge_align or not i or e.get('edge_correction'))
                and (self.setup_slot is None or i >= self.launch_slots)
                and (not self.history or not self.history[-1])):
            # Insert a steering-only slot. Never skip a launch ramp value
            # or extend the trial. Re-evaluate on the next fresh image.
            if i < self.launch_slots:
                self.sequence.insert(i, 128)
                self.sequence.pop(-2)
                self.launch_slots += 1
            else:
                self.sequence[i] = 128
            self.setup_slot, self.setup_frame = i, e['frame_sequence']
            self.setup_direction = direction
            e['alignment_phase'] = 'steer only'
        self.authorized = (i, turn, e)
        return turn

    def _drive_byte(self, demand, index):
        if self.align and index == self.setup_slot:
            if (demand.throttle != 0 or not 0 < abs(demand.steering) <= .25
                    or self.evidence.get('alignment', 0)*demand.steering <= 0
                    or self.sequence[index] != 128):
                raise PermissionError('Invalid steering-only alignment slot')
            return 128
        return super()._drive_byte(demand, index)

    def _check_steering(self, steering):
        e = self.evidence
        if self.edge_start is not None and (self.clock() >= self.edge_deadline
                or not e.get('edge_correction') or abs(steering)>.25):
            raise PermissionError('Edge correction expired')
        if self.recovery_start is not None:
            if (self.clock() >= self._border_deadline() or
                    (not e.get('three_cues') and e.get('single_edge') != self.recovery_side)):
                raise PermissionError('Two-cue support expired')
        if self.align and self.active_packets == self.setup_slot and e.get('alignment',0)*steering <= 0:
            raise PermissionError('Alignment no longer supported')
        if e.get('near_only'):
            if steering or self.sequence[self.active_packets] > 138:
                raise PermissionError('Near-only support requires centered slow travel.')
            return
        if steering and steering*e['correction_pct'] < .5:
            raise PermissionError('Steering no longer supported.')
        if self.speed_check and (steering or e['limited'] or e['bend'] or abs(e['correction_pct']) >= 4):
            raise PermissionError('Speed check lost straight support.')
        if not steering:
            return
        if abs(steering)>.125 and not e['bend'] and not e.get('drift'):
            raise PermissionError('Straight drift support expired.')
        if e['limited'] or e['lane_age_ms'] >= 100:
            raise PermissionError('Missing fresh steering evidence.')
        if self.corner_supported or abs(steering) > .25 or (len(self.history)>=3 and all(self.history[-3:])):
            if not self.supported(e, 1 if steering > 0 else -1):
                raise PermissionError('Corner support expired.')
            if abs(steering)>self.corner_target(e):
                raise PermissionError('Bend no longer supports this steering level.')

    def combined(self, demand):
        drive = self.sequence[self.active_packets] if demand.throttle else 128
        if demand.throttle and self.active_packets >= 8 and drive not in self.cruise:
            raise ValueError('Unexpected app cruise.')
        return app_packet(app_steering(demand.steering), drive)


class SteeringCalibration(RaceLink):
    """One scheduled left pulse on a clear straight, never an autonomous correction."""
    profile = 'STEERING CALIBRATION'
    autonomous_turns = False
    start_slot = 20

    def __init__(self, lane, *, pulse_ms, **kwargs):
        if type(pulse_ms) is not int or pulse_ms not in STEERING_PULSE_MS:
            raise ValueError(f'Expected one of {STEERING_PULSE_MS} ms.')
        super().__init__(lane, seconds=6, **kwargs)
        self.pulse_ms = pulse_ms
        self.max_turn_slots = pulse_ms // 50
        self.limit_s = 2
        self.sequence = IPHONE_THROTTLE[:-1] + (138,) * 32 + (128,)

    @property
    def mode(self):
        return 'CALIBRATION / UDP' if self.physical else 'CALIBRATION / DRY RUN'

    def check_lane(self):
        # Keep camera continuity, recording and optical progress without alignment.
        return SlowStraightTransport.check_lane(self)

    def scheduled_turn(self, index):
        return -.25 if 0 <= index-self.start_slot < self.pulse_ms // 50 else 0.

    def correction(self):
        turn = self.scheduled_turn(self.active_packets)
        self.authorized = (self.active_packets, turn, self.evidence)
        return turn

    def _check_steering(self, steering):
        # Recheck the scheduled slots at serialization after the live camera gate.
        if steering != self.scheduled_turn(self.active_packets):
            raise PermissionError('Outside steering calibration schedule.')


class LeftArc(SteeringCalibration):
    """One open-loop arc. Keep a centered refresh between bounded turns."""
    profile = 'LEFT ARC'
    autonomous_turns = True  # Also apply the independent 500 ms steering deadline.

    def __init__(self, lane, *, steering_limit=.25, seconds=6, **kwargs):
        if type(seconds) is not int or seconds not in (6, 12, 20) or (seconds != 6 and steering_limit != .375):
            raise ValueError('The extended arc requires 37.5% steering.')
        if steering_limit not in (.25, .375):
            raise ValueError('Left arc requires 25% or 37.5% steering.')
        RaceLink.__init__(self, lane, seconds=6, **kwargs)
        self.limit_s = seconds
        self.cycles = (seconds - 1) * 2
        self.steering_limit = steering_limit
        self.steering_codes = {-steering_limit: 104 if steering_limit == .375 else 112, 0.: 128}
        self.pulse_ms = 450
        self.max_turn_slots = 9
        self.sequence = IPHONE_THROTTLE[:-1] + (138,) * (seconds * 20 - 8) + (128,)

    @property
    def mode(self):
        return 'LEFT ARC / UDP' if self.physical else 'LEFT ARC / DRY RUN'

    def scheduled_turn(self, index):
        slot = index - self.start_slot
        return -self.steering_limit if 0 <= slot < self.cycles * 10 and slot % 10 < 9 else 0.


class MeasuredArc(LeftArc):
    """One four-second measurement using actual app-range race bytes."""
    profile = 'MEASURE LEFT'
    cruise = (146,)

    def __init__(self, lane, **kwargs):
        super().__init__(lane, steering_limit=.375, **kwargs)
        self.limit_s = 4
        self.cycles = 6
        self.steering_codes = {-.375: 80, 0.: 128}
        self.sequence = IPHONE_THROTTLE[:-1] + (146,) * 72 + (128,)

    @property
    def mode(self):
        return 'MEASURE LEFT / UDP' if self.physical else 'MEASURE LEFT / DRY RUN'

    def combined(self, demand):
        if not demand.throttle:
            return app_packet(128,128)
        i = self.active_packets
        drive = IPHONE_THROTTLE[i] if i < 8 else 146
        if i >= 80 or self.sequence[i] != drive:
            raise ValueError('Unexpected measurement drive slot')
        return app_packet(app_steering(demand.steering),drive)


@dataclass(frozen=True)
class RaceFrame(LaneFrame):
    estimate: PathEstimate | None
    marker: int | None
    anchor_result: object = None
    diagonal: int = 0
    confirmed_diagonal: int = 0
    alignment_visible: bool = False
    single_edge: str | None = None
    edge_correction: bool = False
    paired_handoff: bool = False
    oblique_straight: bool = False
    manual: bool = False
    arc: Arc | None = None
    has_cues: bool = False
    offset_drift: bool = False
    direct_path: bool = False
    bend_trace: object = None
    bend_pose: object = None

    @property
    def road_direction(self):
        if self.bend_trace:
            return 'L' if self.bend_trace.sign < 0 else 'R'
        return getattr(self.analysis, 'direction', None)


class RaceVision(LaneVision):
    offline_pose = False
    single_core = False
    mobilcar = False
    dash_core = False
    direct = False
    anchor = None
    manual = False

    def measured_straight(self, analysis, road):
        depths = set()
        for left, right, y, ml, mr in analysis.boundaries:
            if ml or mr or not 115 <= y <= 155:
                continue
            expected = self.reference.width+(y-145)*(self.reference.width-self.reference.far_width)/30
            if (left is None or right is None or not 0 <= left < self.reference.x(y) < right < 320
                    or not .75*expected <= right-left <= 1.3*expected
                    or abs((left+right)/2-road.x(y)) > .08*expected):
                return False
            depths.add(y)
        return len(depths)>=4 and 145 in depths and min(depths)<=125

    def tracked_corridor(self, analysis, candidate, prior):
        """Confirm a continuous, measured corridor before considering inferred rails."""
        if (not candidate or not prior or prior.problem or not prior.road
                or prior.state!='VALID' or prior.paired_handoff
                or prior.single_edge or prior.edge_correction or not analysis
                or analysis.status != 'VALID' or analysis.conflict or analysis.direction != 'S'
                or abs(candidate.proposal.lateral_px)>TRACK_LIMIT*self.reference.width
                or abs(candidate.road.near-prior.road.near)>6
                or abs(candidate.road.far-prior.road.far)>9):
            return None
        rows = {y:(l,r) for l,r,y,ml,mr in analysis.boundaries if not ml and not mr}
        for y in (145,140,135,130,125):
            l,r = rows.get(y,(None,None))
            x = candidate.road.x(y)
            if (l is None or r is None or not 0<=l<self.reference.x(y)<r<320
                    or not l<x<r or abs((r+l)/2-x)>.10*(r-l)):
                return None
            width = candidate.road.width+(y-145)*(candidate.road.width-candidate.road.far_width)/30
            if not .85*width<=r-l<=1.15*width:
                return None
        left,right = rows[145]
        if abs((left+right)/2-self.reference.near)>TRACK_LIMIT*(right-left):
            return None
        return left,right

    def launch_straight(self, analysis, decision, *, midpoint_bias=False):
        """Use Anchor's driving target when measured rails and dashes corroborate it."""
        ref = self.reference
        if (not decision or decision.tier != 0 or not three_cues(analysis)
                or analysis.direction != 'S' or edge_position(analysis,ref) is not True):
            return None
        pose = decision.estimate(ref,None)
        if (not pose or pose.bend or abs(pose.proposal.lateral_px) > .08*ref.width
                or abs(pose.proposal.heading_px) > .16*ref.width
                or not self.measured_straight(analysis,pose.road)):
            return None
        rows = {y:(l,r) for l,r,y,ml,mr in analysis.boundaries
                if not ml and not mr and l is not None and r is not None}
        if not all(y in rows for y in (115,125,135,140,145,150)):
            return None
        left,right = rows[145]
        if not .76*ref.width <= right-left <= 1.30*ref.width:
            return None
        if midpoint_bias:
            if len(analysis.marks)<3:
                return None
        elif right-left <= 1.28*ref.width:
            return None
        for y,(l,r) in rows.items():
            if 115 <= y <= 150:
                width = pose.road.width+(y-145)*(pose.road.width-pose.road.far_width)/30
                if abs(r-l-width)> .05*width:
                    return None
        marks = analysis.marks
        if (max(y for x,y in marks)-min(y for x,y in marks)<20
                or any(abs(x-pose.road.x(y))>5 for x,y in marks)):
            return None
        return replace(pose,left=left,right=right)

    def continuous(self, prior, obs, count):
        if super().continuous(prior, obs, count):
            return True
        # A latest-frame reader can skip a single capture. Never bridge
        # startup, repeated gaps, a turn, recovery or untrusted evidence.
        if (self.anchor is None or not self.driving or self.manual or count < MIN_FRAMES
                or obs.sequence != prior.sequence+2 or obs.received-prior.received >= .1
                or not 0 <= self.clock()-obs.received < .1
                or obs.received-getattr(self, '_last_skip', -1e9) < .25):
            return False
        for frame in (prior, obs):
            p = frame.estimate
            if (frame.problem or frame.state != 'VALID' or not frame.has_cues
                    or frame.edge_correction or frame.single_edge or frame.paired_handoff
                    or not p or p.bend or p.limited or p.near_only or p.corner or p.approach
                    or not frame.anchor_result or frame.anchor_result.drive == 128
                    or frame.anchor_result.tier > 1
                    or edge_position(frame.analysis, self.reference) is not True):
                return False
        if abs(prior.road.near-obs.road.near)>5 or abs(prior.road.far-obs.road.far)>8:
            return False
        self._last_skip = obs.received
        return True

    def gate_reason(self, obs):
        if getattr(obs, 'manual', False) != self.manual:
            return 'waiting for new driver mode'
        if self.manual:
            # Keep the original perception reason in the recording.
            if obs.image is None or obs.state == 'STALE':
                return 'camera lost or stale'
            return self.ready_reason
        return self.reason(obs)

    align = edge_align = ground = driving = False
    progress_columns = slice(240,400)

    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.tracker = Tracker(self.reference)
        self.curve_trace = CurveTrace()
        self.launch = None
        self.detector = cv2.aruco.ArucoDetector(dictionary())
        self.counter = LapCounter()
        self.recent = deque(maxlen=10)
        self.segments = deque(maxlen=10)
        self.slow_sample = None

    @staticmethod
    def turning_progress(flow, background, direction):
        """Remove only a coherent horizontal pan. Keep the forward tests."""
        if flow is None or background is None or direction not in (-1,1):
            return False
        pan, vertical = np.median(background,axis=0)
        if (not 6 <= -direction*pan <= 30
                or np.mean(abs(background[:,0]-pan)<4)<.6
                or np.median(flow[:,1])-vertical < .45):
            return False
        corrected = flow.copy()
        corrected[:,0] -= pan
        return LaneVision.forward_flow(corrected)

    @staticmethod
    def bend_flow(flow, trace):
        """Test downward flow in coordinates relative to the painted tangent."""
        if flow is None or not trace or len(flow)<6:
            return False
        # Both components are measured in the 640x360 camera crop. The
        # grid spans 320x180 pixels over its bottom 252 rows.
        slope = (trace.center-trace.dash)*2/28
        if not .6<=abs(slope)<=4 or trace.sign*np.median(flow[:,0])>=0:
            return False
        if (not np.isfinite(flow).all() or np.median(flow[:,1])<1
                or np.mean(flow[:,1]>.2)<.7 or np.ptp(np.percentile(flow[:,1],[10,90]))<.5):
            return False
        local = flow.copy()
        local[:,0] -= slope*local[:,1]
        return LaneVision.forward_flow(local)

    def update_progress(self, obs):
        """Check overlapping short windows without extending the stall timer."""
        _, epoch, count = self.latest
        if not count or (self.recent and self.recent[-1][0] != epoch):
            self.recent.clear()
            self.segments.clear()
            self.slow_sample = None
            self.progress = None
        if not count:
            return
        now = obs.received
        while self.recent and now-self.recent[0][1] > AGE_S:
            self.recent.popleft()
        # Same road crop and scale as SlowVision, on each fresh frame.
        small = cv2.resize(obs.image, (640,360), interpolation=cv2.INTER_AREA)
        road = cv2.cvtColor(small[245:355,self.progress_columns], cv2.COLOR_RGB2GRAY)
        background = cv2.cvtColor(small[:210,100:540], cv2.COLOR_RGB2GRAY)
        if self.tracker.app_range and self.recent:
            # At high yaw the displacement over 150 ms can exceed the
            # optical-flow search window. Require every short step over
            # the SAME interval to independently show forward progress.
            _,start,prior,_ = self.recent[-1]
            step_flow = self.road_flow(prior,road)
            moving = self.forward_flow(step_flow)
            if (not moving and self.mobilcar and obs.estimate and obs.estimate.corner
                    and obs.estimate.corner*obs.proposal.heading_px>10 and not obs.problem):
                # Express the same forward-flow check in the ASG tangent frame.
                tangent = SimpleNamespace(center=obs.road.near, dash=obs.road.x(125),
                                          sign=obs.estimate.corner)
                moving = self.bend_flow(step_flow,tangent)
            if (not moving and self.offline_pose and obs.bend_trace and obs.estimate
                    and obs.estimate.corner==obs.bend_trace.sign and not obs.problem
                    and not obs.single_edge and not obs.edge_correction):
                moving = self.bend_flow(step_flow,obs.bend_trace)
            self.segments.append((start,moving))
        if self.recent and now-self.recent[0][1] >= (.12 if self.edge_align else .15):
            flow = self.road_flow(self.recent[0][2], road)
            advancing = self.forward_flow(flow)
            estimate = getattr(obs, 'estimate', None)
            if now-self.recent[0][1] < .15:
                # Irregular delivery can leave no sample at 150–200 ms.
                # A shorter baseline needs strong flow relative to the background.
                if (self.edge_align and advancing and estimate and not estimate.limited
                        and np.median(flow[:,1])>=1.5):
                    upper = self.road_flow(self.recent[0][3],background)
                    if (upper is not None
                            and np.mean(abs(upper[:,1]-np.median(upper[:,1]))<2)>=.6
                            and np.mean(flow[:,1]-np.median(upper[:,1])>=1.5)>=.6):
                        self.progress = epoch, now
                        self.slow_sample = (epoch,now,False)
                self.recent.append((epoch,now,road,background))
                return
            if (not advancing and flow is not None and estimate and estimate.corner
                    and estimate.bend and not estimate.limited):
                upper = self.road_flow(self.recent[0][3],background)
                advancing = self.turning_progress(flow,upper,estimate.corner)
            if not advancing and self.tracker.app_range and estimate and not estimate.limited:
                steps = [ok for start,ok in self.segments if start>=self.recent[0][1]]
                advancing = len(steps)>=3 and all(steps)
            if advancing:
                self.progress = epoch, now
                self.slow_sample = (epoch, now, bool(flow is not None and np.median(flow[:,1]) < 1.))
        self.recent.append((epoch, now, road, background))

    def publish(self, obs):
        if self.mobilcar:
            from .mobilcar import publish
            return publish(self, obs)
        decision = None
        clear = (self.anchor is not None and obs.state == 'VALID' and obs.analysis is not None
                 and obs.analysis.direction == 'S' and three_cues(obs.analysis)
                 and edge_position(obs.analysis,self.reference) is True)
        if self.anchor is not None:
            if self.manual or obs.image is None or obs.state == 'STALE':
                self.anchor.last = None
            else:
                if (self.anchor.last is None or
                        (self.latest and self.latest[0].attempt != obs.attempt)):
                    self.anchor.reset()
                decision = self.anchor.step(obs.image,obs.received,self.driving,straight=clear)
        if self.latest and self.latest[0].attempt != obs.attempt:
            self.curve_trace = CurveTrace()
            if isinstance(self.tracker, BoardCore):
                self.tracker.reset()
                if self.launch is not None:
                    self.launch = Tracker(self.reference, app_range=True, paint=True)
            else:
                self.tracker = Tracker(self.reference, app_range=self.tracker.app_range,
                                       paint=self.tracker.paint)
        def current_grid():
            if obs.grid is not None:
                return obs.grid
            x,y,w,h = self.observer.calibration.region(obs.image)
            return cv2.resize(obs.image[y:y+h,x:x+w], (320,180), interpolation=cv2.INTER_AREA)

        if self.single_core and not self.manual:
            from .single import publish
            return publish(self,obs,current_grid)

        # Compute the primary path once. A measured straight needs neither
        # the legacy steering solution nor secondary curve searches.
        prior = self.latest[0] if self.latest else None
        previous = (prior.anchor_result if prior and prior.attempt == obs.attempt
                    and prior.sequence < obs.sequence and 0 < obs.received-prior.received < .1
                    else None)
        candidate = decision.estimate(self.reference, previous) if decision and self.driving else None
        rails = (self.tracked_corridor(obs.analysis,candidate,prior)
                 if candidate and previous and previous.road and previous.drive>128
                 and decision.tier==0 and previous.tier==0 and obs.state=='VALID'
                 and not self.manual else None)
        if rails and not candidate.bend and not candidate.proposal.correction_pct:
            # Let the normal PD confirmation start as the car drifts, before
            # the centered-target dead band consumes another camera delay.
            x = candidate.proposal.lateral_px
            sign = 1 if x>0 else -1
            old = sign*(previous.road.near-self.reference.near)
            if (sign*x >= .03*self.reference.width and 0 < old < sign*x
                    and sign*(sum(rails)/2-self.reference.near)>0
                    and sign*(candidate.road.far-self.reference.far)>0
                    and sign*(decision.wheel-50)>=3.125 and sign*(previous.wheel-50)>0):
                candidate = replace(candidate,proposal=replace(candidate.proposal,correction_pct=4.*sign))
        trace_now = pose = None
        if self.direct and self.driving and not self.manual and decision:
            from .anchor import direct_path, trace_bend, bend_position, bend_recovery
            trace_now = trace_bend(obs.analysis,self.reference,current_grid)
            if self.offline_pose:
                pose = bend_position(obs.analysis,self.reference,trace_now,current_grid)
            analysis = obs.analysis
            if (trace_now and previous and trace_now.follows(prior.bend_trace)
                    and candidate and candidate.corner==trace_now.sign
                    and abs(candidate.road.near-trace_now.center)<=12):
                analysis = replace(analysis,direction='L' if trace_now.sign<0 else 'R')
            path = direct_path(analysis,self.reference,candidate,decision,previous)
            if path:
                self._publish_path(obs,path,decision,'',direct=True,trace_now=trace_now,pose=pose)
                return
        fast = bool(clear and candidate and not candidate.bend and not self.manual
                    and abs(candidate.proposal.lateral_px) < .08*self.reference.width
                    and abs(candidate.proposal.heading_px) < .16*self.reference.width
                    and not (prior and (prior.single_edge or prior.edge_correction))
                    and self.measured_straight(obs.analysis,candidate.road))
        if fast:
            p = candidate
        else:
            p = self.tracker.update(obs.analysis,obs.received,
                                    current_grid if obs.image is not None else None)
            if clear and not self.driving and not self.manual:
                if p is None:
                    p = self.launch_straight(obs.analysis,decision)
                elif (not (p.bend or p.corner or p.approach or p.limited or p.near_only)
                      and .08*self.reference.width < abs(p.proposal.lateral_px) <= .11*self.reference.width
                      and abs(p.proposal.heading_px) <= .16*self.reference.width):
                    # The painted dashes can be offset from the midpoint.
                    # Require both the measured corridor and the center trace
                    # to pass the same checks as the in-motion Anchor path.
                    p = self.launch_straight(obs.analysis,decision,midpoint_bias=True) or p
        # Keep the original clear-straight launch interlock. A distant bend
        # in the new preview is not a measurement of the launch pose.
        launch = self.launch
        if launch is not None:
            launch_pose = launch.update(obs.analysis, obs.received,
                                 current_grid if obs.image is not None else None)
            if (p and abs(p.proposal.lateral_px) <= .08*self.reference.width
                    and abs(p.proposal.heading_px) <= .16*self.reference.width):
                p = launch_pose
            else:
                p = None
        single = None
        fit_limit = RECOVERY_LIMIT if self.edge_align else TRACK_LIMIT
        if (self.align and obs.analysis and obs.analysis.status=='PARTIAL'
                and not getattr(self.tracker,'rejection','')
                and (p is None or (not p.bend and not p.corner and not p.approach
                                   and abs(p.proposal.lateral_px)<=fit_limit*self.reference.width+1e-9))):
            paired_fit = two_cue_path(obs.analysis,self.reference,limit=fit_limit)
            if paired_fit is not None and (p is None or abs(p.road.near-paired_fit.road.near)<.08*self.reference.width):
                p = paired_fit
                single = 'left' if p.left is not None else 'right'
        outside = self.edge_align and edge_position(obs.analysis,self.reference) is False
        edge = None
        # Recovery may start before the normal launch pose. Require the
        # measured near border and center strokes to agree at both depths.
        if (self.edge_align and single and not outside
                and .08*self.reference.width < abs(p.proposal.lateral_px) <= RECOVERY_LIMIT*self.reference.width+1e-9):
            fit = two_cue_path(obs.analysis,self.reference,bottom=True)
            if not fit and not self.driving and obs.grid is not None:
                measured = refit_edge(obs.grid,p.road,single,self.reference,launch=True)
                if measured and abs(measured.road.near-p.road.near)<=3:
                    fit = measured
            side = 0 if single=='left' else 1
            if fit and any(row[2]==145 and not row[3+side] and row[side] is not None
                           and np.isfinite(row[side]) for row in obs.analysis.boundaries):
                p = edge = fit
        if (self.edge_align and not self.ground and not single and obs.analysis
                and not getattr(self.tracker,'rejection','') and obs.analysis.status=='PARTIAL'
                and (p is None or not (p.bend or p.corner or p.approach or p.limited))):
            bottom = two_cue_path(obs.analysis,self.reference,bottom=True)
            if bottom and (p is None or abs(p.road.near-bottom.road.near)<.08*self.reference.width):
                single = 'left' if bottom.left is not None else 'right'
                p = edge = bottom
                outside = False
        if self.edge_align and p and not outside and not single and not edge:
            p = centered_straight(obs.analysis,self.reference,p) or p
        retry_partial = p is None and obs.state=='PARTIAL'
        oblique = False
        # Resolve a diagonal only before launch or within the same
        # correction. Never override an approaching or established road turn.
        if (self.edge_align and not outside and not single and p and p.bend
                and p.corner and not (p.approach or p.limited or p.near_only or p.severity)
                and (not self.driving or (prior and not prior.problem
                     and (prior.edge_correction or prior.oblique_straight)
                     and prior.diagonal == p.corner
                     and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                     and 0<obs.received-prior.received<.1))):
            fit = edge_path(obs.analysis,self.reference,diagonal=p.corner)
            if fit and abs(fit.road.near-p.road.near)<=3:
                p = edge = fit
                # Tracking below 22% ends the recovery budget, not the
                # geometric classification. Recheck every new image.
                oblique = True
        tracking = (self.driving and p and abs(p.proposal.lateral_px)<=TRACK_LIMIT*self.reference.width)
        if (self.edge_align and not edge and not outside and not single and not tracking
                and (not p or not (p.bend or p.corner or p.approach or p.limited))):
            prior_edge = None
            # The same stripe swap can occur while armed but still neutral.
            # Require a confirmed pose before rechecking a stationary frame.
            if (prior and (self.driving or prior.confirmed_diagonal)
                    and prior.edge_correction and not prior.single_edge
                    and not prior.problem and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                    and 0<obs.received-prior.received<.1):
                prior_edge = prior.estimate
            grid = current_grid if obs.image is not None else None
            edge = edge_path(obs.analysis,self.reference,grid)
            if edge is None and prior_edge and grid:
                edge = edge_path(obs.analysis,self.reference,grid,previous=prior_edge)
            if edge and p and abs(edge.road.near-p.road.near)>.08*self.reference.width:
                edge = None
                p = None
            if edge:
                p = edge
        paired = False
        if (self.edge_align and retry_partial and not outside and not edge
                and not getattr(self.tracker,'rejection','')
                and (not self.driving or (prior and prior.edge_correction and not prior.problem
                     and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                     and 0<obs.received-prior.received<.1))):
            fit = clipped_straight(obs.analysis,self.reference)
            if fit:
                p = edge = fit
                paired = True
        # Retry from fresh pixels on every missed frame, including the
        # armed wait. No timer, command or frame is replayed by this search.
        lost_pair = (self.driving and prior and prior.paired_handoff and single
                     and p and abs(p.proposal.lateral_px)>TRACK_LIMIT*self.reference.width)
        if (self.edge_align and not outside and not edge and obs.grid is not None
                and (retry_partial or lost_pair) and not getattr(self.tracker,'rejection','')):
            recent = (prior and prior.road and prior.edge_correction and not prior.problem
                      and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                      and 0<obs.received-prior.received<.1)
            # Before launch the search can start afresh. During motion
            # require uninterrupted support from the same camera session.
            if recent or not self.driving:
                fit = reacquire_pair(obs.analysis,obs.grid,prior.road if recent else None,
                                     self.reference,recovery=True)
                if fit and (not p or abs(fit.road.near-p.road.near)<=3):
                    p = edge = fit
                    single = None
                    paired = True
        previous_trace = None
        if (self.driving and self.edge_align and prior and prior.road and not prior.problem
                and not prior.edge_correction and three_cues(prior.analysis)
                and not (prior.estimate.bend or prior.estimate.limited or prior.estimate.approach)):
            from .paint_path import dash_trace
            previous_trace = dash_trace(prior.analysis)
        if (self.driving and self.edge_align and not outside and not edge and prior
                and (prior.single_edge or prior.paired_handoff or previous_trace) and not prior.problem
                and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                and 0<obs.received-prior.received<.1 and obs.grid is not None
                and not getattr(self.tracker,'rejection','') and (p is None or single)
                and abs(prior.proposal.lateral_px)<=TRACK_LIMIT*self.reference.width):
            fit = reacquire_pair(obs.analysis,obs.grid,prior.road,self.reference,previous_trace=previous_trace)
            if fit:
                p, single, paired = fit, None, True
        if (self.driving and self.edge_align and not outside and not edge and not paired
                and prior and (prior.single_edge or lost_pair) and not prior.problem
                and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                and 0<obs.received-prior.received<.1 and obs.grid is not None
                and obs.state in ('PARTIAL','INVALID') and not getattr(self.tracker,'rejection','')
                and (obs.analysis is None or (not obs.analysis.conflict and obs.analysis.direction=='S'))
                and (p is None or not (p.bend or p.corner or p.approach or p.limited))):
            side = prior.single_edge or single
            fit = refit_edge(obs.grid,prior.road,side,self.reference)
            if (fit and abs(fit.road.near-prior.road.near)<=6
                    and (not p or abs(fit.road.near-p.road.near)<=6)
                    and (not single or single==side)):
                p = edge = fit
                single = side
        if self.driving and edge and abs(p.proposal.lateral_px)<=TRACK_LIMIT*self.reference.width:
            edge = None
        turn = 0
        if (self.driving and self.edge_align and not outside and not edge and not single
                and prior and not prior.problem and prior.attempt==obs.attempt
                and prior.sequence<obs.sequence and 0<obs.received-prior.received<.1):
            turn = offset_turn(obs.analysis,self.reference,p)
            if turn:
                # Preview lock uses the existing 25% ceiling. Beyond tracking
                # require a confirmed corner and the bounded progress guard.
                beyond = abs(p.proposal.lateral_px)>TRACK_LIMIT*self.reference.width
                if not beyond or (p.corner==turn and prior.estimate and prior.estimate.corner==turn):
                    p = PathEstimate(p.road,p.proposal,True,False,p.left,p.right,turn,approach=turn)
                    if beyond:
                        edge = p
        if (not fast and self.driving and self.ground and not self.manual and getattr(self.tracker,'paint',False)
                and not outside and not edge and not single and not paired
                and edge_position(obs.analysis,self.reference) is not False
                and obs.image is not None and obs.state != 'STALE'
                and not getattr(self.tracker,'rejection','')):
            trace = self.curve_trace.update(current_grid(),self.reference,obs.received)
            # A distant curve cannot force steering while the trusted near
            # path is straight. Require agreement or a curved near tangent.
            consistent = (trace and p and trace.turn and not p.limited and not p.near_only
                          and abs(p.proposal.lateral_px)<=TRACK_LIMIT*self.reference.width
                          and p.corner in (0, trace.turn) and p.approach in (0, trace.turn)
                          and abs(p.road.near-trace.road.near)<12)
            if (trace and abs(trace.proposal.lateral_px)<=TRACK_LIMIT*self.reference.width
                    and (not p or (consistent and not p.corner
                         and trace.turn*p.proposal.heading_px>=4
                         and trace.turn*trace.proposal.heading_px>=14))):
                road = trace.road
                p = PathEstimate(road,trace.proposal,bool(trace.turn),False,
                                 road.near-road.width/2,road.near+road.width/2,
                                 trace.turn,severity=trace.severity)
            elif (consistent and trace.severity>=.5 and not p.corner and not p.approach
                  and trace.turn*p.proposal.correction_pct<0):
                # Steady Drive turn clamp: center rather than countersteer.
                p = replace(p, proposal=replace(p.proposal, correction_pct=0.))
        else:
            self.curve_trace = CurveTrace()
        # A dashed center and a continuous outer rail can survive after
        # the inside rail leaves the image. Keep the visual proposal even
        # when the safety envelope forbids using it.
        arc = None
        arc_active = False
        if (not fast and self.driving and self.ground and not self.manual and self.align
                and getattr(self.tracker, 'paint', False)
                and obs.image is not None and obs.state != 'STALE'):
            arc = detect_arc(current_grid(), self.reference)
            if (arc and prior and not (rails and arc.inner is None)
                    and prior.attempt == obs.attempt and prior.sequence < obs.sequence
                    and 0 < obs.received-prior.received < .1
                    and arc.confirmed_by(prior)
                    # An in-band sharp fit can sustain an established turn,
                    # never initiate full lock while still on the straight.
                    and (abs(arc.proposal.lateral_px) > TRACK_LIMIT*self.reference.width
                         or (prior.estimate and not prior.problem and
                             (prior.estimate.corner == arc.direction
                              or (arc.inner is not None and not prior.estimate.corner
                                  and prior.proposal.heading_px*arc.direction > 15
                                  and prior.proposal.correction_pct*arc.direction >= -2))))
                    and not (edge or outside or single or paired)
                    and arc.supports(p, self.reference, TRACK_LIMIT)
                    and edge_position(obs.analysis, self.reference) is not False
                    and not getattr(self.tracker, 'rejection', '')
                    and not (obs.analysis and obs.analysis.conflict)
                    and arc.direction*(self.reference.near-arc.rail) > 0
                    and abs(arc.proposal.lateral_px) <= fit_limit*self.reference.width):
                arc_active = True
                recovery = abs(arc.proposal.lateral_px) > TRACK_LIMIT*self.reference.width
                if arc.inner is None:
                    single = 'right' if arc.direction < 0 else 'left'
                else:
                    paired = True
                road = Road(arc.center, arc.far, 2*abs(arc.center-arc.rail), self.reference.far_width)
                proposal = (replace(arc.proposal, correction_pct=4.*arc.direction)
                            if recovery else arc.proposal)
                p = PathEstimate(road, proposal, True, False,
                                 arc.rail if arc.direction > 0 else arc.inner,
                                 arc.rail if arc.direction < 0 else arc.inner, arc.direction)
                if recovery:
                    edge = p
        anchor_problem = ''
        if self.anchor is not None and self.driving and not self.manual:
            if decision is None or decision.drive == 128:
                anchor_problem = 'anchor lost or holding'
            elif edge or single or paired:
                if not p or (decision.wheel-50)*p.proposal.correction_pct <= 0:
                    anchor_problem = 'anchor conflicts with recovery'
            elif not outside:
                # With five confirmed pairs, check the midpoint against
                # the measured span and Anchor against the calibrated span.
                # A legacy midpoint can use a different width than Anchor.
                measured_midpoint = (rails and p and abs(p.road.near-sum(rails)/2)<=3
                                     and abs(p.proposal.lateral_px)<=TRACK_LIMIT*(rails[1]-rails[0]))
                if (not candidate or getattr(self.tracker,'rejection','')
                        or edge_position(obs.analysis,self.reference) is False
                        or (p and (p.limited or p.near_only
                                   or (not measured_midpoint and abs(p.proposal.lateral_px)>TRACK_LIMIT*self.reference.width)))
                        or (not p and not rails and not three_cues(obs.analysis))):
                    anchor_problem = 'anchor lacks live support'
                else:
                    p = candidate
        reason = ''
        if outside:
            reason = 'axis outside lane'
        elif anchor_problem:
            reason = anchor_problem
        elif not p:
            reason = getattr(self.tracker, 'rejection', '') or 'lane lost or unsupported'
        elif abs(p.proposal.lateral_px) > (RECOVERY_LIMIT if edge else TRACK_LIMIT)*self.reference.width+1e-9:
            reason = 'excessive deviation'
        if (self.offline_pose and self.align and self.edge_align and previous
                and trace_now and trace_now.follows(prior.bend_trace)
                and reason in ('axis outside lane','anchor lacks live support','excessive deviation')
                and not edge and not single and not paired and not self.manual):
            recovery = bend_recovery(self.reference,trace_now,pose,prior.bend_pose,decision,previous)
            if recovery:
                p = recovery
                edge = p if abs(p.proposal.lateral_px)>TRACK_LIMIT*self.reference.width else None
                single = 'right' if trace_now.sign<0 else 'left'
                turn = trace_now.sign
                reason = ''
        self._publish_path(obs,p,decision,reason,edge=edge,single=single,paired=paired,
                           oblique=oblique,arc=arc,arc_active=arc_active,turn=turn,trace_now=trace_now,pose=pose)

    def _publish_path(self,obs,p,decision,reason,*,edge=None,single=None,paired=False,
                      oblique=False,arc=None,arc_active=False,turn=0,direct=False,trace_now=None,pose=None):
        tag = detect(self.detector,obs.image) if obs.image is not None else None
        prior = self.latest[0] if self.latest else None
        if (not self.single_core and trace_now and p and not reason and not edge and not single and prior
                and prior.attempt==obs.attempt and prior.sequence<obs.sequence
                and 0<obs.received-prior.received<.1 and prior.bend_trace
                and prior.bend_trace.sign==trace_now.sign):
            p = trace_now.ease_inside(p,self.reference,near_pose=self.offline_pose)
        diagonal = confirmed = 0
        visible = bool(self.align and p and not reason and not p.limited and not p.near_only
                       # The raw detector still says PARTIAL when current
                       # pixels independently confirm the second border.
                       and (single or paired or (obs.analysis and obs.analysis.status == 'VALID'
                                                and not obs.analysis.conflict)))
        if arc_active and visible:
            diagonal = confirmed = arc.direction
        elif visible and not (p.bend or p.corner or p.approach):
            diagonal = (int(np.sign(p.proposal.lateral_px)) if edge else
                        alignment_turn(self.reference,p.proposal.lateral_px,p.proposal.heading_px))
            prev = self.latest[0] if self.latest else None
            if (prev and prev.attempt == obs.attempt and prev.sequence < obs.sequence
                    and 0 < obs.received-prev.received < .1 and prev.diagonal == diagonal
                    and not (single and prev.single_edge and prev.single_edge!=single)):
                confirmed = diagonal
        elif visible and turn and (edge or (single and self.offline_pose and (pose or self.single_core))) and not reason:
            diagonal = confirmed = turn
        frame = RaceFrame(**vars(obs),oblique_straight=oblique,paired_handoff=paired,edge_correction=bool(edge),single_edge=single,diagonal=diagonal,confirmed_diagonal=confirmed,
                          alignment_visible=visible,road=p.road if p else None,proposal=p.proposal if p else None,
                          problem=reason,estimate=p,marker=tag,manual=self.manual,arc=arc,
                          anchor_result=decision,direct_path=direct,bend_trace=trace_now,bend_pose=pose,
                          has_cues=bool(self.align and p and (paired or three_cues(obs.analysis))),
                          offset_drift=bool(self.edge_align and self.driving and p and not reason
                                            and not edge and not single and not paired
                                            and straight_offset(obs.analysis,self.reference,p)))
        SlowVision.publish(self,frame)
        self.counter.observe(obs.received,tag,p is not None and not reason and not p.limited)

    def __call__(self):
        if self.manual:
            session, evidence = SlowVision.__call__(self)
            if session:
                evidence['gate'] = 'camera ready'
            return session, evidence
        # Never leave the watchdog waiting on optical flow or camera I/O.
        for _ in range(2):
            latest = self.latest
            session,e = super().__call__()
            if self.latest is not latest:
                continue
            if self.direct and latest:
                e['road_direction'] = latest[0].road_direction
                if latest[0].bend_pose:
                    e['bend_position'] = vars(latest[0].bend_pose)
            if session:
                p = latest[0].estimate
                decision = latest[0].anchor_result
                if decision and (self.driving or self.mobilcar):
                    drive = 138 if self.mobilcar and decision.state == "BRIDGED" else decision.drive
                    if self.mobilcar:
                        e['mobilcar'] = True
                        if self.dash_core and latest[0].edge_correction:
                            e.update(edge_correction=True, alignment=p.corner)
                    e.update(anchor_drive=drive, anchor_wheel=decision.wheel,
                             direct_path=latest[0].direct_path,
                             anchor_speed=decision.speed, anchor_state=decision.state)
                e.update(bend=p.bend,limited=p.limited,corner=p.corner,near_only=p.near_only,
                         drift=p.drift,severity=p.severity)
                e['preview_direction'] = p.approach
                if self.align:
                    e['edge_correction'] = latest[0].edge_correction
                    e['single_edge'] = latest[0].single_edge
                    e['paired_handoff'] = latest[0].paired_handoff
                    e['three_cues'] = latest[0].has_cues
                    e['alignment_visible'] = latest[0].alignment_visible
                    e['alignment'] = latest[0].confirmed_diagonal
                    e['diagonal'] = latest[0].diagonal
                    e['image_heading_deg'] = image_heading(e['heading_px'])
                    if latest[0].offset_drift:
                        e['drift'] = True
                    # Lateral offset and image heading are separate quantities.
                    # Keep the normal PD correction for in-band tracking.
                    if (not p.bend and not p.limited and not e['edge_correction']
                            and abs(e['image_heading_deg'])>IMAGE_HEADING_LIMIT_DEG
                            and e['alignment']*e['image_heading_deg']>0
                            and e['alignment']*e['correction_pct']>0):
                        e['drift'] = True
                    if e['alignment'] and e['alignment']*e['correction_pct']>0:
                        e['tracking_pct'] = e['correction_pct']
                        e['correction_pct'] = e['alignment']*max(4.,abs(e['tracking_pct']))
                # A full pulse needs a bend and near-field heading support.
                sign = 1 if e['correction_pct'] > 0 else -1
                e['brief'] = not p.bend or sign*e['heading_px'] <= 12
                slow = self.slow_sample
                e['creeping'] = bool(slow and slow[0] == session and slow[2]
                                     and 0 <= latest[0].received-slow[1] <= AGE_S)
            return session,e
        return None, dict(gate='unstable lane snapshot')

    def aligned(self,e):
        if self.edge_align and e.get('edge_correction'):
            return bool(e.get('alignment') and (e.get('three_cues') or e.get('single_edge'))
                        and not e['limited'] and not e['bend'])
        return (not e['limited'] and not e['bend'] and super().aligned(e)
                and (not e.get('single_edge') or bool(e.get('alignment'))))


class CalibrationVision(RaceVision):
    """Record lane estimates for review. Only camera health and motion gate the test."""
    ready_reason = 'camera ready'

    @classmethod
    def reason(cls, obs):
        if obs.image is None or obs.state == 'STALE':
            return 'camera lost or stale'
        return cls.ready_reason

    def __call__(self):
        return SlowVision.__call__(self)


class ArcVision(CalibrationVision):
    # Retain road texture as the dashed line leaves the central strip.
    progress_columns = slice(180,460)


def dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_image(code, size):
    ink = cv2.aruco.generateImageMarker(dictionary(),code,size)
    border = size//6
    return cv2.copyMakeBorder(ink,border,border,border,border,cv2.BORDER_CONSTANT,value=255)


def prepare_markers():
    folder = Path('runs/race-markers')
    folder.mkdir(parents=True, exist_ok=True)
    for i, name in enumerate(('finish-0.png','checkpoint-1.png')):
        path = folder/name
        if not path.exists() and not cv2.imwrite(str(path),marker_image(i, 900)):
            raise OSError('Could not write race markers')


class Rehearsal(SyntheticRoll):
    """A moving texture with simulated checkpoint sightings, not measured laps."""

    def __init__(self, config):
        super().__init__(config)
        self.counter = None

    def read(self):
        import time
        ok, image = super().read()
        if self.counter and self.counter.start is not None:
            phase = (time.perf_counter()-self.counter.start)%18
            if 8 < phase < 9 or 17 < phase < 18:
                image[80:208,580:708] = marker_image(int(phase<9),96)[:,:,None]
        return ok,image


def detect(detector,rgb):
    small = cv2.resize(rgb,(640,360))[:240]
    corners,ids,_ = detector.detectMarkers(cv2.cvtColor(small,cv2.COLOR_RGB2GRAY))
    if ids is None:
        return None
    close = [int(code) for code,c in zip(ids.flatten(),corners)
             if code in (0,1) and cv2.contourArea(c) >= 32**2]
    return close[0] if len(close)==1 else None


class LapCounter:
    """Alternating checkpoint and finish sightings. Results require track review."""
    def __init__(self):
        self.start = None
        self.finished = False
        self.crossings = []
        self.need = 1
        self.hits = 0
        self.clean = True
        self.last = None

    def observe(self,t,marker,supported):
        if self.finished or self.start is None or not 0 <= t-self.start <= 60:
            return
        if not supported:
            self.clean = False
        if self.last is not None and t-self.last > AGE_S:
            self.hits = 0
            self.clean = False
        self.last = t
        self.hits = self.hits+1 if marker==self.need else 0
        if self.hits < 2:
            return
        self.hits = 0
        if self.need == 0:
            elapsed = t-self.start
            last = self.crossings[-1]['elapsed_s'] if self.crossings else 0.
            self.crossings.append(dict(elapsed_s=elapsed,lap_s=elapsed-last,clean=self.clean))
            self.clean = True
        self.need = 1-self.need

    def stats(self):
        laps = list(self.crossings)
        clean = [l['lap_s'] for l in laps if l['clean']]
        return dict(crossings=laps,provisional_laps=len(clean),
                    average_s=sum(clean)/len(clean) if clean else None,
                    best_s=min(clean,default=None),first_under_60=bool(laps and laps[0]['clean']
                    and laps[0]['elapsed_s']<60))
