"""Race-specific path estimates, steering schedule and bounded packet policy."""
from dataclasses import dataclass
from math import exp
from pathlib import Path

import cv2
import numpy as np

from physical_camera.shadow import Proposal, Road
from .keeping import LaneFrame, LaneVision
from .model import VehicleCommand
from .protocol import IPHONE_THROTTLE, encode_combined, encode_motor
from .straight_vision import AGE_S, SlowVision, SyntheticRoll
from .transport import KeepingTransport


@dataclass(frozen=True)
class PathEstimate:
    road: Road
    proposal: Proposal
    bend: bool
    limited: bool
    left: float
    right: float


class Tracker:
    """Paired edges for lateral control, Kappa continuation for preview."""
    def __init__(self, axis):
        self.axis = axis
        self.last = self.strong = None

    def update(self, a, now):
        prior = self.last
        self.last = None
        if prior is None or not 0 < now-prior[0] <= AGE_S:
            self.strong = None
        if not a or a.status not in ('VALID','PARTIAL') or not hasattr(a, 'samples'):
            return None
        ref = self.axis
        pairs = []
        for l,r,y,ml,mr in a.boundaries:
            if ml or mr or not 110 <= y <= 160:
                continue
            expected = ref.width+(y-145)*(ref.width-ref.far_width)/30
            if .72*expected <= r-l <= 1.38*expected:
                pairs.append((y, float(l), float(r)))
        if len(pairs) < 4:
            return None
        ys, ls, rs = np.asarray(pairs).T
        if max(ys) < 135 or min(ys) > 130 or np.ptp(ys) < 15:
            return None
        # A shifted sampling range is common when a dash passes under the camera.
        slopes, origins = np.polyfit(ys-145, np.column_stack((ls,rs)), 1)
        if any(max(abs((ys-145)*m+b-edge)) > 6 for m,b,edge in zip(slopes,origins,(ls,rs))):
            return None
        left,right = map(float, origins)
        near = (left+right)/2
        far = near - 30*float(np.mean(slopes))
        width = right-left
        if not .76*ref.width <= width <= 1.28*ref.width:
            return None
        limited = len(pairs)<5 or a.status != 'VALID' or a.conflict
        if limited:
            if self.strong is None or now-self.strong > .16 or abs(prior[1]-near)>9:
                return None
        else:
            self.strong = now
        lateral = near-ref.near
        heading = (far-ref.far)-lateral
        preview = float(a.samples[-1][0]-a.samples[0][0])
        bend = not limited and (a.direction != 'S' or abs(preview)>14 or
                                (abs(heading)>10 and abs(preview)>9))
        # A moving trace can be displaced from the midpoint. Only its change
        # across depth contributes to preview, never its absolute position.
        error = .7*lateral + .65*heading + (.45 if bend else .17)*preview
        value = float(np.clip((error-np.clip(error,-3.,3.))*100/ref.width,-25.,25.))
        if prior and 0 < now-prior[0] <= AGE_S and value*prior[2] > 0:
            value += exp(-(now-prior[0])/.085)*(prior[2]-value)
        if not np.isfinite([near,far,value,width]).all():
            return None
        self.last = now,near,value
        return PathEstimate(Road(near,far,width,ref.far_width), Proposal(lateral,heading,value),
                            bend,limited,left,right)


class RacePulses:
    """Hysteresis, at most three turn slots, at least seven center slots."""
    def __init__(self):
        self.pending = self.turn = self.on = self.wait = self.failures = 0
        self.seq = self.previous = self.reversed_at = None
        self.slot = 0

    def sample(self, e):
        self.slot += 1
        v = e['correction_pct']
        sign = 1 if v>0 else -1
        fresh = self.seq != e['frame_sequence']
        self.seq = e['frame_sequence']
        if self.on:
            if not e['limited'] and self.turn*v>2:
                self.on -= 1
                return .25*self.turn
            self.on = 0
        if self.wait:
            self.wait -= 1
            return 0.
        if self.previous and not e['limited']:
            old, lat, heading = self.previous
            self.previous = None
            response = (self.turn*v <= old-1 or self.turn*(lat-e['lateral_px']) >= 2
                        or self.turn*(heading-e['heading_px']) >= 2)
            self.failures = 0 if response else self.failures+1
            if self.failures >= 2:
                raise ValueError('no corrective response')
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
        self.previous = abs(v),e['lateral_px'],e['heading_px']
        self.turn,self.on,self.wait,self.pending = sign,2,7,0
        return .25*sign


class RaceLink(KeepingTransport):
    profile = 'RACE'
    race = True

    @property
    def mode(self):
        return 'RACE / UDP' if self.physical else 'RACE / DRY RUN'

    def __init__(self, lane, *, seconds=60, **kwargs):
        if seconds not in (6,60) or not isinstance(lane,RaceVision):
            raise ValueError('Expected race vision and a 6 or 60 second window.')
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
        if i >= 8:
            self.sequence[i] = 135 if e['limited'] or e['bend'] else 137 if i<self.slow_until else 138
        return super().correction()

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


@dataclass(frozen=True)
class RaceFrame(LaneFrame):
    estimate: PathEstimate | None
    marker: int | None


class RaceVision(LaneVision):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.tracker = Tracker(self.reference)
        self.detector = cv2.aruco.ArucoDetector(dictionary())
        self.counter = LapCounter()

    def publish(self, obs):
        if self.latest and self.latest[0].attempt != obs.attempt:
            self.tracker = Tracker(self.reference)
        p = self.tracker.update(obs.analysis,obs.received)
        reason = ''
        if not p:
            reason = 'lane lost or unsupported'
        elif abs(p.proposal.lateral_px)>.22*self.reference.width:
            reason = 'excessive deviation'
        tag = detect(self.detector,obs.image) if obs.image is not None else None
        frame = RaceFrame(**vars(obs),road=p.road if p else None,proposal=p.proposal if p else None,
                          problem=reason,estimate=p,marker=tag)
        SlowVision.publish(self,frame)
        self.counter.observe(obs.received,tag,p is not None and not reason and not p.limited)

    def __call__(self):
        # Never leave the watchdog waiting on optical flow or camera I/O.
        for _ in range(2):
            latest = self.latest
            session,e = super().__call__()
            if self.latest is not latest:
                continue
            if session:
                p = latest[0].estimate
                e.update(bend=p.bend,limited=p.limited)
            return session,e
        return None, dict(gate='unstable lane snapshot')

    def aligned(self,e):
        return not e['limited'] and not e['bend'] and super().aligned(e)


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
