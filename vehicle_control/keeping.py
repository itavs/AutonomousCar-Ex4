"""E.5 straight-only geometry, stationarity checks and bounded steering pulses."""
from dataclasses import dataclass
import json
from math import isclose
import cv2
import numpy as np

from physical_camera.calibrate import load_reference
from physical_camera.observation import Observation
from physical_camera.shadow import COUNT, Proposal, Road, Shadow, measure
from .model import number
from .straight_vision import SlowVision


def validated_axis(path):
    ref = load_reference(path)
    data = json.loads(path.read_text(encoding='utf-8'))
    if (vars(ref) != data['reference'] or not all(map(number, vars(ref).values()))
            or data.get('samples_per_pose') != COUNT or data.get('control_enabled') is not False
            or not 100 <= ref.width <= 250 or abs(ref.near-159.5) > .2*ref.width
            or abs(ref.horizon_x-159.5) > .3*ref.width):
        raise ValueError('Unexpected stationary calibration geometry or metadata.')
    for pose, sign in [('L', 1), ('R', -1)]:
        c = data['checks'][pose]
        lat, head, pct = (c[k] for k in ('lateral_px', 'heading_px', 'correction_pct'))
        if (not all(map(number, (lat, head, pct))) or not .05 <= sign*lat/ref.width <= .4
                or abs(head) > .06*ref.width or not 0 < sign*pct <= 25
                or not isclose(sign*pct, min(25., 100*(sign*(.65*lat+.35*head)-3)/ref.width),
                               abs_tol=.001)):
            raise ValueError(f'Invalid {pose} calibration check.')
    return ref


@dataclass(frozen=True)
class LaneFrame(Observation):
    road: Road | None
    proposal: Proposal | None
    problem: str


class LaneVision(SlowVision):
    def __init__(self, feed, directory, reference, **kwargs):
        super().__init__(feed, directory, **kwargs)
        self.reference = reference
        self.shadow = Shadow()

    @staticmethod
    def reason(obs):
        return obs.problem or 'straight'

    def aligned(self, evidence):
        return (abs(evidence['lateral_px']) <= .08*self.reference.width and
                abs(evidence['heading_px']) <= .16*self.reference.width)

    @staticmethod
    def road_flow(previous, current):
        # Allow lateral optical flow while steering. Require a coherent
        # downward component rather than interpreting a pan as progress.
        points = cv2.goodFeaturesToTrack(previous, 60, .02, 5)
        if points is None or len(points) < 6:
            return None
        moved, ok, error = cv2.calcOpticalFlowPyrLK(previous, current, points, None,
                                                   winSize=(15, 15), maxLevel=2)
        flow = (moved-points)[(ok[:,0] == 1) & (error[:,0] < 12), 0]
        return flow if len(flow) >= 6 else None

    @staticmethod
    def advancing(previous, current):
        return LaneVision.forward_flow(LaneVision.road_flow(previous, current))

    @staticmethod
    def forward_flow(flow):
        if flow is None:
            return False
        dx, dy = flow.T
        return bool(np.median(dy) >= .45 and
                    np.mean((dy > .2) & (dy <= 15) & (abs(dx) < 12)) >= .6)

    def publish(self, obs):
        road = measure(obs.analysis) if obs.state == 'VALID' else None
        p = self.shadow.update(road, self.reference, obs.received, obs.attempt)
        problem = ''
        if p is None:
            problem = 'missing or ambiguous straight'
        elif (abs(p.lateral_px) > .22*self.reference.width or
              abs(p.heading_px) > .20*self.reference.width):
            problem = 'excessive deviation'
        super().publish(LaneFrame(**vars(obs), road=road, proposal=p, problem=problem))

    def __call__(self):
        latest = self.latest
        session, evidence = super().__call__()
        if latest is not self.latest:
            return None, dict(gate='frame changed during check')
        if latest and latest[0].proposal:
            evidence.update(vars(latest[0].proposal))
        return session, evidence


class Pulses:
    """Called once per 50 ms control slot. No motor interface."""

    def __init__(self):
        self.turn = self.left = self.wait = self.pending = 0
        self.last_frame = None
        self.previous = None
        self.failures = self.reversals = 0

    def sample(self, evidence):
        value = evidence['correction_pct']
        seq = evidence['frame_sequence']
        sign = 1 if value > 0 else -1
        new = self.last_frame != seq
        self.last_frame = seq
        if self.left:
            if self.turn*value > 2:
                self.left -= 1
                return self.turn*.25
            self.left = 0
        if self.wait:
            self.wait -= 1
            return 0.
        if self.previous is not None:
            direction, magnitude = self.previous
            self.previous = None
            self.failures = self.failures+1 if direction*value > magnitude-1 else 0
            if self.failures >= 2:
                raise ValueError('no corrective response')
        if abs(value) < 4:
            self.pending = 0
            return 0.
        if not new:
            return 0.
        if self.pending != sign:
            self.pending = sign
            return 0.
        if self.turn and sign != self.turn:
            self.reversals += 1
            if self.reversals >= 2:
                raise ValueError('oscillation detected')
        self.previous = sign, abs(value)
        self.turn, self.left, self.wait, self.pending = sign, 2, 7, 0
        return sign*.25
