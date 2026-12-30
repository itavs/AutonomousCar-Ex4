"""Adapter for a pinned image-space controller. No camera or network access."""
from dataclasses import dataclass, replace
from functools import lru_cache
from math import isfinite
import sys

import cv2
import numpy as np

from physical_camera.shadow import Proposal, Road
from .pd import RoadPD


class AnchorLimiter(RoadPD):
    """Keep the local freshness, response, slew and reversal guards.

    The external controller already applied derivative and delay compensation.
    Use its demand in place of a second PD calculation during tracking.
    """
    def _predict(self, evidence, now):
        fresh, value = super()._predict(evidence, now)
        if 'anchor_wheel' in evidence and not evidence.get('edge_correction'):
            value = (evidence['anchor_wheel']-50)/50
        return fresh, value


class DirectLimiter(RoadPD):
    """Use Anchor as the sole steering source during ordinary driving.

    RoadPD retains the common response, rate, reversal and freshness guards.
    The bounded edge recovery and pre-launch alignment retain their own PD.
    """
    def _demand(self, evidence, x, far, area):
        if evidence.get('edge_correction') or 'anchor_wheel' not in evidence:
            return super()._demand(evidence,x,far,area)
        value = (evidence['anchor_wheel']-50)/50
        if not isfinite(value) or abs(value)>1:
            raise ValueError('Invalid Anchor steering')
        return value


@dataclass(frozen=True)
class BendTrace:
    sign: int
    center: float
    dash: float
    rail: float
    lead: float

    def ease_inside(self, path, axis, *, near_pose=False):
        """Reduce an existing lock as the near dash moves across the axis."""
        if (path.corner != self.sign or self.sign*path.proposal.correction_pct<4
                or abs(self.lead)<=10):
            return path
        # The dash at row 145 already includes heading. Back-project
        # five rows toward the vehicle using the 20-row perspective lead.
        displacement = self.sign*(self.center-int(axis.near))
        if near_pose:
            displacement = self.sign*(self.center-axis.near)-.25*min(45,abs(self.lead))
        steps = min(8,max(2,round(3+displacement/10)))
        value = self.sign*min(abs(path.proposal.correction_pct),steps*2)
        return replace(path,proposal=replace(path.proposal,correction_pct=value))

    def follows(self, last):
        return bool(last and self.sign == last.sign
                    and abs(self.center-last.center)<=14 and abs(self.rail-last.rail)<=22)


def trace_bend(a, axis, grid):
    """Estimate road direction independently of whether driving is permitted."""
    if (not a or a.conflict or a.status not in ('VALID','PARTIAL') or len(a.marks)<2):
        return None
    marks = sorted((y,x) for x,y in a.marks if 100<=y<=179 and 0<x<320)
    if (len(marks)<2 or marks[0][0]>136 or marks[-1][0]<139
            or marks[-1][0]-marks[0][0]<13 or min(abs(y-145) for y,x in marks)>17):
        return None
    center = float(np.interp(145,*zip(*marks)))
    y = max(125,marks[0][0])
    dash = float(np.interp(y,*zip(*marks)))
    ratio = 1-(145-y)*(1-axis.far_width/axis.width)/30
    lead = (dash-axis.x(y)-(center-axis.near)*ratio)*20/(145-y)
    if abs(lead)<10:
        return None
    sign = 1 if lead>0 else -1
    # Follow the same connected stripe across five rows. A rail on a
    # straight also slopes in the image, so subtract its expected convergence.
    gray = cv2.cvtColor(grid()[120:156],cv2.COLOR_RGB2GRAY)
    contrast = cv2.morphologyEx(gray,cv2.MORPH_BLACKHAT,np.ones((11,17),np.uint8))
    _,labels,stats,_ = cv2.connectedComponentsWithStats(((contrast>=22)&(gray<180)).astype(np.uint8))
    rails = []
    for k,(_,top,_,h,area) in enumerate(stats[1:].tolist(),1):
        if top>5 or top+h<=25 or area<45:
            continue
        rows = [np.flatnonzero(labels[j]==k) for j in range(5,26,5)]
        if any(not len(xs) or np.ptp(xs)>30 for xs in rows):
            continue
        rail = [float((xs[0]+xs[-1])/2) for xs in rows]
        gap = sign*(center-rail[-1])
        expected = (1+2*axis.far_width/axis.width)/3
        shift = sign*(rail[0]-axis.x(125)-(rail[-1]-axis.near)*expected)
        if (.38*axis.width<=gap<=1.45*axis.width and shift>=9
                and sign*(dash-np.interp(y,range(125,146,5),rail))>25
                and all(-2<=sign*(x-u)<=55 for x,u in zip(rail,rail[1:]))):
            rails.append(rail)
    if len(rails)!=1:
        return None
    return BendTrace(sign,center,center+(dash-center)*20/(145-y),rails[0][-1],lead)


@dataclass(frozen=True)
class BendPosition:
    """Position at the nearest visible road section, in lane-width units."""
    offset: float
    clearance: float
    rail: float
    safe: bool


def bend_position(a, axis, trace, grid):
    """Follow the same outer stripe from the lookahead row toward the camera."""
    if not trace or not a or a.conflict or a.status not in ('VALID','PARTIAL'):
        return None
    sign = trace.sign
    # A measured second border or a different outside stripe takes precedence.
    for l,r,y,ml,mr in a.boundaries:
        if y!=145:
            continue
        seen = r if sign<0 and not mr else l if sign>0 and not ml else None
        if seen is not None and abs(seen-trace.rail)>7:
            return None
        if not ml and not mr and l is not None and r is not None:
            return None
    gray = cv2.cvtColor(grid()[138:180],cv2.COLOR_RGB2GRAY)
    ink = cv2.morphologyEx(gray,cv2.MORPH_BLACKHAT,np.ones((11,17),np.uint8))
    _,labels = cv2.connectedComponents(((ink>=22)&(gray<180)).astype(np.uint8))
    k = labels[7,round(trace.rail)]
    if not k:
        return None
    rail = []
    for y in range(145,176,5):
        xs = np.flatnonzero(labels[y-138]==k)
        if y==175 and sign*(axis.near-rail[-1])>140 and (not len(xs) or xs[0]==0 or xs[-1]==319):
            break
        if not len(xs) or xs[0]==0 or xs[-1]==319 or np.ptp(xs)>26:
            return None
        rail.append(float((xs[0]+xs[-1])/2))
    steps = -sign*np.diff(rail)
    if min(steps)<-2 or max(steps)>32 or max(abs(np.diff(steps)))>9:
        return None
    marks = sorted((y,x) for x,y in a.marks if 105<=y<180)
    if len(marks)<3 or marks[-1][0]<140 or marks[-1][0]-marks[-2][0]<8:
        return None
    (y0,x0),(y1,x1) = marks[-2:]
    slope = (x1-x0)/(y1-y0)
    if abs(slope)>3:
        return None
    center = x1+(170-y1)*slope
    # On a tight arc linear extrapolation of two distant dashes can
    # cut inside the near tangent. Transport the measured half-width
    # along the visible rail when the near dash ends above the sample.
    if y1<160:
        ratio = 1+25*(1-axis.far_width/axis.width)/30
        projected_center = rail[5]+(trace.center-trace.rail)*ratio
        if abs(projected_center-center)>60:
            return None
        center = projected_center
    width = 2*sign*(center-rail[5])
    projected = axis.width+25*(axis.width-axis.far_width)/30
    if not .75*projected<=width<=2.5*projected:
        return None
    offset = (center-axis.x(170))/width
    clearance = min(sign*(axis.x(y)-x) for y,x in zip((165,170,175),rail[4:]))/projected
    # Require reserve on both sides. An outward crossing close to the
    # camera is never excused by a strong turn cue further ahead.
    expected = (trace.rail-axis.near)*projected/axis.width
    sweep = sign*(expected-(rail[5]-axis.x(170)))/projected
    # At turn entry the close rail may still look straight. Require a
    # large perspective-corrected dash lead plus visible clearance at
    # the lookahead plane before accepting that case.
    entry = (abs(trace.lead)>=.25*axis.width
             and sign*(axis.near-trace.rail)>.20*axis.width)
    safe = (0<=trace.dash<320 and .18<=clearance<=.50 and 0<sign*offset<.40
            and (sweep>.085 or entry))
    return BendPosition(float(offset),float(clearance),rail[5],bool(safe))


def bend_recovery(axis, trace, pose, previous_pose, decision, previous):
    """A new near measurement may support bounded recovery, never full lock."""
    if (not pose or not pose.safe or not previous_pose or not previous_pose.safe
            or abs(previous_pose.offset-pose.offset)>.06 or abs(previous_pose.rail-pose.rail)>24):
        return None
    for z in (decision,previous):
        if (not z or z.drive<=128 or z.tier>1 or not z.road
                or trace.sign*(z.wheel-50)<12.5 or trace.sign*(z.road.far-axis.far)<12
                or abs(z.road.near-trace.center)>20):
            return None
    from .racing import PathEstimate, TRACK_LIMIT, RECOVERY_LIMIT
    if abs(pose.offset)>RECOVERY_LIMIT:
        return None
    lateral = axis.width*pose.offset
    near = axis.near+lateral
    far = trace.dash
    if not 0<=far<320 or trace.sign*(far-near)<8:
        return None
    road = Road(near,far,axis.width,axis.far_width)
    value = 4
    return PathEstimate(road,Proposal(lateral,far-near,value*trace.sign),True,False,
                        None if trace.sign<0 else trace.rail,
                        trace.rail if trace.sign<0 else None,trace.sign)


def direct_path(analysis, axis, candidate, decision, previous):
    """Anchor owns the target. Measured paint independently checks the corridor."""
    if (not candidate or not analysis or analysis.status not in ('VALID','PARTIAL')
            or analysis.conflict or decision.drive <= 128):
        return None
    road = candidate.road
    lateral = candidate.proposal.lateral_px
    from .racing import TRACK_LIMIT
    if abs(lateral)>TRACK_LIMIT*axis.width:
        return None
    pairs = {y:(l,r) for l,r,y,ml,mr in analysis.boundaries
             if not ml and not mr and l is not None and r is not None and 115<=y<=155}
    # At a bend the far tangent is not a road width measurement. Confirm
    # the near cross-section and require a chain through the far target.
    marks = analysis.marks
    side = -1 if analysis.direction=='L' else 1 if analysis.direction=='R' else 0
    curved = (side and candidate.bend and len(marks)>=3
              and side*(marks[-1][0]-marks[0][0])>=12
              and side*(road.far-axis.far)>8 and marks[0][1]-marks[-1][1]>=18
              and min(abs(y-145) for x,y in marks)<=15
              and any(110<=y<=130 and abs(x-road.x(y))<=16 for x,y in marks))
    if curved:
        pairs = {y:pair for y,pair in pairs.items() if y>=135}
    if 145 not in pairs or len(pairs)<4 or min(pairs)>(135 if curved else 130):
        return None
    for y,(l,r) in pairs.items():
        width = r-l
        expected = axis.width+(y-145)*(axis.width-axis.far_width)/30
        if (not 0<=l<road.x(y)<r<320 or not .75*expected<=width<=1.35*expected
                or abs((l+r)/2-road.x(y))>.14*width):
            return None
    left,right = pairs[145]
    if not left<axis.near<right or abs((left+right)/2-axis.near)>TRACK_LIMIT*(right-left):
        return None
    if analysis.status=='PARTIAL':
        # A clipped dash chain is sufficient only when both rails and the
        # previous tracked pose independently support the same current path.
        if (not previous or not previous.road or previous.drive<=128
                or previous.tier>1 or decision.tier>1 or len(analysis.marks)<2
                or abs(previous.road.near-road.near)>6 or abs(previous.road.far-road.far)>9
                or any(abs(x-road.x(y))>10 for x,y in marks if (135 if curved else 115)<=y<=155)):
            return None
    proposal = candidate.proposal
    sign = candidate.corner
    if sign:
        # Calibrate only a confirmed turn. The same 30% input also occurs
        # on straight boards, where gain must stay at unity.
        yaw = sign*proposal.heading_px
        if (curved and side==sign and yaw>=8 and sign*lateral>=0 and analysis.status=='VALID'
                and previous and 12.5<=sign*(previous.wheel-50)<=17.5
                and 12.5<=sign*(decision.wheel-50)<=17.5):
            raw = abs(decision.wheel-50)/50
            # Manual median at 25–35% was full lock. Add at most two
            # protocol steps after two consecutive requests in that band.
            extra = .25*min(1.,(yaw-8)/16)
            steps = min(8,round(8*(raw+extra)))
            proposal = replace(proposal,correction_pct=sign*2.*steps)
    return replace(candidate,proposal=proposal,left=left,right=right)


@lru_cache(maxsize=1)
def _engine():
    from .install_anchor import ROOT as root, verify
    verify()
    path = root/'config'/'universal_pink_anchor.json'
    if not path.is_file():
        raise RuntimeError('Run python -m vehicle_control.install_anchor before selecting anchor.')
    sys.path.insert(0, str(root/'src'))
    from mobilcar import asg_engine, config, demo17
    demo17.install(demo17.load_demo17(path))
    return asg_engine.AsgPipeline, config.load_config(path)


@dataclass(frozen=True)
class Decision:
    state: str
    wheel: float
    speed: float
    road: Road | None
    tier: int

    @property
    def drive(self):
        # Quantize to permitted cruise bytes only. Zero is a veto.
        if self.state != 'TRACKING' or self.speed <= 0:
            return 128
        return 146 if self.speed >= 20 else 142 if self.speed >= 16 else 138

    def estimate(self, axis, previous):
        from .racing import PathEstimate
        if self.drive == 128 or self.road is None or self.tier > 1:
            return None
        road = self.road
        lateral = road.near-axis.near
        far = road.far-axis.far
        turn = round((self.wheel-50)*8/50)/8
        direction = int(np.sign(turn))
        # Full-range lock needs two fresh, mutually consistent observations
        # of the curve and an independently agreeing far target.
        bend = (abs(far-lateral*axis.far_width/axis.width) >= 8 and abs(far) >= 9)
        if not bend and abs(lateral)<.06*axis.width and abs(far)<.10*axis.far_width:
            # Ignore a small sign flip as both targets return to center.
            turn = 0.
        confirmed = (bend and previous and previous.road and previous.tier <= 1
                     and previous.drive > 128 and direction*(previous.wheel-50)>0
                     and direction*(previous.road.far-axis.far)>6 and direction*far>8
                     and abs(previous.road.near-road.near)<12)
        corner = direction if confirmed and abs(turn)>=.25 else 0
        if not corner:
            turn = max(-.25,min(.25,turn))
        proposal = Proposal(lateral, far-lateral, 16*turn)
        return PathEstimate(road, proposal, bool(bend), False, None, None, corner)


def measured_dashes(road, points):
    """Sample the visible ASG dash chain before the apex in 640x360 space."""
    if road is None or len(points) < 3:
        return road
    xy = np.asarray(points, dtype=float)
    if xy.ndim != 2 or xy.shape[1] != 2 or not np.isfinite(xy).all():
        return road
    # A horizontal or returning section is not another measurement of x(y).
    end = next((i+1 for i,d in enumerate(np.diff(xy[:,1])) if d >= -2), len(xy))
    x,y = xy[:end][::-1].T
    if (end < 3 or y[-1]-y[0] < 30 or x.min()<0 or x.max()>=640
            or y[0]<0 or y[-1]>=360 or np.diff(y).max()>65):
        return road
    slopes = np.arctan2(np.diff(x), np.diff(y))
    if np.max(np.abs(np.diff(slopes))) > np.deg2rad(55):
        return road

    def sample(row, prior):
        if y[0] <= row <= y[-1]:
            return float(np.interp(row, y, x)/2)
        return prior

    return replace(road, near=sample(311,road.near), far=sample(269,road.far))


class Anchor:
    def __init__(self, axis, *, native=False):
        self.native = native
        self.factory, cfg = _engine()
        # Our full road width on a half-width grid is one lane in 640px.
        slope = (axis.width-axis.far_width)/42
        detector = dict(cfg.asg.detector, vp_x=2*axis.horizon_x,
                        vp_y=311-axis.width/slope, k_width=slope,
                        near_row=311., mid_row=290., far_row=269.)
        asg = replace(cfg.asg, detector=detector)
        if native:
            # Ask the installed engine to vet its primary fit against live
            # dash/edge evidence before filtering and steering.
            asg = replace(asg, curve=dict(asg.curve, vet=True, relock=True))
        self.config = replace(cfg, asg=asg)
        self.reset()

    def reset(self):
        self.pipe = self.factory(self.config)
        self.pipe.set_latency(.177)
        self.last = self.start = None
        self.handoff = None

    def step(self, rgb, t, driving, *, straight=False):
        if self.last is not None and not 0 < t-self.last < .1:
            self.reset()
        # Only the vision worker mutates the prediction history. Correct
        # the previous prediction using the last accepted local packet.
        handoff = self.handoff
        if driving and self.last is not None and handoff and 0 <= t-handoff[0] < .1:
            _, wheel, throttle = handoff
            self.pipe._set_history(self.last, wheel=50+50*wheel,
                                   speed=max(0,throttle-128))
        self.last = t
        if driving and self.start is None:
            self.start = t
        if rgb.shape[:2] == (180,320):
            # Recorded detector grids omit the upper 30% of the camera.
            rgb = cv2.copyMakeBorder(cv2.resize(rgb,(640,252)),108,0,0,0,cv2.BORDER_REPLICATE)
        # The engine still runs the main detector on every image. Omit
        # its second curve pass only on independently supported straights.
        if not self.native:
            self.pipe.cfg.asg.x_lazy = straight
        result = self.pipe.step(cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),t,render=False)
        cmd = result.command
        cap = 20.5 if self.start is None or t-self.start < 25 else 22.
        if not all(map(isfinite,(cmd.speed,cmd.wheel))) or not 0 <= cmd.wheel <= 100:
            return Decision('LOST',50.,0.,None,3)
        speed = min(cap,cmd.speed)
        if not driving or (cmd.state != 'TRACKING' and not (self.native and cmd.state == 'HOLD')):
            self.pipe._set_history(t,wheel=50.,speed=0.)
        elif speed != cmd.speed:
            self.pipe._set_history(t,speed=speed)
        state = result.detection.state
        road = None
        if state is not None and result.detection.found:
            # Map full 640x360 coordinates to the saved 320x180 cropped grid.
            near,far = (state.center_x(108+1.4*y)/2 for y in (145,115))
            if (all(map(isfinite,(near,far,state.lane_width))) and 0 < near < 320
                    and state.lane_width > 0):
                dc = self.pipe.inner.det_cfg
                width = float(state.lane_width)/(dc.near_row-dc.vp_y)
                road = Road(near,far,width*(311-dc.vp_y),width*(269-dc.vp_y))
        if (self.native and road and cmd.state == 'TRACKING' and result.tier <= 1
                and result.curve is not None and result.curve.source == 'center'):
            chain = result.curve.chain
            if len(chain) >= 3:
                points = np.column_stack(self.pipe.curve.cl.to_image(*chain.T))
                road = measured_dashes(road, points)
        return Decision(cmd.state,float(cmd.wheel),float(speed),road,result.tier)
