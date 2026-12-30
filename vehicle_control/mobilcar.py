"""Full-frame ASG policy. No second lane estimator or steering controller."""
from dataclasses import replace
from math import isfinite

import numpy as np

from physical_camera.shadow import Proposal, Road


def curve_road(pipe, axis):
    """Interpolate a visible near section, never extrapolate a missing near line."""
    cue = pipe.last.curve
    if not cue or not cue.confident or len(cue.centre)<3:
        return None
    x, y = pipe.curve.cl.to_image(*cue.centre.T)
    if not np.isfinite([x,y]).all():
        return None
    # Ordered from the camera. Stop at the apex before y turns back.
    end = next((i+1 for i,d in enumerate(np.diff(y)) if d>=0),len(y))
    if end<3 or y[0]<311 or y[end-1]>290:
        return None
    near,far = np.interp([311.,max(269.,y[end-1])],y[:end][::-1],x[:end][::-1])/2
    return Road(float(near),float(far),axis.width,axis.far_width)


def dash_command(axis, road):
    """One projected center target, in fractions of calibrated road width."""
    offset = (road.near-axis.near)/axis.width
    ahead = (road.far-axis.far)/axis.far_width
    demand = offset + 1.6*(ahead-offset)
    if not isfinite(demand):
        raise ValueError('Invalid dash target')
    if abs(demand)<.09:
        return 50.
    steps = min(8,max(2,round(8*abs(demand))))
    return 50. + (steps if demand>0 else -steps)*6.25


def publish(vision, obs):
    from .racing import PathEstimate, TRACK_LIMIT

    engine = vision.anchor
    axis = vision.reference
    prev = vision.latest[0] if vision.latest else None
    if (not prev or prev.attempt != obs.attempt or prev.manual != vision.manual
            or prev.sequence + 1 != obs.sequence or not 0 < obs.received-prev.received < .1):
        prev = None
        engine.last = None
    decision = None
    pose = None

    def finish(reason, path=None):
        state = 'INVALID' if reason else 'VALID'
        vision._publish_path(replace(obs, analysis=None, state=state), path, decision, reason,
                             direct=path is not None, pose=pose,
                             edge=path if pose and path else None)

    if obs.image is None or obs.state == 'STALE':
        engine.last = None
        return finish('camera lost or stale')
    if engine.last is None:
        engine.reset()
    decision = engine.step(obs.image, obs.received, vision.driving and not vision.manual)
    road = decision.road
    curve = engine.pipe.last.curve
    if decision.state == 'HOLD':
        road = curve_road(engine.pipe, axis)
        decision = replace(decision,road=road)
    if decision.state not in ('TRACKING', 'HOLD') or not road or decision.speed <= 0:
        return finish('ASG lost')
    if not (all(map(isfinite, (road.near, road.far, road.width, road.far_width,
                               decision.speed, decision.wheel)))
            and 0 < road.near < 320
            and .75*axis.width <= road.width <= 1.45*axis.width and road.far_width > 0
            and 0 <= decision.wheel <= 100):
        return finish('ASG invalid geometry')
    x = road.near-axis.near
    h = road.far-axis.far-x*axis.far_width/axis.width
    if (vision.dash_core and vision.driving and not vision.manual and decision.state=='TRACKING'
            and decision.tier==0 and curve and curve.source=='center' and len(curve.chain)>=3
            and abs(x)>TRACK_LIMIT*axis.width):
        from .dash_boundary import clearance
        sign = 1 if x>0 else -1
        points = np.column_stack(engine.pipe.curve.cl.to_image(*curve.chain.T))
        pose = clearance(obs.image,axis,points,sign)
        expected = road.near*1.5 if sign<0 else 479-road.near*1.5
        if (pose and abs(pose.dash-expected)<=12 and sign*(decision.wheel-50)>0
                and sign*(road.far-road.near)>0):
            old = prev.bend_pose if prev else None
            if (not old or old.offset*pose.offset<=0 or abs(old.offset-pose.offset)>.06
                    or abs(old.rail-pose.rail)>24 or abs(old.close-pose.close)>30):
                return finish('Confirming dash clearance')
            # Replace an offscreen extrapolation only with a measured turn.
            if not 0<road.far<320:
                u,v = points[:3].T
                if not v[-1]<=290<=v[0]:
                    return finish('Missing measured turn')
                road = replace(road,far=float(np.interp(290,v[::-1],u[::-1])/2))
            decision = replace(decision,road=road,wheel=50+sign*12.5,speed=12.)
            proposal = Proposal(pose.offset*axis.width,road.far-road.near,4.*sign)
            return finish('',PathEstimate(road,proposal,True,False,None,None,sign))
        pose = None
    if not 0<road.far<320:
        return finish('ASG invalid geometry')
    if abs(x) > TRACK_LIMIT*min(axis.width,road.width):
        return finish('ASG excessive deviation')
    if vision.dash_core:
        if not (curve and curve.source == 'center' and len(curve.chain)>=3):
            return finish('Missing dash chain')
        # The existing cruise mapping sends 146 after launch. A bridged
        # observation still requires the lower recovery ceiling below.
        decision = replace(decision, wheel=dash_command(axis,road), speed=20.)
    prior = prev.anchor_result if prev and prev.estimate and not prev.problem else None
    turn = round((decision.wheel-50)*8/50)/8
    sign = (turn > 0)-(turn < 0)
    supported = bool(curve and curve.confident and sign and sign*curve.e_far > 0)
    # The curve branch can propose a flip while the main tangent still
    # points strongly into the bend. Center instead of authorizing a reversal.
    if sign*h < -8:
        turn = sign = 0
    consistent = bool(prior and sign*(prior.wheel-50)>0 and abs(prior.road.near-road.near)<12)
    corner = sign if consistent and abs(turn)>=.25 and (sign*h>=8 or supported) else 0
    if decision.state == 'HOLD':
        # Only a current, independently visible ASG curve can bridge a brief hold.
        # Never propagate a prediction alone or start moving in HOLD.
        if not (vision.driving and supported and corner and prev.estimate.corner == sign
                and obs.received-getattr(vision,'last_tracked',-1e9)<.1):
            return finish('ASG unconfirmed hold')
        decision = replace(decision, state='BRIDGED', speed=min(12.,decision.speed))
    elif decision.tier > 1:
        return finish('ASG unsupported tier')
    else:
        vision.last_tracked = obs.received
    bend = bool(corner or abs(h)>=12 or (supported and abs(turn)>=.25))
    if not vision.driving and (bend or abs(x)>.08*axis.width or abs(turn)>.25):
        return finish('ASG align on straight')
    # Keep the calibrated packet grid. No full lock on an unconfirmed turn.
    if not corner:
        turn = max(-.25,min(.25,turn))
    proposal = Proposal(x,h,16*turn)
    finish('',PathEstimate(road,proposal,bend,False,None,None,corner,drift=abs(turn)>.125))
