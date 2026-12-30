"""Memory-only Kappa geometry and one steering/throttle policy."""
from math import isfinite

from physical_camera.board import BoardAnalyzer
from physical_camera.continuation import Trace, geometry

from physical_camera.shadow import Proposal, Road
from .anchor import bend_position, trace_bend
from .pd import RoadPD


class KappaGeometry(BoardAnalyzer):
    """Expose measured paint only, without speculative distant extensions."""
    def __init__(self):
        super().__init__(kappa=True)

    def update(self, image, timestamp):
        a = super().update(image,timestamp)
        if a.wheel is None:
            return a
        samples,side,heading,bend,confidence,conflict = geometry(a,())
        return Trace(**vars(a),samples=samples,extension=(),direction=side,
                     heading=heading,curvature=bend,confidence=confidence,
                     conflict=conflict,contributions=())


class SingleController(RoadPD):
    """Geometry sets one demand. RoadPD applies the shared temporal guards."""

    def _demand(self, evidence, x, far, area):
        return evidence['correction_pct']/16

    @staticmethod
    def throttle(e):
        if e['limited'] or e.get('near_only'):
            return 138
        if e['bend'] or e.get('edge_correction') or e.get('single_edge'):
            return 142
        return 146

    @staticmethod
    def steering(lateral, heading, corner, edge):
        if edge:
            return 4.*corner
        if corner:
            # Back-project the dash tangent by five rows before setting lock.
            error = corner*lateral - min(11., corner*heading/6)
            return 2.*corner*min(8,max(2,round(3+error/10)))
        if lateral*heading<0 and abs(heading)>.35*abs(lateral):
            return 0.
        error = lateral+.85*heading
        return 0. if abs(error)<17 else (4. if error>0 else -4.)


def rail_turn(axis, pairs):
    """Measure a far displacement with both rails when paint is interrupted."""
    if 145 not in pairs:
        return 0
    center = sum(pairs[145])/2
    leads = []
    for y in (125,120,115,110):
        if y not in pairs:
            continue
        l,r = pairs[y]
        ratio = 1+(y-145)*(1-axis.far_width/axis.width)/30
        if .75*axis.width*ratio<=r-l<=1.45*axis.width*ratio:
            leads.append((l+r)/2-axis.x(y)-(center-axis.near)*ratio)
    if len(leads)<2 or abs(leads[-1])<12:
        return 0
    sign = 1 if leads[-1]>0 else -1
    return sign if all(sign*x>5 for x in leads[-2:]) else 0


def foreground(a,axis,trace):
    """Check the visible cross-section below a foreshortened inside rail."""
    if len(a.marks)<3 or a.marks[0][1]<145:
        return False
    count = 0
    for y in range(150,171,5):
        xs = a.edge_rows.get(y,())
        if len(xs)!=2:
            continue
        l,r = xs
        width = r-l
        expected = axis.width+(axis.width-axis.far_width)*(y-145)/30
        if (not l<axis.x(y)<r or not .75*expected<width<1.4*expected
                or abs((l+r)/2-axis.x(y))>.22*width):
            return False
        outside = r if trace.sign<0 else l
        if not -4<trace.sign*(trace.rail-outside)<4*(y-145):
            return False
        count += 1
    return count>=3


def publish(vision, obs, grid):
    """Only Kappa observations supply road geometry. Never replay a stale pose."""
    from .racing import PathEstimate, TRACK_LIMIT, RECOVERY_LIMIT, edge_position, three_cues
    a, axis = obs.analysis, vision.reference
    prior = vision.latest[0] if vision.latest else None
    if prior and (prior.attempt!=obs.attempt or prior.sequence+1!=obs.sequence
                  or not 0<obs.received-prior.received<.1):
        prior = None

    def reject(reason):
        vision._publish_path(obs,None,None,reason,trace_now=trace,pose=pose)

    trace = pose = None
    if (not a or obs.image is None or obs.state not in ('VALID','PARTIAL')
            or a.conflict or not a.centers):
        return reject('lane lost or unsupported')
    pairs = {y:(l,r) for l,r,y,ml,mr in a.boundaries
             if not ml and not mr and l is not None and r is not None and 0<=l<r<320}
    visible = edge_position(a,axis)
    near,far = (min(a.centers,key=lambda item:abs(item[1]-y))[0] for y in (145,115))
    if not all(map(isfinite,(near,far))) or not 0<near<320:
        return reject('invalid road geometry')
    trace = trace_bend(a,axis,grid)
    pose = bend_position(a,axis,trace,grid)
    confirmed = bool(trace and prior and trace.follows(prior.bend_trace))
    left,right = pairs.get(145,(None,None))
    side = None
    edge = False
    corner = trace.sign if confirmed else 0
    if visible is False or (pose and not pose.safe):
        return reject('axis outside lane' if visible is False else 'unsafe bend position')
    close_pair = confirmed and foreground(a,axis,trace)
    if visible is True and left is not None:
        width = right-left
        if (not .75*axis.width<=width<=1.45*axis.width or not left<near<right
                or abs((left+right)/2-near)>.14*width
                or (not close_pair and sum(125<=y<=165 for y in pairs)<3)):
            return reject('unsupported corridor')
        middle = (left+right)/2
        if abs(middle-axis.near)>TRACK_LIMIT*width or abs(near-axis.near)>TRACK_LIMIT*axis.width:
            if not (vision.edge_align and confirmed and vision.driving and len(a.marks)>=3
                    and corner*(middle-axis.near)>0 and corner*(near-axis.near)>0):
                return reject('excessive deviation')
            edge = True
        if not confirmed and a.status!='VALID' and len(a.marks)<3:
            if not vision.measured_straight(a,Road(middle,far,width,axis.far_width)):
                return reject('partial without support')
            near = middle
        if not trace and prior and not prior.problem and prior.road:
            side_hint = rail_turn(axis,pairs)
            if (side_hint and side_hint*(far-axis.far)>8
                    and side_hint*(prior.road.far-axis.far)>6):
                corner = side_hint
    elif (vision.driving and visible is None and close_pair
          and abs(trace.center-axis.near)<=TRACK_LIMIT*axis.width):
        near = trace.center
    elif (vision.driving and vision.edge_align and confirmed and pose and pose.safe
          and prior.bend_pose and prior.bend_pose.safe
          and abs(pose.offset-prior.bend_pose.offset)<=.06
          and abs(pose.rail-prior.bend_pose.rail)<=24):
        near = axis.near+pose.offset*axis.width
        edge = abs(pose.offset)>TRACK_LIMIT
        side = 'right' if trace.sign<0 else 'left'
    elif (visible is None and vision.driving and vision.edge_align and confirmed
          and prior.estimate and not prior.problem and prior.estimate.corner==corner
          and len(a.marks)>=3 and abs(trace.center-axis.near)<=TRACK_LIMIT*axis.width
          and .4*axis.width<=corner*(trace.center-trace.rail)<=.8*axis.width
          and corner*(axis.near-trace.rail)>.2*axis.width):
        near = trace.center
        side = 'right' if corner<0 else 'left'
    else:
        return reject('missing measured borders')

    if confirmed:
        far = trace.dash
    lateral = near-axis.near
    heading = far-axis.far-lateral*axis.far_width/axis.width
    if (not 0<=far<320 or abs(lateral)>(RECOVERY_LIMIT if edge else TRACK_LIMIT)*axis.width
            or (corner and corner*heading<=0)):
        return reject('excessive deviation')
    road = Road(near,far,axis.width,axis.far_width)
    if not vision.driving:
        if (not three_cues(a) or corner or abs(lateral)>.08*axis.width
                or abs(heading)>.16*axis.width or not vision.measured_straight(a,road)):
            return reject('align manually before Start')
    value = SingleController.steering(lateral,heading,corner,edge)
    p = PathEstimate(road,Proposal(lateral,heading,value),bool(corner or trace),False,
                     left,right,corner)
    vision._publish_path(obs,p,None,'',trace_now=trace,pose=pose,single=side,
                         edge=p if edge else None,turn=corner if side or edge else 0,
                         paired=bool(close_pair and not side and not edge and not three_cues(a)))
