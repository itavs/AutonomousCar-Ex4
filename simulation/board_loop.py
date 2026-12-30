"""Offline ground-plane camera and bicycle for the physical race controller."""
import argparse
import json
from uuid import uuid4
from collections import deque
from dataclasses import dataclass
from math import atan2, cos, sin, pi, exp, hypot, tan, radians, isfinite
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import cv2
import numpy as np

from physical_camera.continuation import ContinuationAnalyzer
from physical_camera.observation import Observation
from physical_camera.shadow import Road
from vehicle_control.control import SafetyController
from vehicle_control.model import VehicleConfig
from vehicle_control.racing import AppRaceLink, RaceLink, RaceVision
from vehicle_control.transport import MemorySocket

AXIS = Road(158.55,158.66,173.29,96.57)
DT = .005
SCALE = 450
WIDTH = .50


@dataclass
class Car:
    x: float
    y: float
    yaw: float = 0.
    speed: float = 0.
    angle: float = 0.

    def advance(self, steer, drive, lock, bias_deg=0.):
        speed = max(0,drive-128)*.032
        self.speed += (speed-self.speed)*(1-exp(-DT/.11))
        # Constant mechanical misalignment in the model only. The
        # controller sees its effect solely through subsequent images.
        target = radians(lock)*(steer-128)/16 + radians(bias_deg)
        self.angle += (target-self.angle)*(1-exp(-DT/.06))
        distance = self.speed*DT
        turn = distance*tan(self.angle)/.12
        self.x += distance*cos(self.yaw+turn/2)
        self.y += distance*sin(self.yaw+turn/2)
        self.yaw += turn


class Board:
    def __init__(self, radius, straight, axis):
        self.radius = radius
        self.half = straight/2
        self.length = 2*straight+2*pi*radius
        self.origin = np.rint(np.array([self.half+radius+1,radius+1])*SCALE).astype(int)
        w,h = self.origin*2
        self.paint = np.full((h,w),205,np.uint8)
        rng = np.random.default_rng(42)
        for x,y in rng.integers(0,[w,h],size=(w*h//350,2)):
            cv2.circle(self.paint,(int(x),int(y)),3,176,-1)
        for side in (-1,1):
            contour = [self.point(s,side*WIDTH/2) for s in np.arange(0,self.length,.006)]
            cv2.polylines(self.paint,[np.array(contour,np.int32)],True,23,6,cv2.LINE_AA)
        for s in np.linspace(0,self.length,round(self.length/.21),endpoint=False):
            cv2.line(self.paint,self.point(s),self.point(s+.068),25,8,cv2.LINE_AA)
        # Inverse pinhole mapping for the calibrated bottom 70 percent.
        y,x = np.indices((252,640),np.float32)
        row = (y+.5)*180/252-.5
        width = axis.width+(row-145)*(axis.width-axis.far_width)/30
        scale = WIDTH/np.maximum(width,1)
        self.forward = 166*scale+.06
        self.across = ((x+.5)/2-.5-axis.near)*scale

    def point(self,s,offset=0.):
        r,h = self.radius,self.half
        if s<2*h:
            x,y=s-h,-r-offset
        elif s<2*h+pi*r:
            a=(s-2*h)/r
            x,y=h+(r+offset)*sin(a),-(r+offset)*cos(a)
        elif s<4*h+pi*r:
            x,y=3*h+pi*r-s,r+offset
        else:
            a=(s-4*h-pi*r)/r
            x,y=-h-(r+offset)*sin(a),(r+offset)*cos(a)
        return tuple(np.rint(self.origin+SCALE*np.array([x,y])).astype(int))

    def view(self, car):
        c,s = cos(car.yaw),sin(car.yaw)
        x = self.origin[0].item()+SCALE*(car.x+c*self.forward-s*self.across)
        y = self.origin[1].item()+SCALE*(car.y+s*self.forward+c*self.across)
        image = np.full((360,640),110,np.uint8)
        image[108:] = cv2.remap(self.paint,x,y,cv2.INTER_LINEAR,borderValue=110)
        return cv2.cvtColor(image,cv2.COLOR_GRAY2RGB)

    def offset(self,x,y):
        return hypot(max(0.,abs(x)-self.half),y)-self.radius


class Sink(MemorySocket):
    steer = drive = 128

    def sendto(self,payload,destination):
        self.steer,self.drive = payload[9:11]
        return len(payload)


class Lap:
    """Evaluate the simulated body separately from image-only decisions."""
    def __init__(self, board, direction):
        self.board = board
        self.direction = direction
        self.last = 0.
        self.gates = 0
        self.clearance = WIDTH/2
        self.distance = 0.
        self.times = []
        self.exits = 0
        self.outside = False

    def observe(self, car, now):
        # Cover the 20 x 10 cm footprint with overlapping disks. Signed
        # distance to the stadium is 1-Lipschitz. Include the full border
        # thickness and an upper bound on motion between physics ticks.
        c,s = cos(car.yaw),sin(car.yaw)
        worst = max(abs(self.board.offset(car.x+j*.01*c,car.y+j*.01*s))
                    for j in range(-4,17))
        sweep = DT*car.speed*(1+.16*abs(tan(car.angle))/.12)
        gap = WIDTH/2 - worst - hypot(.05,.005) - 4/SCALE - sweep
        self.clearance = min(self.clearance,gap)
        if gap < 0 and not self.outside:
            self.exits += 1
        self.outside = gap < 0
        self.distance += car.speed*DT
        # Directed passages through four radial gates, beginning at the
        # midpoint of the top straight, crossing the bottom halfway.
        angle = atan2(car.x, -car.y*self.direction)
        if angle < 0:
            angle += 2*pi
        if (self.gates%4 < 3 and self.last < (1+self.gates%4)*pi/2 <= angle
                and angle-self.last < pi/4):
            self.gates += 1
        elif self.gates%4==3 and self.last>1.75*pi and angle<pi/4:
            self.times.append(now)
            self.gates += 1
        self.last = angle
        return gap


class Replay:
    def __init__(self, folder, board):
        import av
        self.output = av.open(str(folder/'replay.mp4'),'w')
        self.stream = self.output.add_stream('libx264', rate=25)
        self.stream.width,self.stream.height = 1120,432
        self.stream.pix_fmt = 'yuv420p'
        self.stream.options = {'preset':'veryfast','crf':'20'}
        self.board = board
        self.map = cv2.cvtColor(cv2.resize(board.paint,(480,320)),cv2.COLOR_GRAY2BGR)
        for point in (board.point(board.half),board.point(board.half+board.length/2)):
            col,row = self.pixel(point)
            cv2.line(self.map,(col,row-13),(col,row+13),(18,115,46),3)
        self.path = []

    def pixel(self, point):
        return tuple(np.rint(np.array(point)*[480,320]/(2*self.board.origin)).astype(int))

    def write(self,rgb,frame,car,lap,sink,now):
        import av
        image = np.full((432,1120,3),(36,29,19),np.uint8)
        image[:360,:640] = rgb[:,:,::-1]
        if frame.analysis:
            points = [(round(2*x),round(108+1.4*y)) for x,y,_ in frame.analysis.centers]
            cv2.polylines(image,[np.array(points,np.int32)],False,(50,220,45),2)
        elif frame.road:
            road = frame.road
            cv2.line(image,(round(2*road.near),311),(round(2*road.far),269),(50,220,45),2)
        pos = self.pixel(self.board.origin+SCALE*np.array([car.x,car.y]))
        self.path.append(pos)
        view = self.map.copy()
        cv2.polylines(view,[np.array(self.path,np.int32)],False,(200,80,15),3)
        cv2.circle(view,pos,7,(45,55,220),-1)
        image[40:360,640:] = view
        def label(msg,x,y):
            cv2.putText(image,msg,(x,y),cv2.FONT_HERSHEY_SIMPLEX,.61,(239,244,248),1,cv2.LINE_AA)
        label('SIMULATION    /    Actual model trajectory',654,26)
        label(f'{now:05.2f} s      Steering byte {sink.steer}      Throttle byte {sink.drive}',14,389)
        label(f'Gates {lap.gates}     Laps {len(lap.times)}     Min clearance {100*lap.clearance:.1f} cm',654,389)
        label('Green: road estimate on delayed FPV     |     Blue: model path     |     Red: current pose',14,417)
        for packet in self.stream.encode(av.VideoFrame.from_ndarray(image,format='bgr24')):
            self.output.mux(packet)

    def close(self):
        for packet in self.stream.encode():
            self.output.mux(packet)
        self.output.close()


def run(radius=1.5, straight=2.4, lock=21, delay=175, offset=0., direction=1,
        axis=AXIS, folder=None, app_range=False, short=False, bias_deg=0., core=None):
    if not isfinite(bias_deg) or abs(bias_deg)>5:
        raise ValueError('Expected a finite wheel bias within +/-5 degrees.')
    if short and not app_range:
        raise ValueError('The 12-second trial requires --app-range.')
    if (direction not in (1,-1) or not isinstance(delay,int) or not 0<=delay<=1000
            or delay%5 or not 0<=lock<=45 or not isfinite(offset)):
        raise ValueError("Invalid model inputs. Use 0–45 degrees and 0–1000 ms in 5 ms ticks.")
    board = Board(radius,straight,axis)
    car = Car(0,-direction*radius+offset)
    lap = Lap(board,direction)
    if core=='mobilcar':
        detector = None
    elif core=='single':
        from vehicle_control.single import KappaGeometry
        detector = KappaGeometry()
    else:
        detector = ContinuationAnalyzer(kappa=True)
    now = 0.
    feed = SimpleNamespace(status=lambda:dict(phase='live',attempts=1))
    sink = Sink()
    with TemporaryDirectory() as temp:
        vision = RaceVision(feed,Path(temp)/'frames',axis,clock=lambda:now)
        if core is not None:
            if not app_range or core not in ('anchor','anchor-direct','single','mobilcar'):
                raise ValueError('App controller simulation requires --app-range')
            link = AppRaceLink(vision,seconds=12 if short else 60,physical=False,
                               clock=lambda:now,anchor=core.startswith('anchor'),single_core=core=='single',direct=core=='anchor-direct',
                               mobilcar=core=='mobilcar',align=core!='mobilcar',edge_align=short and core!='mobilcar')
            vision.ground = True  # Exercise physical vision checks with the memory sink.
        else:
            link = (AppRaceLink(vision,seconds=12 if short else 60,physical=False,clock=lambda:now)
                    if app_range else RaceLink(vision,physical=False,clock=lambda:now))
        link.open()
        if not isinstance(link._socket, MemorySocket):
            raise RuntimeError("The simulation requires an offline memory sink.")
        link._socket = sink
        control = SafetyController(link,VehicleConfig(max_steering=1. if app_range else .25,max_throttle=1.,expiry_s=.1),
                                   trial_seconds=15,clock=lambda:now)
        history = deque(maxlen=1+delay//5)
        replay = Replay(folder,board) if folder else None
        frames = 0
        first_turn = entry = None
        approach_errors = []
        exit_time = centered = None
        turning_ticks = gap_ticks = longest_gap = 0
        reason = 'clock ended'
        try:
            for i in range(-120,12001):
                now = 1+i*DT
                history.append(Car(**vars(car)))
                if i%8==0:
                    rgb = board.view(history[0])
                    a = None
                    if detector is not None:
                        small = cv2.resize(rgb[108:],(320,180),interpolation=cv2.INTER_AREA)
                        a = detector.update(small,now)
                    vision.publish(Observation(i//8+16,1,now,rgb,a if a and a.wheel is not None else None,
                                               0.,a.status if a else 'IMAGE'))
                    frame,epoch,_ = vision.latest
                    vision.saved = vision.displayed = epoch,now
                if i==-10:
                    control.arm(focused=True,keys=set())
                if i>=-10:
                    control.check()
                    if control.armed:
                        control.straight_tick(focused=True,keys=set(),start=i==0)
                    if not control.armed:
                        reason = control.latest.reason
                        break
                if i>=0:
                    if first_turn is None and direction*(sink.steer-128)>0:
                        first_turn = i*DT
                    if entry is None and car.x >= board.half:
                        entry = i*DT
                    if entry is None or entry == i*DT:
                        # Evaluation only. The simulated rear axle starts on
                        # the straight whose center is y = -direction*radius.
                        approach_errors.append(abs(car.y + direction*radius))
                    if entry is not None and exit_time is None:
                        if car.x < board.half and direction*car.y > 0:
                            exit_time = i*DT
                        elif direction*(sink.steer-128)>0:
                            turning_ticks += 1
                            gap_ticks = 0
                        else:
                            gap_ticks += 1
                            longest_gap = max(longest_gap,gap_ticks)
                    if exit_time is not None and centered is None and sink.steer == 128:
                        centered = i*DT
                    gap = lap.observe(car,i*DT)
                    if i%8==0:
                        frames += 1
                        if replay:
                            replay.write(rgb,frame,car,lap,sink,i*DT)
                    if gap<0:
                        reason = 'body clearance lost'
                        break
                # App range spans 128 counts, legacy model spans 16.
                car.advance(sink.steer,sink.drive,lock/8 if app_range else lock,bias_deg)
        finally:
            control.shutdown()
            if replay:
                replay.close()
        result = dict(simulation_only=True, radius_m=radius, straight_m=straight, bias_deg=bias_deg,
                      lock_deg=lock, delay_ms=delay, offset_m=offset, direction=direction,
                      elapsed_s=round(now-1,3), stop=reason, frames=frames,
                      active_packets=link.active_packets, gates=lap.gates,
                      peak_request=max(map(abs,link.history),default=0.),
                      first_turn_command_s=first_turn, first_curve_entry_s=entry,
                      approach_mae_m=(float(np.mean(approach_errors)) if approach_errors else None),
                      entry_error_m=approach_errors[-1] if entry is not None else None,
                      app_range=app_range, short=short, first_curve_exit_s=exit_time,
                      centered_after_exit_s=centered, first_curve_turn_s=turning_ticks*DT,
                      longest_curve_gap_s=longest_gap*DT,
                      lap_finish_s=lap.times, exits=lap.exits, distance_m=lap.distance,
                      min_clearance_m=lap.clearance, neutral=(sink.steer,sink.drive)==(128,128))
        completed = (exit_time is not None and centered is not None and turning_ticks>0
                     if short else lap.times and lap.times[0]<60)
        result['passed'] = bool(completed and not lap.exits
                                and result['neutral'] and reason=='motor timeout'
                                and link.active_packets==(240 if short else 1200))
        if core:
            result['core'] = core
        if folder:
            (folder/'result.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--left',action='store_true',help='Mirror the corner direction')
    parser.add_argument('--app-range',action='store_true',help='Use the physical app profile in memory')
    parser.add_argument('--core',choices=('anchor','anchor-direct','single','mobilcar'),help='Replay the selected app controller in memory')
    parser.add_argument('--short',action='store_true',help='Test one curve in the 12-second app trial')
    parser.add_argument('--lock',type=float,default=21,help='Assumed degrees at full app or legacy 16-count lock')
    parser.add_argument('--delay',type=int,default=175,help='Simulated camera delay in ms')
    parser.add_argument('--offset',type=float,default=0.,help='Initial lateral displacement in metres')
    parser.add_argument('--bias-deg',type=float,default=0.,help='Constant simulated wheel bias in degrees, positive right')
    parser.add_argument('--radius',type=float,default=1.5,help='Bend radius in metres (0.5 to 3)')
    args = parser.parse_args()
    if args.core and not args.app_range:
        parser.error('--core requires --app-range')
    if not .5<=args.radius<=3:
        parser.error('Expected a bend radius between 0.5 and 3 metres.')
    cv2.setNumThreads(1)
    folder = Path('runs/board-loop')/uuid4().hex
    folder.mkdir(parents=True)
    result = run(radius=args.radius,lock=args.lock,delay=args.delay,offset=args.offset,
                 direction=-1 if args.left else 1,folder=folder,app_range=args.app_range,short=args.short,
                 bias_deg=args.bias_deg,core=args.core)
    print(json.dumps(result,indent=2))
    print(folder/'replay.mp4')
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
