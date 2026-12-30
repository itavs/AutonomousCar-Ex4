"""Measure a supervised arc from a fixed overhead video. No actuator access."""
import argparse
import json
from pathlib import Path
from uuid import uuid4

import av
import cv2
import numpy as np

from .protocol import IPHONE_THROTTLE, app_packet


def schedule(folder):
    """Use local UDP handoffs, never nominal slot numbers as timestamps."""
    report = json.loads((folder/'race.json').read_text())
    if report.get('profile') != 'MEASURE LEFT' or report['mode'] != 'physical_live':
        raise ValueError('Expected a physical MEASURE LEFT run')
    events = (json.loads(s) for s in (folder/report['log']).read_text().splitlines())
    sent = [(e['tx_s'], bytes.fromhex(e['packet_hex'])) for e in events if e.get('transmitted')]
    first = next((i for i, (_,p) in enumerate(sent) if p[10]!=128),len(sent))
    packets = sent[first:]
    if len(packets)<81 or any(p!=app_packet(128,128) for _,p in packets[80:]):
        raise ValueError('Incomplete test or missing final neutral')
    for i,(_,p) in enumerate(packets[:80]):
        drive = IPHONE_THROTTLE[i] if i<8 else 146
        turn = 80 if i>=20 and i%10!=9 else 128
        if p!=app_packet(turn,drive):
            raise ValueError(f'Unexpected packet in slot {i}')
    times = np.array([t for t,_ in packets[:81]])
    if not np.isfinite(times).all() or not np.all((np.diff(times)>0)&(np.diff(times)<.1)):
        raise ValueError('Invalid packet timing')
    return times


def measure(scale, straight, arc):
    """Positions are rear axle centre clicks in a common, overhead pixel plane."""
    metre = np.linalg.norm(np.subtract(*scale))
    if not np.isfinite(metre) or metre<100:
        raise ValueError('Use a clearly visible one metre reference of at least 100 pixels')
    def series(samples):
        t,x,y = np.asarray(samples,dtype=float).T
        points = np.column_stack((x,-y))/metre
        if not np.isfinite(samples).all() or not np.all(np.diff(t)>0):
            raise ValueError('Invalid positions or repeated video frames')
        return t,points

    t,p = series(straight)
    u,q = series(arc)
    if len(t)<4 or len(u)<8 or t[-1]-t[0]<.4 or u[-1]-u[0]<1.8:
        raise ValueError('Too few positions for the straight or arc')
    velocity,origin = np.polyfit(t,p,1)
    residual = np.linalg.norm(p-origin-t[:,None]*velocity,axis=1)
    speed = float(np.linalg.norm(velocity))
    if speed*(t[-1]-t[0])<.06 or residual.max()>.035:
        raise ValueError('Unclear straight motion or inconsistent clicks')
    # Fit one effective circle to the settled pulsed trajectory.
    design = np.column_stack((2*q,np.ones(len(q))))
    fit,_,rank,_ = np.linalg.lstsq(design,(q*q).sum(axis=1),rcond=None)
    delta = q-fit[:2]
    distances = np.linalg.norm(delta,axis=1)
    radius = float(distances.mean())
    angles = np.unwrap(np.arctan2(delta[:,1],delta[:,0]))
    sweep = float(angles[-1]-angles[0])
    rms = float(np.std(distances))
    if (rank<3 or sweep<np.deg2rad(35) or np.any(np.diff(angles)<-.05)
            or rms>min(.03,.06*radius)):
        raise ValueError('Insufficient left turn, wrong direction or poor circular fit')
    return dict(straight_m_s=speed, effective_radius_m=radius, radial_rms_m=rms,
                arc_m_s=radius*sweep/(u[-1]-u[0]), sweep_deg=float(np.rad2deg(sweep)))


TITLE = 'Offline arc measurement'


def choose(image, prompt, click=False):
    answer = []
    def mouse(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN and click and y>=42:
            answer.append((x,y-42))
    view = cv2.copyMakeBorder(image,42,0,0,0,cv2.BORDER_CONSTANT)
    cv2.putText(view,prompt,(6,28),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,255),1,cv2.LINE_AA)
    cv2.imshow(TITLE,view)
    cv2.setMouseCallback(TITLE,mouse)
    while not answer:
        key = cv2.waitKey(20)
        if key==27 or cv2.getWindowProperty(TITLE,cv2.WND_PROP_VISIBLE)<1:
            raise ValueError('Measurement cancelled')
        if not click and key in (32,13,ord('s')):
            return key
    return answer[0]


def review(video,times):
    stream = video.streams.video[0]
    stream.thread_type = 'AUTO'
    frames = iter(video.decode(stream))
    frame = None
    def at(target):
        nonlocal frame
        while frame is None or frame.time<target:
            frame = next(frames,None)
            if frame is None or frame.time is None:
                raise ValueError('Missing phone frames or timestamps')
        factor = min(1200/frame.width,660/frame.height)
        return cv2.resize(frame.to_ndarray(format='bgr24'),None,fx=factor,fy=factor,
                          interpolation=cv2.INTER_AREA)

    first = next(frames,None)
    if first is None or first.time is None:
        raise ValueError('Empty or untimed phone video')
    frame = first
    while True:
        image = at(frame.time)
        key = choose(image,'Find SYNC digits   Space: next   S: +0.5s   Enter: select   Esc: cancel')
        if key==13:
            break
        at(frame.time+(.5 if key==ord('s') else .000001))
    sync = float(input('Type the visible SYNC seconds, including decimals: '))
    if not 0<=sync<times[0]:
        raise ValueError('Select a SYNC frame before launch')
    offset = frame.time-sync
    turn = times[20]+offset
    image = at(times[0]+offset-.1)
    scale = [choose(image,f'Click end {i} of the 1 m reference',True) for i in (1,2)]
    def sample(target):
        image = at(target)
        if frame.time-target>.06:
            raise ValueError('Video gap or incorrect SYNC time')
        x,y = choose(image,'Click the same rear axle centre marker   Esc: cancel',True)
        return (frame.time-turn,x,y)
    straight = [sample(t+offset) for t in np.linspace(times[8],times[20]-.06,5)]
    response = None
    image = at(turn-.04)
    while frame.time<turn+.45:
        key = choose(image,'First visible left yaw? Space: next   Enter: yes   S: unknown')
        if key!=32:
            if key==13 and frame.time>=turn:
                response = round(1000*(frame.time-turn),1)
            break
        image = at(frame.time+.000001)
    arc = [sample(t+offset) for t in np.linspace(times[30],times[80]-.1,16)]
    return dict(sync_s=sync, video_offset_s=offset, apparent_yaw_delay_ms=response,
                metre_points=scale, straight=straight, arc=arc, **measure(scale,straight,arc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video',type=Path,help='Overhead video in the matching run directory')
    args = parser.parse_args()
    folder = args.video.parent
    try:
        times = schedule(folder)
        with av.open(str(args.video)) as video:
            result = review(video,times)
        output = folder/f'measurement-{uuid4().hex}.json'
        output.write_text(json.dumps(result,indent=2,allow_nan=False))
        print(output)
        print(json.dumps({k:v for k,v in result.items() if not isinstance(v,list)},indent=2))
    except (OSError,ValueError,KeyError,IndexError,cv2.error) as exc:
        parser.error(str(exc))
    finally:
        cv2.destroyAllWindows()


if __name__=='__main__':
    main()
