"""E.4 stationary measurement and shadow steering. Camera input only."""

import argparse
from contextlib import nullcontext
from dataclasses import asdict
import json
from pathlib import Path
import threading
import time
from uuid import uuid4

import cv2
import numpy as np

from .feed import CameraConfig, CameraFeed
from .observation import AnalysisWorker, live_packets, replay_packets
from .shadow import COUNT, FAR, NEAR, PROFILE, Road, Stationary


WINDOW = 'E.4 | Stationary calibration | NO VEHICLE CONTROL'
AXIS, EDGE, DASH, CENTER = (211, 80, 255), (255, 220, 30), (35, 210, 255), (90, 245, 105)
WHITE = (240, 240, 240)


def draw_geometry(view, result, reference, road):
    h, w = view.shape[:2]
    x0, y0, rw, rh = PROFILE.region(view)

    def point(x, y):
        return round(x0+(x+.5)*rw/320-.5), round(y0+(y+.5)*rh/180-.5)

    def segment(line, color):
        cv2.line(view, point(line.x(170), 170), point(line.x(105), 105), color, 3, cv2.LINE_AA)

    cv2.line(view, (w//2, h//2), (w//2, h-1), (145, 145, 145), 1)
    if reference:
        segment(reference, AXIS)
    else:
        cv2.line(view, point(159.5, 170), point(159.5, 105), AXIS, 2)
    if result:
        for left, right, y, ml, mr in result.boundaries:
            for col, missing in ((left, ml), (right, mr)):
                if not missing:
                    cv2.circle(view, point(col, y), 4, EDGE, -1)
        marks = getattr(result, 'marks', ())
        for x, y in marks:
            cv2.circle(view, point(x, y), 6, DASH, 2)
        for a, b in zip(marks, marks[1:]):
            cv2.line(view, point(*a), point(*b), DASH, 2)
    if road:
        cv2.line(view, point(road.near, NEAR), point(road.far, FAR), CENTER, 4, cv2.LINE_AA)
        for y in (NEAR, FAR):
            cv2.drawMarker(view, point(road.x(y), y), CENTER, cv2.MARKER_DIAMOND, 18, 2)


def describe(proposal):
    if proposal is None:
        return 'Lateral --    Heading --    Shadow correction N/A'
    v = proposal.correction_pct
    side = 'RIGHT' if v > 0 else 'LEFT' if v < 0 else 'CENTER'
    return (f'Lateral {proposal.lateral_px:+.1f} px    Heading {proposal.heading_px:+.1f} px'
            f'    Shadow {side}  {v:+.1f}%')


def render(obs, session, source):
    frame = np.zeros((540, 960, 3), np.uint8)
    if obs and obs.image is not None and obs.state in ('VALID', 'PARTIAL', 'INVALID'):
        frame = cv2.cvtColor(cv2.resize(obs.image, (960, 540)), cv2.COLOR_RGB2BGR)
    draw_geometry(frame, obs.analysis if obs else None, session.reference, session.road)
    canvas = cv2.copyMakeBorder(frame, 110, 72, 0, 0, cv2.BORDER_CONSTANT, value=(33, 26, 22))

    def text(x, y, message, color=WHITE, size=.60):
        cv2.putText(canvas, message, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 2, cv2.LINE_AA)

    state = obs.state if obs else 'WAITING'
    text(16, 28, f'{source}   /   CONTROL DISABLED   /   {state}', DASH)
    text(16, 62, describe(session.proposal), CENTER if session.proposal else WHITE, .68)
    text(16, 94, 'Vehicle axis' if session.reference else 'Axis (assumed)', AXIS)
    text(235, 94, 'Borders', EDGE)
    text(390, 94, 'Dash trace', DASH)
    text(590, 94, 'Edge midpoint', CENTER)
    progress = f'{session.pose} {len(session.samples)}/{COUNT}    ' if session.pose else ''
    text(16, 677, progress+session.message)
    text(16, 706, 'C  Center     L  Car left     R  Car right     S  Save     X  Reset     Esc  Exit', EDGE)
    return canvas


def save(session, root=Path('runs/calibration')):
    if session.pose or set(session.checks) != {'L', 'R'} or not session.reference:
        session.message = 'Complete C, L and R before saving'
        return None
    root.mkdir(parents=True, exist_ok=True)
    path = root / f'axis-{uuid4().hex}.json'
    report = dict(mode='stationary_shadow', reference=asdict(session.reference),
                  checks={k: asdict(v) for k,v in session.checks.items()},
                  profile=asdict(PROFILE), samples_per_pose=COUNT, control_enabled=False)
    with path.open('x', encoding='utf-8') as output:
        json.dump(report, output, indent=2)
    session.message = 'Saved locally. See PowerShell for the file path'
    print(path, flush=True)
    return path


def load_reference(path):
    report = json.loads(path.read_text(encoding='utf-8'))
    if (report.get('mode') != 'stationary_shadow' or report.get('profile') != asdict(PROFILE)
            or set(report.get('checks', {})) != {'L', 'R'}):
        raise ValueError('Expected a completed stationary calibration for this camera profile.')
    ref = Road(**report['reference'])
    if not (0 < ref.near < 320 and 0 < ref.far < 320 and 30 <= ref.width <= 320
            and .3 < ref.far_width/ref.width < .82):
        raise ValueError('Invalid reference geometry.')
    return ref


def run(feed, video, reference=None):
    stop = threading.Event()
    packets = live_packets(feed, stop) if feed else replay_packets(video, stop)
    worker = AnalysisWorker(PROFILE, stop, feed)
    thread = threading.Thread(target=worker.run, args=(packets,), daemon=True)
    session = Stationary(reference)
    previous = 0
    thread.start()
    try:
        while True:
            obs, status, _, done = worker.snapshot(previous, timeout=.03)
            session.observe(obs)
            if obs:
                previous = obs.sequence
            source = 'FILE' if video else f"FPV {status['measured_fps']:.1f} fps"
            cv2.imshow(WINDOW, render(obs, session, source))
            key = cv2.waitKey(1) & 255
            if done or key in (27, 32, ord('q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            action = chr(key).upper()
            if action in ('C', 'L', 'R'):
                session.begin(action)
            elif action == 'X':
                session = Stationary()
            elif action == 'S':
                if video:
                    session.message = 'File rehearsal only. Save from live stationary poses'
                else:
                    save(session)
    finally:
        stop.set()
        thread.join(3)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--video', type=Path, help='Rehearse from a file without opening RTSP')
    parser.add_argument('--url', default=CameraConfig.url)
    parser.add_argument('--reference', type=Path, help='Use a saved stationary axis for shadow viewing')
    args = parser.parse_args()
    print('Park the car. Keep drive programs closed. Observation only.', flush=True)
    axis = load_reference(args.reference) if args.reference else None
    camera = nullcontext(None) if args.video else CameraFeed(CameraConfig(url=args.url, stale_s=PROFILE.max_age))
    with camera as feed:
        run(feed, args.video, axis)
