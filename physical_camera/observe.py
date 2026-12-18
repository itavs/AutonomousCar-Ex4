"""View live or recorded FPV lane estimates with vehicle control disabled."""

import argparse
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np

from .benchmark import distribution
from .feed import CameraConfig, CameraFeed
from .observation import AnalysisWorker, Calibration, live_packets, replay_packets


WINDOW = 'Ex4 | Lane observation | CONTROL DISABLED'
CYAN = (255, 220, 40)
YELLOW = (0, 235, 255)
ORANGE = (0, 150, 255)
REFERENCE = (255, 100, 230)


def draw_estimate(view, observation, calibration):
    height, width = view.shape[:2]
    reference = round(width*calibration.center_x)
    cv2.line(view, (reference, height//2), (reference, height-1), REFERENCE, 2)
    if not observation or observation.analysis is None:
        return
    result = observation.analysis
    image = observation.image
    x, y, w, h = calibration.region(image)

    def project(col, row):
        return (round((x+(col+.5)*w/320)*width/image.shape[1]-.5),
                round((y+(row+.5)*h/180)*height/image.shape[0]-.5))

    accepted = {row for _, row, _ in result.centers}
    for left, right, row, clipped_left, clipped_right in result.boundaries:
        if row in accepted:
            if not clipped_left:
                cv2.circle(view, project(left, row), 3, CYAN, -1)
            if not clipped_right:
                cv2.circle(view, project(right, row), 3, CYAN, -1)
    for (a, b, partial), (c, d, inferred) in zip(result.centers, result.centers[1:]):
        cv2.line(view, project(a, b), project(c, d), ORANGE if partial or inferred else YELLOW, 3)
    for col, row in getattr(result, 'marks', ()):
        cv2.circle(view, project(col, row), 4, (55, 220, 40), 2)
    if hasattr(result, 'samples'):
        for key, point in zip('NMF', result.samples):
            px, py = project(*point)
            cv2.circle(view, (px,py), 6, (255,255,255), 1)
            cv2.putText(view, key, (px+6,py), 0, .45, (0,0,180), 2)
        if result.extension:
            cv2.arrowedLine(view, project(*result.marks[-1]), project(*result.samples[-1]),
                            (60,50,230), 2)


def render(observation, status, fps, calibration, replay):
    image = observation.image if observation else None
    if image is None:
        raw = np.zeros((360, 640, 3), np.uint8)
    else:
        raw = cv2.cvtColor(cv2.resize(image, (640, round(640*image.shape[0]/image.shape[1]))), cv2.COLOR_RGB2BGR)
    marked = raw.copy()
    draw_estimate(marked, observation, calibration)
    view = cv2.copyMakeBorder(np.hstack((raw, marked)), 120, 0, 0, 0, cv2.BORDER_CONSTANT)
    source = 'FILE' if replay else 'LIVE CAMERA'
    state = observation.state if observation else status['phase']
    result = observation.analysis if observation else None
    values = 'Wheel: N/A    Speed: N/A'
    if result:
        values = f'Wheel: {result.wheel:.1f}%    Speed: {result.speed:.1f}%'
    metrics = f'{"Source" if replay else "Camera"} {status["measured_fps"]:.1f} FPS    Analysis {fps:.1f} FPS'
    if observation:
        age = (time.perf_counter()-observation.received)*1000
        metrics += f'    Age {age:.0f} ms    Processing {observation.processing_ms:.1f} ms    Frame {observation.sequence}'
    for text, pos, color in [
        (source+'    |    VEHICLE CONTROL DISABLED    |    Q / Esc to exit', (14, 24), ORANGE),
        (f'{state}    |    Proposed    {values}', (14, 52), (240, 240, 240)),
        (metrics, (14, 80), (210, 210, 210)),
        ('Original', (14, 110), (240, 240, 240)), ('Edges', (655, 110), CYAN),
        ('Center', (770, 110), YELLOW), ('Inferred', (895, 110), ORANGE),
        ('Vehicle axis', (1030, 110), REFERENCE),
    ]:
        cv2.putText(view, text, pos, cv2.FONT_HERSHEY_SIMPLEX, .62, color, 1, cv2.LINE_AA)
    if calibration.detector == 'board':
        cv2.putText(view, 'Board | green rings = dash candidates', (780, 52),
                    cv2.FONT_HERSHEY_SIMPLEX, .6, (55, 220, 40), 1, cv2.LINE_AA)
    if result and calibration.detector in ('continuation','kappa'):
        cv2.putText(view, f'Road {result.direction} | Steering confidence '
                    + ('high' if result.confidence[-1] else 'limited'),
                    (765,52), 0,.6, ORANGE,1,cv2.LINE_AA)
    return view


def observe(feed, packets, calibration, seconds, headless, stop):
    worker = AnalysisWorker(calibration, stop, feed)
    thread = threading.Thread(target=worker.run, args=(packets,), name='lane-analysis', daemon=True)
    start = time.perf_counter()
    previous = displayed = 0
    render_times, show_times, wait_times = [], [], []
    thread.start()
    try:
        while not stop.is_set() and (seconds is None or time.perf_counter()-start < seconds):
            current, status, fps, done = worker.snapshot(previous, timeout=.05)
            if not headless:
                begin = time.perf_counter()
                canvas = render(current, status, fps, calibration, feed is None)
                if current and current.analysis is not None:
                    status = worker.status()
                    checked = current.checked(status, time.perf_counter(), calibration.max_age)
                    if checked.analysis is None:
                        canvas = render(checked, status, fps, calibration, feed is None)
                ready = time.perf_counter()
                cv2.imshow(WINDOW, canvas)
                shown = time.perf_counter()
                key = cv2.waitKey(1)
                returned = time.perf_counter()
                render_times.append(1000*(ready-begin))
                show_times.append(1000*(shown-ready))
                wait_times.append(1000*(returned-shown))
                if current and current.sequence != previous:
                    displayed += 1
                if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            if current:
                previous = current.sequence
            if done:
                break
    finally:
        stop.set()
        thread.join(3)
        final = worker.status()
        if not headless:
            cv2.destroyAllWindows()
    if thread.is_alive():
        raise RuntimeError('Analysis did not stop in time.')
    if worker.failure:
        raise RuntimeError('Analysis input or worker failed.') from worker.failure
    count = len(worker.processing_ms)
    if not count:
        raise ValueError('No frames analyzed. Check source, Wi-Fi and exclusive access.')
    return dict(source='file' if feed is None else 'camera', control_enabled=False,
                received=final['received'], analyzed=count, skipped_before_analysis=final['received']-count,
                submitted_to_preview=displayed, states=dict(worker.counts),
                analysis_ms=distribution(worker.processing_ms), render_ms=distribution(render_times),
                imshow_ms=distribution(show_times), wait_key_ms=distribution(wait_times))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--video', type=Path, help='Replay local video at presentation time.')
    source.add_argument('--url', help='RTSP endpoint. Defaults to EX4_RTSP_URL or the project camera.')
    parser.add_argument('--center-x', type=float, default=.5, help='Vehicle axis as fraction of image width.')
    parser.add_argument('--top', type=float, help='Top crop fraction (kappa 0.30, otherwise zero).')
    parser.add_argument('--max-age', type=float, default=.25, help='Maximum observation age in seconds.')
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--detector', choices=['original', 'board', 'continuation','kappa'], default='original')
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('Expected a finite positive duration.')
    stop = threading.Event()
    try:
        calibration = Calibration(args.center_x, args.top, args.max_age, args.detector)
        if args.video:
            if not args.video.is_file():
                parser.error('Choose an existing video file.')
            session = nullcontext(None)
        else:
            config = CameraConfig(url=args.url or os.getenv('EX4_RTSP_URL', CameraConfig.url))
            session = CameraFeed(config)
        print('Observation only. Vehicle control disabled.', flush=True)
        with session as feed:
            packets = live_packets(feed, stop) if feed else replay_packets(args.video, stop)
            report = observe(feed, packets, calibration, args.seconds, args.headless, stop)
        print(json.dumps(report, indent=2))
    except KeyboardInterrupt:
        print('Observation stopped.')
    except Exception as exc:
        parser.exit(1, f'Observation failed: {exc}\n')


if __name__ == '__main__':
    main()
