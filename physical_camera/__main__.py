"""Preview or record one read-only physical camera feed."""

import argparse
from datetime import datetime
import math
import os
from pathlib import Path
import signal
import threading
import time
import uuid

import cv2
import numpy as np

from .feed import CameraConfig, CameraFeed
from .recording import CameraRecording


WINDOW = 'Ex4 | Physical FPV'
ROOT = Path(__file__).resolve().parents[1]


def describe(status, image, received_at):
    size = 'waiting' if image is None else f'{image.shape[1]}x{image.shape[0]}'
    age = 'n/a' if received_at is None else f'{(time.perf_counter()-received_at)*1000:.0f} ms'
    return (f"{status['phase']} | attempt {status['attempts']} | {size} | "
            f"{status['measured_fps']:.1f} FPS measured | received {status['received']} | frame age {age}")


def preview(image, text, recording):
    if image is None:
        view = np.zeros((540, 960, 3), np.uint8)
    else:
        view = cv2.resize(image, (960, max(1, round(960*image.shape[0]/image.shape[1]))))
        view = cv2.cvtColor(view, cv2.COLOR_RGB2BGR)
    view = cv2.copyMakeBorder(view, 66, 0, 0, 0, cv2.BORDER_CONSTANT)
    cv2.putText(view, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, .52, (255,255,255), 1, cv2.LINE_AA)
    mode = 'REC' if recording else 'Preview'
    cv2.putText(view, mode+' | Camera only | Q or Esc to finish', (10, 52),
                cv2.FONT_HERSHEY_SIMPLEX, .56, (100,210,255), 1, cv2.LINE_AA)
    cv2.imshow(WINDOW, view)
    return cv2.waitKey(1) in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1


def run(config, seconds, output, headless, stop):
    clip = CameraRecording(output) if output else None
    if clip:
        print(f'Recording directory: {clip.directory}', flush=True)
    image = None
    received_at = None
    sequence = 0
    start = last_log = time.perf_counter()
    phase = None
    try:
        with CameraFeed(config) as feed:
            while not stop.is_set() and (seconds is None or time.perf_counter()-start < seconds):
                packet = feed.next(sequence, timeout=.05)
                if packet is not None:
                    sequence = packet['sequence']
                    image = packet['image']
                    received_at = packet['received']
                    if clip:
                        clip.add(packet)
                status = feed.status()
                text = describe(status, image, received_at)
                if phase != status['phase'] or time.perf_counter()-last_log >= 1:
                    print(text, flush=True)
                    last_log = time.perf_counter()
                    phase = status['phase']
                if not headless and preview(image, text, clip):
                    break
            stopped = time.perf_counter()
            status = feed.status()
            final_text = describe(status, image, received_at)
        if not sequence:
            raise ValueError('No frames received. Check car Wi-Fi, URL and exclusive camera access.')
        print(final_text, flush=True)
        if clip:
            print('Verifying recorded frame timing...', flush=True)
            path = clip.finish(status, stopped)
            print(f'Verified {len(clip.events)} frames: {path}')
    finally:
        if not headless:
            cv2.destroyAllWindows()
        if clip:
            clip.abort()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default=os.getenv('EX4_RTSP_URL', CameraConfig.url))
    parser.add_argument('--open-ms', type=int, default=5000)
    parser.add_argument('--read-ms', type=int, default=5000)
    parser.add_argument('--stale-s', type=float, default=1.)
    parser.add_argument('--retry-s', type=float, default=1.)
    parser.add_argument('--record', action='store_true', help='Save camera-only video under runs/.')
    parser.add_argument('--headless', action='store_true', help='Print metrics without a preview window.')
    parser.add_argument('--seconds', type=float, help='Wall time including connection attempts.')
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('Use a finite positive duration.')
    output = None
    if args.record:
        name = datetime.now().strftime('camera-%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:8]
        output = ROOT/'runs'/name
    stop = threading.Event()
    previous = signal.signal(signal.SIGINT, lambda *_: stop.set())
    try:
        config = CameraConfig(args.url, args.open_ms, args.read_ms, args.stale_s, args.retry_s)
        run(config, args.seconds, output, args.headless, stop)
    except Exception as exc:
        parser.exit(1, f'Camera session failed: {exc}\nPartial recordings are unverified.\n')
    finally:
        signal.signal(signal.SIGINT, previous)


if __name__ == '__main__':
    main()
