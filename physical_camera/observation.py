"""Image-only observations. No actuator interface or command queue."""

from collections import Counter, deque
from dataclasses import dataclass, field, replace
import threading
import time

import cv2
import numpy as np

from video_overlay.analysis import Analysis, LaneAnalyzer
from video_overlay.io import read_video
from .board import BoardAnalyzer
from .continuation import ContinuationAnalyzer


@dataclass(frozen=True)
class Calibration:
    center_x: float = .5
    top: float | None = None
    max_age: float = .25
    detector: str = 'original'

    def __post_init__(self):
        if self.detector not in ('original', 'board', 'continuation', 'kappa'):
            raise ValueError('Unknown lane detector.')
        if self.top is None:
            object.__setattr__(self, 'top', .30 if self.detector == 'kappa' else 0.)
        if not (.3 <= self.center_x <= .7 and 0 <= self.top <= .5 and 0 < self.max_age <= 1):
            raise ValueError('Use center-x 0.3–0.7, top 0–0.5 and max-age in (0, 1] seconds.')

    def region(self, image):
        height, width = image.shape[:2]
        middle = round(width*self.center_x)
        radius = min(middle, width-middle)
        return middle-radius, round(height*self.top), 2*radius, height-round(height*self.top)


@dataclass(frozen=True)
class Observation:
    sequence: int
    attempt: int
    received: float
    image: np.ndarray | None
    analysis: Analysis | None
    processing_ms: float
    state: str
    grid: np.ndarray | None = field(default=None, kw_only=True, repr=False, compare=False)

    def checked(self, status, now, max_age):
        if status['phase'] != 'live' or self.attempt != status['attempts']:
            return replace(self, analysis=None, state=status['phase'] if status['phase'] != 'live' else 'reconnecting')
        if not 0 <= now-self.received <= max_age:
            return replace(self, analysis=None, state='STALE')
        return self


class Observer:
    def __init__(self, calibration):
        self.calibration = calibration
        self.keep_grid = False
        self.image_only = False
        self.analyzer = None
        self.previous = None
        self.attempt = None
        self.shape = None

    def process(self, packet, timestamp):
        start = time.perf_counter()
        image = packet['image']
        received = packet['received']
        attempt = packet['attempt']
        result = None
        small = None
        state = 'INVALID'
        if (not isinstance(image, np.ndarray) or image.dtype != np.uint8 or image.ndim != 3
                or image.shape[2] != 3 or min(image.shape[:2]) < 32):
            image = None
        elif not 0 <= start-received <= self.calibration.max_age:
            state = 'STALE'
        elif self.image_only:
            # Full-frame consumers run their own detector after publication.
            state = 'IMAGE'
        else:
            if (self.analyzer is None or self.attempt != attempt or self.shape != image.shape
                    or not 0 < received-self.previous <= self.calibration.max_age):
                factory = dict(board=BoardAnalyzer, original=LaneAnalyzer,
                               continuation=ContinuationAnalyzer,
                               kappa=lambda: ContinuationAnalyzer(kappa=True))
                self.analyzer = factory[self.calibration.detector]()
            self.previous, self.attempt, self.shape = received, attempt, image.shape
            x, y, width, height = self.calibration.region(image)
            small = cv2.resize(image[y:y+height, x:x+width], (320, 180), interpolation=cv2.INTER_AREA)
            candidate = self.analyzer.update(small, timestamp)
            if (candidate.status in ('VALID', 'PARTIAL') and candidate.wheel is not None
                    and 0 <= candidate.wheel <= 100 and 0 <= candidate.speed <= 100):
                result = candidate
                state = candidate.status
        end = time.perf_counter()
        if end-received > self.calibration.max_age:
            state, result = 'STALE', None
        # Preserve LaneAnalyzer's bounded width history across brief visual loss.
        # A malformed input or expired frame breaks continuity.
        if image is None or state == 'STALE':
            self.analyzer = None
        return Observation(packet['sequence'], attempt, received, image, result, (end-start)*1000, state,
                           grid=small if self.keep_grid else None)


def live_packets(feed, stop):
    sequence = 0
    while not stop.is_set():
        packet = feed.next(sequence, timeout=.05)
        if packet is not None:
            sequence = packet['sequence']
            yield packet, packet['received']


def replay_packets(path, stop):
    start = None
    for sample in read_video(path):
        image = sample.frame.to_ndarray(format='rgb24', threads=1)
        if start is None:
            start = time.perf_counter()-sample.seconds
        if stop.wait(max(0, start+sample.seconds-time.perf_counter())):
            break
        yield dict(sequence=sample.index+1, attempt=1, image=image,
                   received=time.perf_counter()), sample.seconds


def rate(times):
    if len(times) < 2 or times[-1] == times[0]:
        return 0.
    return (len(times)-1)/(times[-1]-times[0])


class AnalysisWorker:
    """Publish one matched image/result pair. Never wait for a renderer."""

    def __init__(self, calibration, stop, feed=None):
        self.observer = Observer(calibration)
        self.stop = stop
        self.feed = feed
        self.changed = threading.Condition()
        self._latest = None
        self.done = False
        self.failure = None
        self.counts = Counter()
        self.processing_ms = []
        self.completed = deque(maxlen=50)
        self.arrivals = deque(maxlen=50)

    def status(self):
        if self.feed is not None:
            return self.feed.status()
        return dict(phase='live', attempts=1, measured_fps=rate(self.arrivals),
                    received=self._latest.sequence if self._latest else 0)

    def run(self, packets):
        try:
            for packet, timestamp in packets:
                if self.stop.is_set():
                    break
                observation = self.observer.process(packet, timestamp)
                with self.changed:
                    now = time.perf_counter()
                    self._latest = observation.checked(self.status(), now, self.observer.calibration.max_age)
                    self.counts[self._latest.state] += 1
                    self.processing_ms.append(observation.processing_ms)
                    self.completed.append(now)
                    self.arrivals.append(packet['received'])
                    self.changed.notify_all()
        except Exception as exc:
            self.failure = exc
        finally:
            with self.changed:
                self.done = True
                self.changed.notify_all()

    def snapshot(self, previous=0, timeout=0.):
        with self.changed:
            self.changed.wait_for(lambda: self.done or (self._latest and self._latest.sequence > previous), timeout)
            if self.failure:
                raise RuntimeError('Analysis input or worker failed.') from self.failure
            status = self.status()
            now = time.perf_counter()
            latest = self._latest
            if latest:
                latest = latest.checked(status, now, self.observer.calibration.max_age)
            fps = rate(self.completed) if latest and now-latest.received <= self.observer.calibration.max_age else 0.
            return latest, status, fps, self.done
