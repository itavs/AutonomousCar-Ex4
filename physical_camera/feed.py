"""Single-owner RTSP reader with a one-frame RGB mailbox."""

from collections import deque
from dataclasses import dataclass, field
import math
import threading
import time
from urllib.parse import urlsplit

import av
import cv2

from .receiver import LowDelayCapture


@dataclass(frozen=True)
class CameraConfig:
    url: str = field(default='rtsp://172.16.11.1/live/ch00_1', repr=False)
    open_ms: int = 5000
    read_ms: int = 5000
    stale_s: float = 1.0
    retry_s: float = 1.0
    mode: str = 'low-latency'
    transport: str | None = None

    def __post_init__(self):
        address = urlsplit(self.url)
        if self.mode not in ('baseline', 'low-latency') or self.transport not in (None, 'tcp', 'udp'):
            raise ValueError('Unknown receiver mode or RTSP transport.')
        if self.mode == 'baseline' and self.transport is not None:
            raise ValueError('Explicit transport selection requires low-latency mode.')
        if self.mode == 'low-latency' and self.transport is None:
            object.__setattr__(self, 'transport', 'tcp')
        if address.scheme != 'rtsp' or not address.hostname:
            raise ValueError('Expected an RTSP camera URL.')
        if not all(isinstance(v, int) and 0 < v <= 2**31-1 for v in (self.open_ms, self.read_ms)):
            raise ValueError('Open and read timeouts must be positive integer milliseconds.')
        if not all(math.isfinite(v) and 0 < v <= 86400 for v in (self.stale_s, self.retry_s)):
            raise ValueError('Stale and retry intervals must be positive and at most one day.')


def open_camera(config):
    if config.mode == 'low-latency':
        return LowDelayCapture(config)
    return cv2.VideoCapture(config.url, cv2.CAP_FFMPEG, [
        cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, config.open_ms,
        cv2.CAP_PROP_READ_TIMEOUT_MSEC, config.read_ms,
    ])


class CameraFeed:
    """Match the simulation feed's next(previous, timeout) and RGB packet fields."""

    def __init__(self, config, opener=open_camera):
        self.config = config
        self.opener = opener
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._run, name='rtsp-reader', daemon=True)
        self.phase = 'connecting'
        self.latest = None
        self.sequence = 0
        self.attempts = 0
        self.times = deque(maxlen=512)
        self.failure = None
        self.first_received = None
        self.max_gap = 0.
        self.stalls = 0
        self.connections = 0
        self.codec = None

    def __enter__(self):
        self.worker.start()
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        self.stop.set()
        with self.condition:
            self.condition.notify_all()
        if self.worker.ident is not None:
            timeout = max(self.config.open_ms, self.config.read_ms)/1000 + 1
            if self.config.mode == 'low-latency':
                timeout += 2*self.config.read_ms/1000  # last demux and native close
            self.worker.join(timeout)
            if self.worker.is_alive():
                raise RuntimeError('Camera backend exceeded its timeout during shutdown.')

    def _run(self):
        try:
            while not self.stop.is_set():
                with self.condition:
                    self.attempts += 1
                    self.phase = 'connecting' if self.attempts == 1 else 'reconnecting'
                    self.times.clear()
                try:
                    self._session()
                except (cv2.error, av.error.FFmpegError, OSError):
                    reason = 'camera I/O error'
                else:
                    reason = 'stream interrupted' if self.times else 'no frames'
                with self.condition:
                    self.phase = reason + ' - retrying'
                self.stop.wait(self.config.retry_s)
        except Exception as exc:
            self.failure = exc
        finally:
            with self.condition:
                self.phase = 'stopped'
                self.condition.notify_all()

    def _session(self):
        capture = self.opener(self.config)
        try:
            if not capture.isOpened():
                return
            codec = getattr(capture, 'codec', None)
            if codec is None and hasattr(capture, 'get'):
                code = int(capture.get(cv2.CAP_PROP_FOURCC))
                if 0 < code <= 0xffffffff:
                    codec = code.to_bytes(4, 'little').decode('ascii', errors='replace').strip('\0')
            while not self.stop.is_set():
                ok, pixels = capture.read()
                received = time.perf_counter()
                if not ok or pixels is None or not pixels.size or self.stop.is_set():
                    return
                image = pixels if self.config.mode == 'low-latency' else cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
                image.flags.writeable = False
                with self.condition:
                    if not self.times:
                        self.connections += 1
                        self.codec = codec
                    if self.latest is None:
                        self.first_received = received
                    else:
                        gap = received - self.latest['received']
                        self.max_gap = max(self.max_gap, gap)
                        self.stalls += int(gap > self.config.stale_s)
                    self.sequence += 1
                    self.phase = 'live'
                    self.times.append(received)
                    while len(self.times) > 1 and self.times[0] < received - 2:
                        self.times.popleft()
                    self.latest = dict(sequence=self.sequence, received=received, image=image,
                                       attempt=self.attempts)
                    self.condition.notify_all()
        finally:
            capture.release()

    def _fresh(self):
        return (self.phase == 'live' and self.latest is not None and
                time.perf_counter() - self.latest['received'] <= self.config.stale_s)

    def next(self, previous, timeout=1.):
        with self.condition:
            self.condition.wait_for(lambda: self.stop.is_set() or self.phase == 'stopped'
                                    or (self.sequence > previous and self._fresh()), timeout)
            if self.failure:
                raise RuntimeError('Camera reader failed.') from self.failure
            if self.stop.is_set() or self.sequence <= previous or not self._fresh():
                return None
            return self.latest

    def status(self):
        with self.condition:
            phase = self.phase
            age = None if self.latest is None else time.perf_counter() - self.latest['received']
            if phase == 'live' and not self._fresh():
                phase = 'STALE'
            fps = 0.
            if phase == 'live' and len(self.times) > 1:
                span = self.times[-1] - self.times[0]
                if span > 0:
                    fps = (len(self.times)-1) / span
            return dict(phase=phase, received=self.sequence, attempts=self.attempts,
                        age_s=age, measured_fps=fps, codec=self.codec, mode=self.config.mode,
                        transport=self.config.transport or 'backend default',
                        reconnects=max(0, self.connections-1), stalls=self.stalls, max_gap_s=self.max_gap)

    def snapshot(self):
        """Keep the benchmark cutoff, counters and startup timestamp consistent."""
        with self.condition:
            return time.perf_counter(), self.status(), self.first_received
