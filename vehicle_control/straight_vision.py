"""E.1 Kappa permission and private evidence. No command generation here."""

from queue import Queue, Full, Empty
from threading import Event, Thread
import time

import cv2
import numpy as np

from physical_camera.observation import Calibration, Observer, live_packets
from physical_camera.recording import CameraRecording


AGE_S = .20
CALIBRATION = Calibration(detector='kappa', max_age=AGE_S)
MIN_FRAMES = 3


def lane_reason(obs):
    a = obs.analysis
    if obs.state != 'VALID':
        return obs.state
    if a is None:
        return 'INVALID'
    if a.direction != 'S' or a.conflict or not a.confidence[-1]:
        return 'turn or uncertain'
    return 'straight'


class StraightVision:
    """Keep perception independent of Tk and compression. Latch gaps across UI polls."""

    def __init__(self, feed, directory, *, clock=time.perf_counter):
        self.feed = feed
        self.record = CameraRecording(directory)
        self.clock = clock
        self.observer = Observer(CALIBRATION)
        self.latest = self.displayed = self.saved = None
        self.error = None
        self.stop = Event()
        self.done = Event()
        self.pending = Queue(maxsize=8)
        self.reader = Thread(target=self._read, name='straight-kappa')
        self.writer = Thread(target=self._write, name='straight-video')

    def publish(self, obs):
        prior, epoch, count = self.latest or (None, 1, 0)
        if prior and (prior.attempt != obs.attempt or prior.sequence + 1 != obs.sequence
                      or not 0 < obs.received - prior.received <= AGE_S):
            epoch, count = epoch + 1, 0
        if lane_reason(obs) != 'straight':
            epoch, count = epoch + 1, 0
        else:
            count += 1
        self.latest = (obs, epoch, count)

    def __call__(self):
        """Return a continuity ID only for fresh, recorded and displayed straight evidence."""
        latest, shown, saved = self.latest, self.displayed, self.saved
        if self.error:
            return None, dict(gate=self.error)
        if latest is None:
            return None, dict(gate='waiting for camera')
        obs, epoch, count = latest
        status = self.feed.status()
        now = self.clock()
        reason = lane_reason(obs)
        if self.stop.is_set() or self.done.is_set():
            reason = 'pipeline failed'
        elif (status['phase'] != 'live' or status['attempts'] != obs.attempt
              or not 0 <= now - obs.received <= AGE_S):
            reason = 'camera lost or stale'
        elif reason == 'straight':
            if count < MIN_FRAMES:
                reason = 'stabilizing'
            elif shown is None or shown[0] != epoch or not 0 <= now - shown[1] <= AGE_S:
                reason = 'preview stale'
            elif saved is None or saved[0] != epoch or not 0 <= now - saved[1] <= AGE_S:
                reason = 'recorder lag'
        evidence = dict(frame_sequence=obs.sequence, camera_attempt=obs.attempt,
                        gate=reason, lane_epoch=epoch, lane_age_ms=(now-obs.received)*1000)
        return (epoch if reason == 'straight' else None), evidence

    def _read(self):
        try:
            for packet, timestamp in live_packets(self.feed, self.stop):
                obs = self.observer.process(packet, timestamp)
                self.publish(obs)
                self.pending.put_nowait(self.latest)
        except Full:
            self.error = 'Recorder queue full'
        except Exception as exc:
            self.error = f'Camera or Kappa failed ({type(exc).__name__})'
        finally:
            self.done.set()

    def _write(self):
        try:
            while not self.done.is_set() or not self.pending.empty():
                try:
                    obs, epoch, _ = self.pending.get(timeout=.05)
                except Empty:
                    continue
                self.record.add(dict(sequence=obs.sequence, attempt=obs.attempt,
                                     received=obs.received, image=obs.image))
                a = obs.analysis
                self.record.events[-1].update(
                    received_s=obs.received-self.origin, lane=obs.state, lane_epoch=epoch,
                    reason=lane_reason(obs), direction=a.direction if a else None,
                    wheel_proposal=float(a.wheel) if a else None, processing_ms=obs.processing_ms,
                    samples=[[float(x), float(y)] for x, y in a.samples] if a else [],
                    confident=bool(a and a.confidence[-1]), conflict=bool(a and a.conflict))
                if len(self.record.events) >= 2:
                    self.saved = (epoch, obs.received)
        except Exception as exc:
            self.error = f'Video recording failed ({type(exc).__name__})'
            self.stop.set()

    def start(self, origin):
        self.origin = origin
        self.reader.start()
        self.writer.start()

    def finish(self, *, physical):
        self.stop.set()
        self.reader.join()
        self.writer.join()
        try:
            if self.error:
                raise RuntimeError(self.error)
            if not self.record.events:
                raise RuntimeError('No video frames. Trial incomplete.')
            return self.record.finish(self.feed.status(), self.clock(),
                                      mode='straight_ground' if physical else 'straight_rehearsal')
        except Exception:
            self.record.abort()
            raise


class SyntheticStraight:
    """Moving timestamp bar above the Kappa crop. No camera or network."""

    def __init__(self, config):
        image = np.full((180, 320, 3), 155, np.uint8)
        image[:120] = 90
        for sign in (-1, 1):
            cv2.line(image, (160+40*sign, 128), (160+130*sign, 179), (10,)*3, 1)
        for y, w, h in [(130, 3, 4), (137, 4, 5), (151, 6, 10), (176, 6, 8)]:
            image[y-h//2:y+h//2, 160-w//2:160+w//2] = 15
        self.image = cv2.resize(image, (1280, 720))
        self.x = 0

    def isOpened(self):
        return True

    def read(self):
        time.sleep(.04)
        image = self.image.copy()
        image[:30, self.x:self.x+30] = (0, 240, 180)
        self.x = (self.x+20) % 1240
        return True, image

    def release(self):
        pass
