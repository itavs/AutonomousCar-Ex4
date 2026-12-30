"""Straight trial camera recording and optional Kappa permission."""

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


class TimedCamera:
    """Passive E.3 recorder. Reads the latest RGB packet independently of Tk."""

    def __init__(self, feed, directory):
        self.feed = feed
        self.record = CameraRecording(directory)
        self.stop = Event()
        self.worker = Thread(target=self._write, name='timed-recorder', daemon=True)
        self.error = None

    def start(self, origin):
        self.origin = origin
        self.worker.start()

    def _write(self):
        previous = 0
        try:
            while not self.stop.is_set():
                packet = self.feed.next(previous, timeout=.05)
                if packet is None:
                    continue
                previous = packet['sequence']
                self.record.add(packet)
                self.record.events[-1]['received_s'] = packet['received'] - self.origin
        except Exception as exc:
            self.error = f'Camera recording failed ({type(exc).__name__})'

    def finish(self, *, physical):
        self.stop.set()
        self.worker.join()
        try:
            if self.error:
                raise RuntimeError(self.error)
            if not self.record.events:
                print('No camera frames received. Command log only.')
                return
            stopped, status, _ = self.feed.snapshot()
            path = self.record.finish(status, stopped,
                                      mode='timed_ground' if physical else 'timed_rehearsal')
            print(f'Video timing verified: {path}')
            return path
        except Exception:
            self.record.abort()
            raise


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

    reason = staticmethod(lane_reason)
    ready_reason = 'straight'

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

    def gate_reason(self, obs):
        return self.reason(obs)

    def continuous(self, prior, obs, count):
        return prior.sequence + 1 == obs.sequence

    def publish(self, obs):
        prior, epoch, count = self.latest or (None, 1, 0)
        if prior and (getattr(prior, 'manual', False) != getattr(obs, 'manual', False)
                      or prior.attempt != obs.attempt
                      or not 0 < obs.received - prior.received <= AGE_S
                      or not self.continuous(prior, obs, count)):
            epoch, count = epoch + 1, 0
        if self.gate_reason(obs) != self.ready_reason:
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
        reason = self.gate_reason(obs)
        if self.stop.is_set() or self.done.is_set():
            reason = 'pipeline failed'
        elif (status['phase'] != 'live' or status['attempts'] != obs.attempt
              or not 0 <= now - obs.received <= AGE_S):
            reason = 'camera lost or stale'
        elif reason == self.ready_reason:
            if count < MIN_FRAMES:
                reason = 'stabilizing'
            elif shown is None or shown[0] != epoch or not 0 <= now - shown[1] <= AGE_S:
                reason = 'preview stale'
            elif saved is None or saved[0] != epoch or not 0 <= now - saved[1] <= AGE_S:
                reason = 'recorder lag'
        evidence = dict(frame_sequence=obs.sequence, camera_attempt=obs.attempt,
                        gate=reason, lane_epoch=epoch, lane_age_ms=(now-obs.received)*1000)
        return (epoch if reason == self.ready_reason else None), evidence

    def process_packet(self, packet, timestamp):
        """Vision thread only. Control reads the published snapshot."""
        started = time.perf_counter()
        obs = self.observer.process(packet, timestamp)
        self.publish(obs)
        self.pending.put_nowait((*self.latest,(time.perf_counter()-started)*1000))

    def _read(self):
        try:
            for packet, timestamp in live_packets(self.feed, self.stop):
                self.process_packet(packet, timestamp)
        except Full:
            self.error = 'Recorder queue full'
        except Exception as exc:
            self.error = f'Camera or detector failed ({type(exc).__name__})'
        finally:
            self.done.set()

    def _write(self):
        try:
            while not self.done.is_set() or not self.pending.empty():
                try:
                    obs, epoch, _, *timing = self.pending.get(timeout=.05)
                except Empty:
                    continue
                self.record.add(dict(sequence=obs.sequence, attempt=obs.attempt,
                                     received=obs.received, image=obs.image))
                if obs.grid is not None:
                    # Save the exact pre-encoder detector input on the writer
                    # thread. MP4 decoding can change thin boundary pixels.
                    name = f'grid/{obs.sequence:08d}.png'
                    target = self.record.directory/name
                    target.parent.mkdir(exist_ok=True)
                    ok, png = cv2.imencode('.png', obs.grid[:,:,::-1],
                                           [cv2.IMWRITE_PNG_COMPRESSION, 1])
                    if not ok:
                        raise RuntimeError('Cannot encode detector input')
                    target.write_bytes(png.tobytes())
                    self.record.events[-1]['grid'] = name
                a = obs.analysis
                self.record.events[-1].update(
                    received_s=obs.received-self.origin, lane=obs.state, lane_epoch=epoch,
                    reason=self.reason(obs), direction=a.direction if a else None,
                    wheel_proposal=float(a.wheel) if a else None, processing_ms=obs.processing_ms,
                    pipeline_ms=timing[0] if timing else None,
                    samples=[[float(x), float(y)] for x, y in a.samples] if a else [],
                    confident=bool(a and a.confidence[-1]), conflict=bool(a and a.conflict))
                if hasattr(obs, 'proposal'):
                    self.record.events[-1].update(
                        shadow=vars(obs.proposal) if obs.proposal else None,
                        boundaries=[[float(l), float(r), y] for l,r,y,ml,mr in a.boundaries
                                    if not ml and not mr] if a else [])
                if getattr(obs, 'anchor_result', None) is not None and obs.analysis is None:
                    cmd = obs.anchor_result
                    self.record.events[-1].update(engine_state=cmd.state, detector_tier=int(cmd.tier),
                                                  wheel_proposal=cmd.wheel, speed_proposal=cmd.speed)
                if hasattr(obs, 'marker'):
                    self.record.events[-1].update(marker=obs.marker, road=vars(obs.road) if obs.road else None,
                        limited=obs.estimate.limited if obs.estimate else True)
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


class SlowVision(StraightVision):
    """Require fresh downward motion of road features during the longer trial."""

    anchor = None
    progress = None

    @staticmethod
    def reason(obs):
        reason = lane_reason(obs)
        if reason == 'straight' and abs(obs.analysis.samples[0][0] - 159.5) > 16:
            return 'off center'
        return reason

    @staticmethod
    def advancing(previous, current):
        points = cv2.goodFeaturesToTrack(previous, 60, .02, 5)
        if points is None or len(points) < 4:
            return False
        moved, ok, error = cv2.calcOpticalFlowPyrLK(previous, current, points, None,
                                                   winSize=(15, 15), maxLevel=2)
        valid = (ok[:, 0] == 1) & (error[:, 0] < 12)
        flow = (moved - points)[valid, 0]
        if len(flow) < 4:
            return False
        dx, dy = flow.T
        # Forward motion projects toward the bottom in the lower center of the image.
        return bool(np.mean((dy >= .75) & (dy <= 15) & (np.abs(dx) < 1.5 * dy)) >= .6)

    def publish(self, obs):
        super().publish(obs)
        self.update_progress(obs)

    def update_progress(self, obs):
        _, epoch, count = self.latest
        if not count:
            self.anchor = self.progress = None
            return
        if self.anchor is not None and obs.received - self.anchor[1] < .12:
            return
        small = cv2.resize(obs.image, (640, 360), interpolation=cv2.INTER_AREA)
        road = cv2.cvtColor(small[245:355, 240:400], cv2.COLOR_RGB2GRAY)
        if self.anchor is not None:
            old_epoch, received, previous = self.anchor
            if old_epoch == epoch and obs.received - received <= AGE_S and self.advancing(previous, road):
                self.progress = (epoch, obs.received)
        self.anchor = (epoch, obs.received, road)

    def __call__(self):
        session, evidence = super().__call__()
        progress = self.progress
        evidence['progress_age_ms'] = (
            (self.clock() - progress[1])*1000 if progress and progress[0] == session else None)
        return session, evidence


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


class SyntheticRoll(SyntheticStraight):
    """Add low-contrast moving road texture to the offline straight fixture."""

    shift = 0

    def read(self):
        ok, image = super().read()
        self.shift = (self.shift + 2) % 52
        for col in (534, 574, 694, 734):
            for row in range(492 + self.shift, 718, 52):
                image[row:row + 10, col:col + 10] = 130
        return ok, image
