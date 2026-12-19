"""Verified camera-only clips for subsequent recorded analysis."""

from fractions import Fraction
import json
from pathlib import Path

import av
import cv2

from video_overlay.io import Sample, VideoWriter, stamp, verify


class CameraRecording:
    time_base = Fraction(1, 1_000_000)

    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.partial = self.directory/'camera.partial.mp4'
        self.target = self.directory/'camera.mp4'
        self.writer = None
        self.pending = None
        self.expected = []
        self.events = []

    def add(self, packet):
        frame = av.VideoFrame.from_ndarray(packet['image'], format='rgb24')
        received = packet['received']
        if self.pending is None:
            self.origin = received
        else:
            previous = self.pending.frame
            if (previous.width, previous.height) != (frame.width, frame.height):
                raise ValueError('Camera resolution changed. Start a new clip.')
        pts = round((received-self.origin)*self.time_base.denominator)
        if self.pending is not None:
            pts = max(pts, self.pending.pts+1)
            self._write(pts)
        self.pending = Sample(len(self.expected), frame, pts, 0, self.time_base)
        self.events.append(dict(sequence=packet['sequence'], attempt=packet['attempt'], pts_us=pts))

    def _write(self, end):
        sample = self.pending
        sample.duration = end-sample.pts
        if self.writer is None:
            self.writer = VideoWriter(self.partial, sample)
        self.writer.write(sample.frame, sample)
        self.expected.append(stamp(sample))

    def finish(self, status, stopped, *, mode='camera_only'):
        if self.pending is None:
            raise ValueError('No camera frames recorded.')
        end = round((stopped-self.origin)*self.time_base.denominator)
        self._write(max(self.pending.pts+1, end))
        self.writer.close()
        self.writer = None
        timing = verify(self.partial, self.expected)
        result = dict(mode=mode, clock='PC monotonic read completion relative to first saved frame',
                      opencv=cv2.__version__, timing=timing, capture=status,
                      skipped=status['received']-len(self.events), frames=self.events)
        (self.directory/'capture.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        self.partial.rename(self.target)
        return self.target

    def abort(self):
        if self.writer is not None:
            self.writer.container.close()
