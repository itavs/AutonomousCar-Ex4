"""Timestamp-preserving video IO and independently verifiable round trips."""

import argparse
from dataclasses import dataclass
from fractions import Fraction
import json
from pathlib import Path
import time

import av


def rational(value):
    return Fraction(value.numerator, value.denominator)


@dataclass
class Sample:
    index: int
    frame: object
    pts: int
    duration: int
    time_base: Fraction

    @property
    def seconds(self):
        return float(self.pts * self.time_base)


def read_video(path):
    """Yield display-order frames, applying edits and deriving display durations.

    Look-ahead is for presentation duration only, never for lane analysis.
    Decoded frame.duration is not authoritative: C's last frame extends past
    its track edit. The next PTS and edited track endpoint define visibility.
    """
    with av.open(str(path)) as container:
        if not container.streams.video:
            raise ValueError('Input has no video stream.')
        stream = container.streams.video[0]
        stream.codec_context.thread_count = 2
        tb = rational(stream.time_base)
        origin = stream.start_time or 0
        if stream.duration is None:
            raise ValueError('Video has no bounded presentation duration.')
        end = origin + stream.duration
        previous = None
        index = 0
        for frame in container.decode(stream):
            if frame.pts is None:
                raise ValueError('Decoded frame has no presentation timestamp.')
            exact_pts = Fraction(frame.pts) * rational(frame.time_base) / tb
            if exact_pts.denominator != 1:
                raise ValueError('Frame PTS cannot be represented in the source track time base.')
            pts = int(exact_pts)
            if pts < origin or pts >= end:
                continue  # non-presented codec preroll or samples beyond the edit
            if previous is not None:
                old_frame, old_pts = previous
                if pts <= old_pts:
                    raise ValueError('Presentation timestamps are not strictly increasing.')
                yield Sample(index, old_frame, old_pts-origin, pts-old_pts, tb)
                index += 1
            previous = frame, pts
        if previous is None:
            raise ValueError('No presented video frames were decoded.')
        frame, pts = previous
        if frame.duration and end-pts > Fraction(frame.duration)*rational(frame.time_base)/tb+1:
            raise ValueError('Input ended before the declared presentation endpoint.')
        yield Sample(index, frame, pts-origin, end-pts, tb)


class VideoWriter:
    def __init__(self, path, first):
        self.container = av.open(str(path), mode='w', options={
            'video_track_timescale': str(first.time_base.denominator), 'movflags': '+faststart'})
        self.stream = self.container.add_stream('libx264', rate=25)
        self.stream.width = first.frame.width
        self.stream.height = first.frame.height
        self.stream.pix_fmt = 'yuv420p'
        self.stream.time_base = first.time_base
        self.stream.codec_context.time_base = first.time_base
        self.stream.codec_context.max_b_frames = 0
        self.stream.codec_context.thread_count = 2
        self.stream.options = {'preset': 'veryfast', 'crf': '20', 'tune': 'zerolatency'}
        self.durations = {}

    def write(self, frame, sample):
        frame = frame.reformat(format='yuv420p', threads=1)
        frame.pts = sample.pts
        frame.time_base = sample.time_base
        frame.duration = sample.duration
        self.durations[sample.pts] = sample.duration
        self._mux(self.stream.encode(frame))

    def _mux(self, packets):
        for packet in packets:
            if packet.pts not in self.durations:
                raise ValueError('Encoder returned an unexpected presentation timestamp.')
            packet.duration = self.durations.pop(packet.pts)
            self.container.mux(packet)

    def close(self):
        try:
            self._mux(self.stream.encode())
        finally:
            self.container.close()
        if self.durations:
            raise ValueError('Encoder did not emit every submitted frame.')


def stamp(sample):
    return (sample.pts*sample.time_base, sample.duration*sample.time_base,
            sample.frame.width, sample.frame.height)


def verify(path, expected):
    """Decode the entire output; compare all PTS, durations, dimensions and count."""
    actual = [stamp(s) for s in read_video(path)]
    if len(actual) != len(expected):
        raise ValueError(f'Frame count mismatch: {len(actual)} != {len(expected)}')
    if any(a[2:] != b[2:] for a, b in zip(actual, expected)):
        raise ValueError('Output dimensions differ from the input.')
    pts_error = max(abs(a[0]-b[0]) for a, b in zip(actual, expected))
    duration_error = max(abs(a[1]-b[1]) for a, b in zip(actual, expected))
    end_error = abs(sum(actual[-1][:2])-sum(expected[-1][:2]))
    with av.open(str(path)) as container:
        tick = rational(container.streams.video[0].time_base)
    if max(pts_error, duration_error, end_error) > tick:
        raise ValueError(f'Presentation timing mismatch exceeds one output tick ({tick} s).')
    return {'frames': len(actual), 'dimensions': list(actual[0][2:]),
            'max_pts_error_s': float(pts_error), 'max_duration_error_s': float(duration_error),
            'last_frame_duration_s': float(actual[-1][1]),
            'total_presentation_s': float(sum(actual[-1][:2])),
            'total_end_error_s': float(end_error), 'output_tick_s': float(tick)}


def roundtrip(source, output):
    output.mkdir(parents=True, exist_ok=True)
    target = output/'roundtrip.mp4'
    partial = output/'roundtrip.partial.mp4'
    if target.exists() or partial.exists():
        raise FileExistsError('Choose a new output directory.')
    expected, writer = [], None
    start = time.perf_counter()
    try:
        for sample in read_video(source):
            expected.append(stamp(sample))
            if writer is None:
                writer = VideoWriter(partial, sample)
            writer.write(sample.frame, sample)
        writer.close()
        writer = None
        result = verify(partial, expected)
        partial.replace(target)
    finally:
        if writer is not None:
            writer.container.close()
    result.update(source=source.name, av_version=av.__version__,
                  elapsed_with_verification_s=time.perf_counter()-start)
    (output/'roundtrip.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        print(json.dumps(roundtrip(args.source, args.output), indent=2))
    except Exception as exc:
        parser.exit(1, f'Video round trip failed: {exc}\nPartial files are not validated outputs.\n')
