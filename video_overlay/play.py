"""Play a saved video in the installed browser via the existing PyAV decoder."""

import argparse
from pathlib import Path
import time

from .io import Sample, read_video
from .preview import Preview


def play_file(path, start=0., seconds=None):
    preview = Preview(playback=True)
    started, origin, last = None, None, None
    count = 0
    try:
        for sample in read_video(path):
            if sample.seconds < start:
                continue
            if origin is None:
                origin = sample.pts
                started = time.perf_counter()
            relative = Sample(sample.index, sample.frame, sample.pts-origin,
                              sample.duration, sample.time_base)
            if seconds is not None and relative.seconds >= seconds:
                break
            canvas = sample.frame.to_image(width=960,height=540,threads=1)
            preview.present(canvas,relative,started)
            last = relative
            count += 1
        if last is None:
            raise ValueError('No video frames within the requested playback range.')
        time.sleep(max(0,started+float((last.pts+last.duration)*last.time_base)-time.perf_counter()))
        print(f'Saved-video playback completed: {count} frames. This is not an analysis timing test.',flush=True)
    finally:
        preview.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('video',type=Path)
    parser.add_argument('--start',type=float,default=0.)
    parser.add_argument('--seconds',type=float)
    args = parser.parse_args()
    try:
        play_file(args.video,args.start,args.seconds)
    except Exception as exc:
        parser.exit(1,f'Playback failed: {exc}\n')
