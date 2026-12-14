"""Rebuild the local Task 9 continuation comparison from the frozen clips."""
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path

import av
import cv2
import numpy as np

from evaluation.board import analyze, summarize
from physical_camera.observe import draw_estimate
from physical_camera.observation import Calibration
from video_overlay.io import VideoWriter, read_video, stamp, verify

ROOT = Path('runs/continuation')
MODES = ('board', 'continuation')


def direction(wheel):
    return '-' if wheel is None else 'L' if wheel < 45 else 'R' if wheel > 55 else 'S'


def details(a):
    if a is None:
        return 'No road estimate', 'No proposal', 'No support'
    if not hasattr(a, 'samples'):
        return 'Board', f'Wheel {a.wheel:.1f}   Speed {a.speed:.1f}', a.status
    lat, head, bend = (50*x for x in a.contributions)
    quality = ''.join('H' if v else '-' for v in a.confidence)
    return (f'Road {a.direction}  h {a.heading:+.2f}  bend {a.curvature:+.2f}',
            f'Wheel {a.wheel:.1f}   Speed {a.speed:.1f}   {quality}',
            f'lat {lat:+.1f}  head {head:+.1f}  turn {bend:+.1f}')


def panel(rgb, s, outputs):
    raw = cv2.resize(rgb,(448,252))[:,:,::-1].copy()
    panels = []
    for mode, obs in zip(('source', *MODES), (None, *outputs)):
        im = raw.copy()
        text = (f'Clip time {s.seconds:.3f} s   frame {s.index}', 'Observation only',
                'N near    M middle    F far', 'H flags: center / heading / bend / steer')
        if obs:
            draw_estimate(im,replace(obs,image=rgb),Calibration(detector=mode))
            text = (f'{mode}   {obs.state}   {obs.processing_ms:.1f} ms', *details(obs.analysis))
        im = cv2.copyMakeBorder(im,100,0,0,0,cv2.BORDER_CONSTANT)
        for j,line in enumerate(text):
            cv2.putText(im,line,(8,21+23*j),0,.54,(235,238,240),1,cv2.LINE_AA)
        panels.append(im)
    return np.hstack(panels)


def record(a):
    if a is None:
        return dict(wheel=None, road='-', high=False, centers=[], conflict=False)
    return dict(wheel=a.wheel, road=getattr(a,'direction',direction(a.wheel)),
                high=getattr(a,'confidence',(a.status=='VALID',))[-1],
                centers=a.centers, conflict=getattr(a,'conflict',False))


def compare(name, cfg, labels):
    path = Path('references/videos')/f'{name}.mp4'
    if sha256(path.read_bytes()).hexdigest()!=cfg['sha256']:
        raise ValueError(f'Unexpected clip {name}')
    batches = [(*analyze(path,m),cfg['labels']) for m in MODES]
    if any(len(b[0])!=cfg['frames'] for b in batches):
        raise ValueError('Incomplete sequence')
    stats = [summarize([b]) for b in batches]
    print(name, stats,flush=True)
    rows, expected = [], []
    video = ROOT/f'{name}.mp4'
    writer = None
    selected = {v[0] for v in labels+cfg['labels']}
    try:
        for s in read_video(path):
            rgb = s.frame.to_ndarray(format='rgb24',threads=1)
            pair = [b[0][s.index] for b in batches]
            im = panel(rgb,s,pair)
            rows.append([s.seconds,*[record(o.analysis) for o in pair]])
            frame = av.VideoFrame.from_ndarray(im,format='bgr24')
            sample = replace(s,frame=frame)
            if writer is None:
                writer = VideoWriter(video,sample)
                writer.stream.options = {'preset':'ultrafast','crf':'21','tune':'zerolatency'}
            expected.append(stamp(sample))
            writer.write(frame,sample)
            if s.index in selected and not cv2.imwrite(str(ROOT/f'{name}-{s.index}.jpg'),im):
                raise OSError('Image export failed')
    finally:
        if writer:
            writer.close()
    verify(video,expected)
    (ROOT/f'{name}.json').write_text(json.dumps(dict(rows=rows,stats=stats)))


def main():
    from evaluation.continuation_report import report
    cv2.setNumThreads(1)
    ROOT.mkdir(exist_ok=True,parents=True)
    manifest = json.loads(Path(__file__).with_name('board_labels.json').read_text())
    labels = json.loads(Path(__file__).with_name('continuation_labels.json').read_text())
    for n,cfg in manifest.items():
        compare(n,cfg,labels[n])
    report()


if __name__ == '__main__':
    main()
