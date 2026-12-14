"""Offline, full-history comparison. All images stay under runs/."""
from dataclasses import replace
from hashlib import sha256
from itertools import groupby
import json
from pathlib import Path
import time

import av
import cv2
import numpy as np

from physical_camera.observation import Calibration, Observer
from physical_camera.observe import draw_estimate
from video_overlay.io import VideoWriter, read_video, stamp, verify

ROOT = Path('runs/board')
MODES = ('original', 'board')
ROW = 135


def analyze(path, mode):
    observer = Observer(Calibration(detector=mode))
    observations = []
    start = time.perf_counter()
    for s in read_video(path):
        rgb = s.frame.to_ndarray(format='rgb24', threads=1)
        packet = dict(image=rgb, received=time.perf_counter(), sequence=s.index+1, attempt=1)
        result = observer.process(packet, s.seconds)
        observations.append(replace(result, image=None))
    return observations, time.perf_counter()-start


def at_row(result):
    if result.analysis:
        points = sorted((y,x) for x,y,_ in result.analysis.centers)
        if points and points[0][0] <= ROW <= points[-1][0]:
            ys, xs = zip(*points)
            return float(np.interp(ROW,ys,xs))
    return None


def score(result, label):
    _, left, center, right, turn, _ = label
    estimate = at_row(result)
    error = None
    if None not in (estimate, left, center, right):
        error = 100*abs(estimate-center)/(right-left)
    wheel = result.analysis.wheel if result.analysis else None
    direction = '-' if wheel is None else 'L' if wheel < 45 else 'R' if wheel > 55 else 'S'
    wrong = (direction, turn) in (('L','R'), ('R','L'))
    bad = (error is not None and error > 15) or turn == '?' or wrong
    return dict(visible=center is not None, hit=center is not None and estimate is not None,
                error=error, turn=turn in ('L','R'), direction=direction, wrong=wrong,
                confident=result.state == 'VALID', bad=bad and result.state == 'VALID',
                off=turn == '?', false_line=turn == '?' and wheel is not None)


def percentile(values, p):
    return round(float(np.percentile(values,p)), 3) if values else None


def summarize(batches):
    frames, samples, steps = [], [], []
    longest = elapsed = 0
    for observations, seconds, labels in batches:
        frames.extend(observations)
        elapsed += seconds
        samples.extend(score(observations[label[0]],label) for label in labels)
        for missing, group in groupby(observations, lambda o: o.analysis is None):
            if missing:
                longest = max(longest, sum(1 for _ in group))
        steps.extend(abs(a.analysis.wheel-b.analysis.wheel)
                     for a,b in zip(observations, observations[1:]) if a.analysis and b.analysis)
    errors = [s['error'] for s in samples if s['error'] is not None]
    times = [o.processing_ms for o in frames]
    counts = {key:sum(s[key] for s in samples)
              for key in ('hit','visible','bad','confident','wrong','turn','off','false_line')}
    states = {state:sum(o.state == state for o in frames) for state in ('VALID','PARTIAL','INVALID','STALE')}
    return dict(n=len(frames), **states, loss=longest, **counts,
                missed_turn=sum(s['turn'] and s['direction'] in ('-', 'S') for s in samples),
                pairs=len(errors), err50=percentile(errors,50), err95=percentile(errors,95),
                within15=sum(v<=15 for v in errors),
                references=sum(None not in label[1:4] for _,_,labels in batches for label in labels),
                step95=percentile(steps,95), ms50=percentile(times,50), ms95=percentile(times,95),
                fps=round(len(frames)/elapsed,1))


def panel(rgb, sample, outputs):
    raw = cv2.resize(rgb, (480,270))[:,:,::-1].copy()
    panels = []
    for title, result in zip(('Source', *MODES), (None, *outputs)):
        image = raw.copy()
        line = f'#{sample.index}   {sample.seconds:.3f} s'
        if result:
            draw_estimate(image, replace(result,image=rgb), Calibration(detector=title))
            a = result.analysis
            line = f'Wheel {a.wheel:.1f}%   Speed {a.speed:.1f}%' if a else 'Wheel N/A   Speed N/A'
            title += f'   {result.state}   {result.processing_ms:.2f} ms'
        image = cv2.copyMakeBorder(image,58,0,0,2,cv2.BORDER_CONSTANT)
        for text,y in [(title,22),(line,46)]:
            cv2.putText(image,text,(10,y),0,.58,(235,245,250),1,cv2.LINE_AA)
        panels.append(image)
    return np.hstack(panels)


def export(path, labels, batches):
    name = path.stem
    video = ROOT/f'{name}.mp4'
    samples = {label[0]:label for label in labels}
    html = [f'<h2>Clip {name}</h2><video controls preload="none" src="{video.name}"></video>']
    expected = []
    writer = None
    try:
        for s in read_video(path):
            rgb = s.frame.to_ndarray(format='rgb24', threads=1)
            results = [batch[0][s.index] for batch in batches]
            image = panel(rgb, s, results)
            frame = av.VideoFrame.from_ndarray(image, format='bgr24')
            sample = replace(s, frame=frame)
            if writer is None:
                writer = VideoWriter(video, sample)
            expected.append(stamp(sample))
            writer.write(frame, sample)
            if s.index not in samples:
                continue
            label = samples[s.index]
            for x in label[1:4]:
                if x is not None:
                    cv2.circle(image,(round(x*1.5),58+round(ROW*1.5)),5,(0,40,255),2)
            file = f'{name}-{s.index}.jpg'
            if not cv2.imwrite(str(ROOT/file), image):
                raise OSError(file)
            html.append(f'<article>#{s.index} {label[4]} {label[5]}')
            for mode,result in zip(MODES,results):
                item = score(result,label)
                error = item['error']
                value = f'{error:.1f}%' if error is not None else 'unscored'
                flag = 'REVIEW' if (item['bad'] or item['false_line'] or item['wrong']
                        or (item['visible'] and not item['hit']) or (error or 0)>15) else ''
                html.append(f' | {mode} {value} {item["direction"]} <b>{flag}</b>')
            html.append(f'<img loading="lazy" src="{file}" alt="Frame {s.index}"></article>')
    finally:
        if writer:
            writer.close()
    verify(video,expected)
    return ''.join(html)


def main():
    manifest = json.loads(Path(__file__).with_name('board_labels.json').read_text())
    ROOT.mkdir(parents=True,exist_ok=True)
    groups = {'development':[], 'validation':[], 'all':[]}
    reports, sections = {}, []
    for name, config in manifest.items():
        path = Path('references/videos')/f'{name}.mp4'
        if sha256(path.read_bytes()).hexdigest() != config['sha256']:
            raise ValueError(f'Unexpected content in {path}')
        labels = config['labels']
        batches = []
        for mode in MODES:
            observations, seconds = analyze(path,mode)
            if len(observations) != config['frames']:
                raise ValueError(f'Incomplete clip {name}')
            batch = observations,seconds,labels
            batches.append(batch)
            reports[name+' '+mode] = summarize([batch])
            print(name,mode,reports[name+' '+mode],flush=True)
        groups[config['split']].append(batches)
        groups['all'].append(batches)
        sections.append(export(path,labels,batches))
    for split, runs in groups.items():
        for mode,batches in zip(MODES,zip(*runs)):
            reports[split+' '+mode] = summarize(batches)
    (ROOT/'metrics.json').write_text(json.dumps(reports,indent=2))
    html = """<!doctype html><meta charset="utf-8"><title>Board review</title>
    <style>body{background:#112333;color:#eee;font:16px system-ui;margin:3%}
    img,video{width:100%;display:block;margin:1em 0}b{color:#ffac71}article{margin:2em 0}
    div{overflow:auto}th,td{padding:.4em;white-space:nowrap}tr:nth-child(even){background:#203749}
    th:first-child,td:first-child{position:sticky;left:0;background:#234}</style>
    <h1>Board review · observation only</h1>
    <p>4–6 development · 7–8 validation. Counts over full clips. Loss in frames.
    Hit / visible at row 135. Errors in % of lane width over pairs only.
    Bad / confident counts flagged VALID labels. Wrong = opposite turn.
    Step95 in Wheel percentage points. FPS includes decoding.</p>
    <p>Red circles = manual marks. Green rings = dash candidates. Cyan = edges.
    Yellow / orange = center with paired / limited edge support. Pink = camera axis.
    REVIEW flags missing estimates, opposite turns, errors above 15% or off-road outputs.
    Unscored includes unknown widths. Review all samples below.</p><div><table><tr><th>Clip</th>"""
    html += ''.join(f'<th>{k}</th>' for k in next(iter(reports.values())))+'</tr>'
    for k, row in reports.items():
        html += f'<tr><td>{k}</td>'+''.join(f'<td>{v}</td>' for v in row.values())+'</tr>'
    html += '</table></div>'+''.join(sections)
    (ROOT/'index.html').write_text(html,encoding='utf-8')


if __name__ == '__main__':
    main()
