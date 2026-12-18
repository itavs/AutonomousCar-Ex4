"""Offline Kappa camera comparison. All private artifacts stay under runs/."""
import argparse
from collections import Counter
from dataclasses import replace
from html import escape
import itertools
import json
from pathlib import Path

import av
import cv2
import numpy as np

from evaluation.board import analyze
from evaluation.continuation import direction
from physical_camera.board import BoardAnalyzer
from physical_camera.observation import Calibration
from physical_camera.observe import draw_estimate
from video_overlay.io import VideoWriter, read_video, stamp, verify

ROOT = Path('runs/physical-vision')
MODES = ('board', 'continuation', 'kappa')


def load_labels(path):
    # Frame, left/center/right on the original 320x180 grid, direction, groups.
    labels = {}
    if path:
        for line in path.read_text(encoding='utf-8').splitlines():
            i, l, x, r, turn, *tags = line.split()
            points = tuple(None if s == '-' else int(s) for s in (l,x,r))
            if int(i) in labels or turn not in ('S','L','R','?'):
                raise ValueError('Duplicate frame or invalid direction')
            labels[int(i)] = (*points, turn, tags)
    return labels


def evaluate(obs, label, config):
    left, center, right, turn, _ = label
    a = obs.analysis
    # Map original row 150 into the cropped analysis grid using pixel centers.
    row = (150.5 - 180*config.top)/(1-config.top)-.5
    estimates = [None]*3
    if a:
        samples = [[],[],[]]
        for x,y,_ in a.centers:
            samples[1].append((y,x))
        for l,r,y,miss_l,miss_r in a.boundaries:
            if not miss_l:
                samples[0].append((y,l))
            if not miss_r:
                samples[2].append((y,r))
        for j,values in enumerate(samples):
            if values:
                ys,xs = zip(*sorted(values))
                if ys[0]<=row<=ys[-1] and min(abs(y-row) for y in ys)<=3:
                    estimates[j] = float(np.interp(row,ys,xs))
    errors = [None if ref is None or value is None else abs(ref-value)
              for ref,value in zip((left,center,right),estimates)]
    normalized = None
    if None not in (errors[1],left,right):
        normalized = 100*errors[1]/(right-left)
    wheel = direction(a.wheel if a else None)
    road = getattr(a,'direction','-')
    return dict(errors=errors, normalized=normalized, wheel=wheel, road=road,
                state=obs.state, high=bool(a and getattr(a,'confidence',(False,))[-1]),
                mark=bool(a and a.marks), turn=turn, expected=[left,center,right])


def stats(rows):
    errors = [v['normalized'] for v in rows if v['normalized'] is not None]
    visible = [v for v in rows if v['expected'][1] is not None]
    edges = [v['errors'][j] for v in rows for j in (0,2) if v['expected'][j] is not None]
    turns = [v for v in rows if v['turn'] in ('L','R')]
    known = [v for v in rows if v['turn']!='?']
    confident = [v for v in rows if v['state']=='VALID' and v['normalized'] is not None]
    return dict(n=len(rows), visible=len(visible),
                hits=sum(v['errors'][1] is not None for v in visible),
                usable=sum(v['errors'][1] is not None and
                           (v['normalized']<=15 if v['normalized'] is not None else v['errors'][1]<=12)
                           for v in visible),
                paired=sum(None not in v['expected'] for v in rows), scored=len(errors),
                error_percent=np.round(np.percentile(errors,[50,95]),2).tolist() if errors else [],
                edges=len(edges), found=sum(e is not None for e in edges),
                close=sum(e is not None and e<=10 for e in edges),
                valid_scored=len(confident), bad_valid=sum(v['normalized']>15 for v in confident),
                known=len(known), road=sum(v['road']==v['turn'] for v in known),
                turns=len(turns), curve=sum(v['road']==v['turn'] for v in turns),
                wheel=sum(v['wheel']==v['turn'] for v in known),
                wheel_turn=sum(v['wheel']==v['turn'] for v in turns),
                opposite=sum(v['wheel'] in ('L','R') and v['wheel']!=v['turn'] for v in turns),
                high_opposite=sum(v['high'] and v['wheel'] in ('L','R') and v['wheel']!=v['turn'] for v in turns),
                high_mismatch=sum(v['high'] and v['wheel']!=v['turn'] for v in turns),
                high_turns=sum(v['high'] for v in turns))


def benchmark(path,labels):
    batches, metrics = {}, {}
    for mode in MODES:
        obs, seconds = analyze(path,mode)
        if not all(0<=i<len(obs) for i in labels):
            raise ValueError('Label outside recording')
        counts = Counter(o.state for o in obs)
        loss = max((sum(1 for _ in g) for missing,g in itertools.groupby(
            obs,lambda o:o.analysis is None) if missing),default=0)
        config = Calibration(detector=mode)
        scores = {i:evaluate(obs[i],v,config) for i,v in labels.items()}
        tags = sorted({tag for v in labels.values() for tag in v[-1]})
        subsets = {tag:stats([v for i,v in scores.items() if tag in labels[i][-1]]) for tag in tags}
        metrics[mode] = dict(states=dict(counts), loss=loss, fps=round(len(obs)/seconds,1),
                             evidence=dict(Counter(o.analysis.reason for o in obs if o.analysis)),
                             ms=np.round(np.percentile([o.processing_ms for o in obs],[50,95]),2).tolist(),
                             all=stats(list(scores.values())), groups=subsets, samples=scores)
        batches[mode] = obs
        print(mode,{k:v for k,v in metrics[mode].items() if k not in ('samples','groups')}, flush=True)
    return batches, metrics


def title(image, text):
    out = cv2.copyMakeBorder(image,30,0,0,0,cv2.BORDER_CONSTANT)
    cv2.putText(out,text,(4,20),0,.48,(240,240,240),1,cv2.LINE_AA)
    return out


def diagnostics(rgb, mode, detector, t, selected=True):
    cfg = Calibration(detector=mode)
    x,y,w,h = cfg.region(rgb)
    small = cv2.resize(rgb[y:y+h,x:x+w],(320,180),interpolation=cv2.INTER_AREA)
    if not selected:
        detector.update(small,t)
        return
    debug = {}
    result = detector.update(small,t,debug=debug)
    gray = debug['gray']
    ink = debug['ink']*255
    raw = small[:,:,::-1].copy()
    components = cv2.applyColorMap(np.uint8((debug['labels']*71)%256),cv2.COLORMAP_TURBO)
    components[ink==0] = 0
    boxes, edges = raw.copy(),raw.copy()
    for (a,b,w,h,_),reason in zip(debug['stats'][1:],debug['reasons'][1:]):
        color = {'edge':(255,190,0),'dash':(0,250,0)}.get(reason,(0,0,255))
        cv2.rectangle(boxes,(a,b),(a+w-1,b+h-1),color,1)
    for row,cols in debug['lines'].items():
        for col in cols:
            cv2.circle(edges,(round(col),row),2,(255,230,0),-1)
    for col,row in debug['dashes']:
        cv2.circle(edges,(round(col),round(row)),4,(30,235,30) if (col,row) in debug['marks'] else (0,30,255),1)
    raw[:99] //= 3
    cv2.line(raw,(0,99),(319,99),(0,255,255))
    tiles=[title(raw,mode+' | ROI below yellow'),title(cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR),'Grayscale'),
           title(cv2.cvtColor(ink,cv2.COLOR_GRAY2BGR),'Local contrast mask'),
           title(components,'Raw components'),title(boxes,'Edges / dashes / rejected'),
           title(edges,'Boundary rows / stroke chain')]
    reason = debug['rejection'] or 'stroke chain'
    if debug['paired']:
        reason += ', paired fallback'
    elif result.wheel is None:
        reason += ', no usable pair' if reason else 'foreground color gate'
    detail = f"{mode} {result.status} | {reason} | {dict(Counter(debug['reasons'][1:]))}"
    return np.vstack([np.hstack(tiles[:3]),np.hstack(tiles[3:])]),detail


def export(path,batches,metrics,labels):
    configs = {m:Calibration(detector=m) for m in MODES}
    detectors = {m:BoardAnalyzer(kappa=m=='kappa') for m in ('board','kappa')}
    selected = set(labels) or set(range(0,len(batches['board']),25))
    expected, gallery = [], []
    video = ROOT/'comparison.mp4'
    writer = None
    try:
        for s in read_video(path):
            rgb = s.frame.to_ndarray(format='rgb24',threads=1)
            raw = cv2.resize(rgb,(480,270))[:,:,::-1].copy()
            panels = [title(raw,f'Original   #{s.index}    {s.seconds:.3f}s | observation only')]
            for mode in MODES:
                o = batches[mode][s.index]
                im = raw.copy()
                draw_estimate(im,replace(o,image=rgb),configs[mode])
                a = o.analysis
                values = (f"road {getattr(a,'direction','-')}  W {a.wheel:.1f}  S {a.speed:.1f}"
                          if a else 'W N/A   S N/A')
                panels.append(title(im,f'{mode}  {o.state}   {values}'))
            view = np.vstack([np.hstack(panels[:2]),np.hstack(panels[2:])])
            frame = av.VideoFrame.from_ndarray(view,format='bgr24')
            sample = replace(s,frame=frame)
            if writer is None:
                writer = VideoWriter(video,sample)
                writer.stream.options = {'preset':'ultrafast','crf':'20','tune':'zerolatency'}
            expected.append(stamp(sample))
            writer.write(frame,sample)
            if s.index not in selected:
                for m,detector in detectors.items():
                    diagnostics(rgb,m,detector,s.seconds,False)
            else:
                tiles=[view]
                info=[]
                for m,detector in detectors.items():
                    panel,description=diagnostics(rgb,m,detector,s.seconds)
                    tiles.append(panel)
                    info.append(description)
                name=f'frame-{s.index}.jpg'
                if not cv2.imwrite(str(ROOT/name),np.vstack(tiles)):
                    raise OSError(name)
                score=metrics['kappa']['samples'].get(s.index)
                summary = ''
                if score:
                    errors = ' / '.join('—' if e is None else f'{e:.1f}' for e in score['errors'])
                    summary = (f"Reference {score['turn']} · road {score['road']} · Wheel {score['wheel']}"
                               f" · L / center / R absolute error (px) {errors}")
                gallery.append(f'<article id="f{s.index}"><h3>#{s.index} · {s.seconds:.3f}s</h3>'
                               +'<br>'.join(map(escape,info))+f'<p>{summary}</p>'
                               +f'<img loading="lazy" src="{name}" alt="Comparison {s.index}"></article>')
    finally:
        if writer:
            writer.close()
    verify(video,expected)
    return gallery


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording',type=Path)
    parser.add_argument('--labels',type=Path)
    args=parser.parse_args()
    ROOT.mkdir(exist_ok=True,parents=True)
    if args.recording.resolve()==(ROOT/'comparison.mp4').resolve():
        parser.error('Choose the original recording')
    labels=load_labels(args.labels)
    cv2.setNumThreads(1)
    batches,metrics=benchmark(args.recording,labels)
    gallery=export(args.recording,batches,metrics,labels)
    (ROOT/'metrics.json').write_text(json.dumps(metrics,indent=2))
    html="""<!doctype html><meta charset="utf-8"><title>Kappa inspection</title>
<style>body{background:#102333;color:#eee;font:16px system-ui;max-width:1040px;margin:auto}
video,img{width:100%}article{margin:3em 0}pre{overflow:auto}a{color:#8ed}</style>
<h1>Kappa · offline camera inspection</h1>
<p>Top row: original and board. Bottom: continuation and Kappa. W and S are proposals only.
Cyan marks boundary candidates. Green marks accepted strokes. Red boxes are rejected components.
Red rings mark unlinked strokes. The yellow horizontal rule shows the mask cutoff.</p>
<video controls src="comparison.mp4"></video><p><a href="metrics.json">All local metrics</a></p>"""
    html+='<style>td,th{padding:.45em;text-align:left}tr:nth-child(even){background:#203749}</style>'
    html+='<p>V/P/I counts over full input. Board has no separate road class. A dash means unavailable.</p>'
    html+='<table><tr><th>Mode<th>V/P/I<th>Max loss<th>ms median/P95<th>FPS<th>Usable<th>Edges<th>Road<th>Wheel'
    for mode,m in metrics.items():
        v=m['all']
        counts='/'.join(str(m['states'].get(k,0)) for k in ('VALID','PARTIAL','INVALID'))
        road='—' if mode=='board' else f"{v['road']}/{v['known']}"
        html+=(f"<tr><td>{mode}<td>{counts}<td>{m['loss']}<td>{m['ms']}<td>{m['fps']}"
               f"<td>{v['usable']}/{v['visible']}<td>{v['close']}/{v['edges']}"
               f"<td>{road}<td>{v['wheel']}/{v['known']}")
    html+='</table><h2>Review by frame</h2><p>Orange links mark unresolved rows, direction disagreement or ambiguous geometry.</p>'
    for i in labels:
        v=metrics['kappa']['samples'][i]
        warn=v['errors'][1] is None or v['turn']!=v['road'] or v['turn']!=v['wheel']
        html+=f'<a style="color:{"orange" if warn else "#8ed"}" href="#f{i}">#{i}</a> '
    (ROOT/'index.html').write_text(html+''.join(gallery),encoding='utf-8')
    print(ROOT/'index.html')


if __name__=='__main__':
    main()
