"""Aggregate labeled points without treating abstentions as successes."""
from collections import defaultdict
from bisect import bisect_right
import json
from pathlib import Path

import numpy as np

from .continuation import ROOT, direction
from .road_stress import delays, stress

# Overlapping descriptive subset, selected by geometry in raw images.
SWITCHES = {'4':[(204,286)],'5':[(300,375),(1275,1350)],'6':[(178,238)],
            '7':[(449,539)],'8':[(273,364),(1181,1290)]}


def point(row,y):
    coords=sorted((v,x) for x,v,_ in row['centers'])
    if coords and coords[0][0]<=y<=coords[-1][0]:
        return float(np.interp(y,*zip(*coords)))
    return None


def inspect(row,label):
    old=len(label)==6
    turn=label[4] if old else label[3]
    refs=[(135,label[2])] if old else [(145,label[1]),(120,label[2])]
    errors=[]
    for y,x in refs:
        if x is not None:
            estimate=point(row,y)
            errors.append(None if estimate is None else abs(estimate-x))
    wheel=direction(row['wheel'])
    wrong=(turn,wheel) in [('R','L'),('L','R')]
    high=row['high'] and wrong
    flags=[]
    if high:
        flags.append('confident opposite Wheel')
    if wrong:
        flags.append('opposite Wheel')
    if turn in ('L','R') and wheel=='S':
        flags.append('neutral Wheel in bend')
    if turn!='?' and turn!=row['road']:
        flags.append('continuation mismatch' if row['road']!='-' else 'loss')
    if None in errors:
        flags.append('uncovered row')
    if row['conflict']:
        flags.append('opposing near and far headings')
    return dict(road=row['road']==turn, wheel=wheel==turn, wrong=wrong,high=high,
                confident=row['high'], missing=wheel in ('S','-'),errors=errors,flags=flags)


def aggregate(pairs):
    values=[]
    for group in zip(*pairs):
        errors=[e for item in group for e in item['errors']]
        hits=[e for e in errors if e is not None]
        values.append([sum(i[k] for i in group) for k in
                      ('road','wheel','wrong','missing','high','confident')]
                      +[len(hits),len(errors),round(float(np.median(hits)),2) if hits else None])
    return values


def table(headers, rows):
    html='<div><table><tr>'+''.join(f'<th>{s}</th>' for s in headers.split('|'))+'</tr>'
    for row in rows:
        html+='<tr>'+''.join(f'<td>{v}</td>' for v in row)+'</tr>'
    return html+'</table></div>'


def response(rows, start, sign, mode, delay_ms):
    """Elapsed ms from a labeled frame to two matching delayed decisions."""
    times=[r[0] for r in rows]
    first=None
    for t in times[start:start+30]:
        index=bisect_right(times,t-delay_ms/1000)-1
        wheel=rows[index][mode]['wheel'] if index>=0 else None
        if wheel is not None and sign*(wheel-50)>5:
            if first is not None:
                return round(1000*(first-times[start]))
            first=t
        else:
            first=None
    return None


def report():
    manifest=json.loads(Path(__file__).with_name('board_labels.json').read_text())
    labels=json.loads(Path(__file__).with_name('continuation_labels.json').read_text())
    groups=defaultdict(list)
    gallery=[]
    perf=[]
    examples=[]
    switches=[]
    for n,cfg in manifest.items():
        data=json.loads((ROOT/f'{n}.json').read_text())
        for clip,index,sign in [('4',286,-1),('7',494,1),('8',1236,1)]:
            if clip==n:
                for k,mode in enumerate(('board','new'),1):
                    switches.append([n,index,mode,*[response(data['rows'],index,sign,k,d)
                                                   for d in (0,100,177,250,350)]])
        for mode,s in zip(('board','new'),data['stats']):
            perf.append([n,mode,*[s[k] for k in ('n','VALID','PARTIAL','INVALID','loss',
                         'step95','ms50','ms95','fps','hit','visible','pairs','err50','err95')]])
        for label in cfg['labels']+labels[n]:
            i=label[0]
            t,before,after=data['rows'][i]
            turn=label[4] if len(label)==6 else label[3]
            pair=[inspect(v,label) for v in (before,after)]
            groups['all points'].append(pair)
            if turn!='?':
                for key in [turn,n,'all directions']:
                    groups[key].append(pair)
                if turn!='S':
                    groups['curves'].append(pair)
                    groups['old curves' if len(label)==6 else 'new curves'].append(pair)
                    if n in '78' and len(label)==6:
                        groups['old 7/8 curves'].append(pair)
                    if n in '78' and len(label)==4:
                        groups['reserved 7/8 curves'].append(pair)
                    if any(lo<=i<=hi for lo,hi in SWITCHES[n]):
                        groups['S-bend'].append(pair)
            summary=f'{n} #{i} at {t:.3f}s | reference {turn} | road {after["road"]}'
            flags=pair[1]['flags']
            if pair[0]['wrong']:
                flags.append('baseline opposite Wheel')
            if turn=='?':
                flags.append('ambiguous reference')
            detail=f'<article>{summary} — {", ".join(flags) or "agreement"}'
            detail+=f'<img loading="lazy" src="{n}-{i}.jpg" alt="{summary}"></article>'
            (gallery if flags else examples).append(detail)
    scores=[]
    for key,pairs in groups.items():
        for name,counts in zip(('board','new'),aggregate(pairs)):
            scores.append([key,name,len(pairs),*counts])
    robust=stress()
    timing=delays()
    doc="""<!doctype html><meta charset="utf-8"><title>Continuation comparison</title>
    <style>body{background:#102434;color:#eee;font:16px system-ui;margin:3%}
    table{border-collapse:collapse}div{overflow:auto}td,th{padding:.4em;white-space:nowrap}
    tr:nth-child(even){background:#203749}video,img{width:100%;display:block;margin:1em 0}
    a{color:#7ed}article{margin:2em 0}</style>
    <h1>Board vs continuation · observation only</h1>
    <a href="#fail">Failure gallery</a> · <a href="#videos">Videos</a>
    <p>Left to right: original, BoardAnalyzer, continuation. H = supported.
    h and bend are image-plane angles in radians. lat/head/turn are raw Wheel point contributions
    before clipping and filtering. Direction is the visible continuation, not a driver label.</p>"""
    doc+=table('Clip|Mode|N|V|P|I|Gap|Step P95|ms P50|ms P95|FPS|Hit|Visible|Pairs|% P50|% P95',perf)
    doc+='<p>Counts. Board uses Wheel as direction proxy. Ignore direction columns for all points (includes ambiguous). Neutral includes loss. Center errors here are grid pixels. Groups overlap.</p>'
    doc+=table('Subset|Mode|N|Road correct|Wheel agrees|Opposite|Neutral|High opposite|High|Hits|Points|Median px',scores)
    doc+='<h2>Stress · 9 each</h2><p>Blank tests report false lines in Bad. Compare with clean for each width.</p>'
    doc+=table('Width|Case|Hits|Correct road|Bad|P95 %',robust)
    doc+='<h2>Delay replay · milliseconds</h2>'
    doc+=table('Model|Delay|Entry|Reverse|Exit|Offset|Recenter|Heading|Realign',timing)
    doc+='<h2>Recorded transitions</h2><p>Elapsed ms from a review frame to first sustained matching Wheel. Columns are added observation delay in ms. Zero includes decisions already present.</p>'
    doc+=table('Clip|Frame|Model|0|100|177|250|350',switches)
    doc+='<h2 id="videos">Replays</h2>'+''.join(
        f'<h3>{n}</h3><video controls preload="none" src="{n}.mp4"></video>' for n in manifest)
    doc+='<h2 id="fail">Failures and uncertainties</h2>'+''.join(gallery)
    doc+='<details><summary>Other examples</summary>'+''.join(examples)+'</details>'
    (ROOT/'index.html').write_text(doc,encoding='utf-8')
    (ROOT/'summary.json').write_text(json.dumps(dict(scores=scores,performance=perf,
                                     stress=robust,timing=timing,switches=switches),indent=2))
    print(ROOT/'index.html')


if __name__=='__main__':
    report()
