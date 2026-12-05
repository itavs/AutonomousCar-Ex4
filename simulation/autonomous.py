"""Run image-only autonomous driving, saving every input and decision locally."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import platform
import time

import numpy as np
from PIL import Image, ImageDraw

from .controller import ImageController
from .evaluate import evaluate
from .prepare import DEFAULT_PLAYER, ROOT
from .runtime import player_session
from .smoke import open_report


def annotated(image, decision, elapsed):
    canvas = Image.fromarray(image)
    draw = ImageDraw.Draw(canvas)
    for a, b, y, inferred in decision.boundaries:
        color = (255, 150, 30) if inferred else (30, 200, 255)
        draw.ellipse((a-2, y-2, a+2, y+2), fill=color)
        draw.ellipse((b-2, y-2, b+2, y+2), fill=color)
    if len(decision.centers) > 1:
        draw.line(decision.centers, fill=(255, 240, 0), width=2)
    draw.rectangle((0, 0, image.shape[1], 32), fill=(15, 20, 25))
    draw.text((4, 2), f't={elapsed:.1f}s  steer={decision.steering:+.2f} throttle={decision.throttle:.3f}', fill='white')
    draw.text((4, 17), f'{decision.reason} conf={decision.confidence:.2f}', fill='white')
    return canvas


def report(output, summary, records):
    frames = [{"t": r["elapsed_s"], "reason": r["decision"]["reason"]} for r in records]
    document = '''<!doctype html><meta charset="utf-8"><title>Ex4 autonomous FPV</title>
<style>body{background:#141922;color:#eee;font:18px system-ui;max-width:1000px;margin:30px auto}
img{width:960px;max-width:100%}input{width:90%}button{font:inherit}pre{white-space:pre-wrap}</style>
<h1>Image-only autonomous driving</h1><pre>SUMMARY</pre>
<p>Yellow: estimated corridor center. Cyan: measured boundary; orange: clipped boundary.
The controller receives only the RGB image. Telemetry in the log is evaluation only.</p>
<button id="play">Play / pause</button><span id="label"></span><br>
<input id="seek" type="range" min="0" max="MAX" value="0"><br><img id="view">
<p><a href="decisions.jsonl">All decisions and separate evaluation telemetry</a> |
<a href="summary.json">Summary</a> | <a href="evaluation.json">Center trajectory assessment</a></p>
<p>Post-run trajectory (yellow start, blue observed centers; red means outside).
This checks the vehicle center, not its entire footprint.</p><img src="trajectory.png">
<script>const frames=FRAMES;let playing=false;const seek=document.getElementById('seek');
function show(){let i=Number(seek.value);document.getElementById('view').src='overlay/'+String(i).padStart(5,'0')+'.jpg';
document.getElementById('label').textContent=' '+frames[i].t.toFixed(2)+'s: '+frames[i].reason;}
seek.oninput=show;document.getElementById('play').onclick=()=>playing=!playing;
setInterval(()=>{if(playing){seek.value=(Number(seek.value)+1)%frames.length;show();}},50);show();</script>'''
    document = document.replace('SUMMARY', json.dumps(summary, indent=2))
    document = document.replace('MAX', str(len(records)-1)).replace('FRAMES', json.dumps(frames))
    (output/'report.html').write_text(document, encoding='utf-8')


def run(args):
    output = args.output.resolve()
    if args.seconds <= 0:
        raise ValueError('--seconds must be positive.')
    if (output/'decisions.jsonl').exists():
        raise FileExistsError('Output already contains a run. Choose a new --output directory.')
    for name in ['raw', 'overlay']:
        (output/name).mkdir(parents=True, exist_ok=True)
    profile = json.loads(args.config.read_text()) if getattr(args, 'config', None) else {}
    simulation_configuration = json.loads((ROOT/'simulation/config.json').read_text())
    controller = ImageController(profile.get('simulation'))
    records, processing = [], []
    reason = 'time_limit'
    start = None
    lost_since = None
    with player_session(args.player, output, args.show) as (env, feed, packet):
        start = time.perf_counter()
        with (output/'decisions.jsonl').open('w', encoding='utf-8') as log:
            while time.perf_counter()-start < args.seconds:
                elapsed = time.perf_counter()-start
                if time.perf_counter()-packet['received'] > 1.:
                    reason = 'fresh_frame_timeout'
                    break
                if packet['terminated']:
                    reason = 'simulator_terminated'
                    break
                image = packet['image']
                fault = args.blank_after is not None and elapsed >= args.blank_after
                if fault:
                    image = np.zeros_like(image)
                tick = time.perf_counter()
                decision = controller.update(image)  # The complete decision input boundary.
                processing.append(time.perf_counter()-tick)
                env.unwrapped.viewer.handler.send_control(decision.steering, decision.throttle, decision.brake)
                index = len(records)
                Image.fromarray(image).save(output/'raw'/f'{index:05}.jpg', quality=90)
                annotated(image, decision, elapsed).save(output/'overlay'/f'{index:05}.jpg', quality=90)
                row = {'elapsed_s': elapsed, 'frame': index, 'source_sequence': packet['sequence'],
                       'decision': asdict(decision), 'injected_blank': fault,
                       'evaluation': packet['evaluation']}
                log.write(json.dumps(row)+'\n')
                log.flush()
                records.append(row)
                if decision.brake:
                    lost_since = lost_since if lost_since is not None else elapsed
                    if elapsed-lost_since >= .75:
                        reason = 'prolonged_visual_loss'
                        break
                else:
                    lost_since = None
                packet = feed.next(packet['sequence'], timeout=1.)
                if packet is None:
                    reason = 'camera_disconnected' if feed.disconnected else 'fresh_frame_timeout'
                    break
                if len(records) % 100 == 0:
                    print(f'{elapsed:.1f}s: frames={len(records)}, steer={decision.steering:+.2f}, confidence={decision.confidence:.2f}', flush=True)
        duration = time.perf_counter()-start
    summary = {'duration_s': duration, 'frames_processed': len(records),
               'processed_fps': len(records)/duration,
               'source_frames_skipped': sum(max(0, b['source_sequence']-a['source_sequence']-1)
                                            for a, b in zip(records, records[1:])),
               'decision_ms_median': float(np.median(processing)*1000) if processing else None,
               'decision_ms_p95': float(np.percentile(processing,95)*1000) if processing else None,
               'termination_reason': reason,
               'injected_blank_after_s': args.blank_after,
               'python': platform.python_version(), 'platform': platform.platform(),
               'profile': profile,
               'simulation_configuration': simulation_configuration,
               'controller_inputs': 'RGB images only; telemetry is logged separately for evaluation'}
    summary['center_assessment'] = evaluate(records, output)
    (output/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    if records:
        report(output, summary, records)
    print(json.dumps(summary, indent=2), flush=True)
    if args.show and records:
        open_report(output/'report.html')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--player', type=Path, default=DEFAULT_PLAYER)
    parser.add_argument('--output', type=Path,
                        default=ROOT/'runs'/('autonomous-'+time.strftime('%Y%m%d-%H%M%S')))
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--show', action='store_true')
    parser.add_argument('--config', type=Path, help='Optional task-7 parameter profile; defaults preserve task-5 behavior.')
    parser.add_argument('--blank-after', type=float, help='Diagnostic camera-loss injection, not normal driving.')
    run(parser.parse_args())
