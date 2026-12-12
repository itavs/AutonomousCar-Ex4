"""Run image-only autonomous driving, saving every input and decision locally."""

import argparse
from dataclasses import asdict
import html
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
from .tracks import DEFAULT_TRACK, TRACKS, choose_track, track_configuration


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
    assessment = summary['center_assessment']
    laps = assessment.get('completed_center_circuits')
    if laps is None:
        lap_result = 'Lap count unavailable for this scene.'
    else:
        qualified = sum(lap['sampled_center_inside'] for lap in laps)
        lap_result = f'{len(laps)} completed laps. {qualified} with the sampled center in lane.'
    document = '''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Ex4 autonomous FPV</title>
<style>body{background:#141922;color:#eee;font:17px system-ui;max-width:1000px;margin:24px auto;padding:0 16px}
img{display:block;width:960px;max-width:100%}input{width:100%}button{font:inherit;margin:0 8px 8px 0;padding:6px 10px}
pre{white-space:pre-wrap}a{color:#a9d9ff}</style>
<h1>TRACK_NAME · FPV Replay</h1><p>LAP_RESULT</p>
<button id="play">Play / pause</button><span id="label"></span><br>
<input aria-label="Replay frame" id="seek" type="range" min="0" max="MAX" value="0"><br>
<img id="view" alt="Camera frame with the controller overlay">
<p id="laps"></p>
<p>Yellow shows the estimated road center. Cyan marks visible boundaries and orange marks clipped ones.</p>
<p><a href="decisions.jsonl">All decisions and separate evaluation telemetry</a> |
<a href="summary.json">Summary</a> | <a href="evaluation.json">Center trajectory assessment</a></p>
<p>ASSESSMENT_SCOPE</p><img src="trajectory.png">
<details><summary>Run details</summary><pre>SUMMARY</pre></details>
<script>const frames=FRAMES, laps=LAPS;let playing=false;const seek=document.getElementById('seek');
function show(){const i=Number(seek.value);document.getElementById('view').src='overlay/'+String(i).padStart(5,'0')+'.jpg';
const completed=laps?.filter(lap=>lap.frame<=i).length;
document.getElementById('label').textContent=' '+frames[i].t.toFixed(2)+'s · '+(completed===undefined?'':'Laps: '+completed+' · ')+frames[i].reason;}
for(const lap of laps??[]){const button=document.createElement('button');
button.textContent='Lap '+lap.circuit+' finish · '+lap.elapsed_s.toFixed(2)+' s';
button.onclick=()=>{playing=false;seek.value=lap.frame;show();};document.getElementById('laps').append(button);}
seek.oninput=show;document.getElementById('play').onclick=()=>playing=!playing;
setInterval(()=>{if(playing){seek.value=(Number(seek.value)+1)%frames.length;show();}},50);show();</script></html>'''
    scope = assessment.get('scope', 'No trajectory assessment available.')
    document = document.replace('TRACK_NAME', html.escape(TRACKS[summary['track']]['name']))
    document = document.replace('LAP_RESULT', html.escape(lap_result))
    document = document.replace('ASSESSMENT_SCOPE', html.escape(scope))
    document = document.replace('SUMMARY', html.escape(json.dumps(summary, indent=2)))
    document = document.replace('MAX', str(len(records)-1)).replace('FRAMES', json.dumps(frames)).replace('LAPS', json.dumps(laps))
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
    track = getattr(args, 'track', None) or DEFAULT_TRACK
    simulation_configuration = track_configuration(json.loads((ROOT/'simulation/config.json').read_text()), track)
    controller = ImageController(profile.get('simulation'))
    records, processing = [], []
    reason = 'time_limit'
    start = None
    lost_since = None
    # Preserve the old three-argument call/default scene for existing callers.
    session_args = (args.player, output, args.show)
    if track != DEFAULT_TRACK:
        session_args += (track,)
    with player_session(*session_args) as (env, feed, packet):
        start = time.perf_counter()
        with (output/'decisions.jsonl').open('w', encoding='utf-8') as log:
            while time.perf_counter()-start < args.seconds:
                elapsed = time.perf_counter()-start
                if getattr(args, 'stop_file', None) and args.stop_file.exists():
                    reason = 'user_stopped'
                    break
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
    if TRACKS[track]['painted_assessment']:
        summary['center_assessment'] = evaluate(records, output, track)
    else:
        from .track_comparison import uncalibrated_assessment
        summary['center_assessment'] = uncalibrated_assessment(records, output)
    summary['track'] = track
    summary['requested_seconds'] = args.seconds
    (output/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    if records:
        report(output, summary, records)
    print(json.dumps(summary, indent=2), flush=True)
    if args.show and records and getattr(args, 'open_report', True):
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
    parser.add_argument('--track', choices=TRACKS, default=None, help='Scene to drive; default: waveshare project mat.')
    parser.add_argument('--choose-track', action='store_true', help='Choose a scene from a numbered terminal menu.')
    parser.add_argument('--list-tracks', action='store_true', help='List the configured scene choices and exit.')
    parser.add_argument('--no-open-report', action='store_true', help='Keep the visible player but open Replay only on request.')
    parser.add_argument('--stop-file', type=Path, help='Launcher cancellation signal; stops with normal player cleanup.')
    args = parser.parse_args()
    args.open_report = not args.no_open_report
    if args.list_tracks:
        for key, track in TRACKS.items():
            print(f'{key}: {track["name"]} - {track["description"]}')
        parser.exit()
    if args.choose_track:
        if args.track:
            parser.error('Use --track or --choose-track, not both.')
        try:
            args.track = choose_track()
        except ValueError as exc:
            parser.error(str(exc))
    run(args)
