"""Reproduce the Task 7 baseline; source media and all visual output stay local."""

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import html
import json
from pathlib import Path
import platform
import subprocess
import sys
import time

from PIL import ImageDraw

from video_overlay.analysis import LaneAnalyzer
from video_overlay.io import read_video
from .metrics import estimate_at, video_groups, circuit_metrics

ROOT = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def canonical(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def git(*args):
    return subprocess.check_output(['git', *args], cwd=ROOT, text=True).strip()


def validate_profile(profile):
    limits = {'simulation': {'steering_gain': (0, 3), 'throttle_scale': (0, 2),
                             'steering_current_weight': (0, 1)},
              'video': {'max_paint_gap_px': (0, 160), 'width_history_weight': (0, 1),
                        'steering_tau_s': (.001, 2)}}
    for domain, fields in limits.items():
        if set(profile[domain]) != set(fields):
            raise ValueError(f'Unexpected or missing {domain} parameters.')
        for key, (low, high) in fields.items():
            if not low <= profile[domain][key] <= high:
                raise ValueError(f'Out-of-range parameter {domain}.{key}')


def verify_sources(manifest):
    for video, source in manifest['videos'].items():
        path = ROOT/source['path']
        if not path.is_file():
            raise FileNotFoundError(f'Missing local video {video}: {source["path"]}. See docs/TRAINING_BENCHMARK.md.')
        if digest(path) != source['sha256']:
            raise ValueError(f'Video {video} does not match the frozen source SHA256.')


def analyze_videos(profile, references, manifest, split, output):
    samples = [dict(s) for s in references['samples'] if split == 'all' or s['split'] == split]
    images = output/'images'
    images.mkdir()
    processed, analysis_ms = {}, []
    gallery = []
    command_descriptions = {}
    for video, source in manifest['videos'].items():
        selected = {s['frame']: s for s in samples if s['video'] == video}
        analyzer = LaneAnalyzer(profile['video'])
        count = 0
        command_rows, last_wheel, changes = [], None, []
        windows = read(ROOT/'evaluation/protocol.json')['video_evaluation_windows'][video]
        for sample in read_video(ROOT/source['path']):
            if sample.index > max(selected, default=-1):
                break
            small = sample.frame.to_ndarray(format='rgb24', width=320, height=180, threads=1)
            tick = time.perf_counter()
            prediction = analyzer.update(small, sample.seconds)
            analysis_ms.append((time.perf_counter()-tick)*1000)
            count += 1
            if any(a <= sample.seconds < b for a,b in windows):
                command_rows.append((prediction.wheel,prediction.speed))
                if prediction.wheel is not None and last_wheel is not None:
                    changes.append(abs(prediction.wheel-last_wheel))
                last_wheel = prediction.wheel
            else:
                last_wheel = None
            if sample.index not in selected:
                continue
            ref = selected[sample.index]
            if (sample.pts != ref['pts'] or sample.frame.width != ref['width'] or sample.frame.height != ref['height']):
                raise ValueError(f'Source/reference alignment mismatch: {ref["id"]}')
            ref['prediction'] = asdict(prediction)
            original = sample.frame.to_image()
            original.save(images/f'{ref["id"]}-source.jpg', quality=90)
            marked = original.copy()
            draw = ImageDraw.Draw(marked)
            for p in ref['points']:
                if p['center_x'] is not None:
                    x, y = p['center_x'], p['y']
                    draw.line((p['left_x'], y, p['right_x'], y), fill='cyan', width=3)
                    draw.ellipse((x-10, y-10, x+10, y+10), fill='magenta')
                else:
                    draw.text((25, p['y']), p['reason'], fill='magenta', stroke_width=1)
            marked.save(images/f'{ref["id"]}-reference.jpg', quality=90)
            if len(prediction.centers)>1:
                draw.line([((p[0]+.5)*ref['width']/320-.5,
                            (p[1]+.5)*ref['height']/180-.5) for p in prediction.centers], fill='yellow', width=6)
            marked.save(images/f'{ref["id"]}-prediction.jpg', quality=90)
            point_results = [{'y': p['y'], 'reference_x': p['center_x'],
                              'estimated_x': estimate_at(ref['prediction'], p['y'], ref['width'], ref['height'])}
                             for p in ref['points']]
            gallery.append((ref, point_results))
        processed[video] = count
        valid_wheels = [w for w,s in command_rows if w is not None]
        command_descriptions[video] = {
            'frames_in_evaluation_windows': len(command_rows), 'wheel_available_frames': len(valid_wheels),
            'near_saturated_wheel_frames': sum(w<=1 or w>=99 for w in valid_wheels),
            'consecutive_valid_wheel_pairs': len(changes),
            'max_consecutive_wheel_change_percentage_points': max(changes) if changes else None,
            'speed_range_percent': [min(s for w,s in command_rows),max(s for w,s in command_rows)] if command_rows else None,
            'scope':'Descriptive requests only; no synchronized physical driver-command ground truth.'}
        print(f'Video {video}: processed {count} causal-prefix frames.', flush=True)
    if any('prediction' not in s for s in samples):
        raise ValueError('Some frozen reference frames were not decoded.')
    import numpy as np
    return samples, gallery, {'causal_prefix_frames_by_video': processed,
                             'analysis_frames': len(analysis_ms),
                             'analysis_median_ms': float(np.median(analysis_ms)),
                             'analysis_p95_ms': float(np.percentile(analysis_ms,95)),
                             'scope': 'LaneAnalyzer.update only, after RGB320x180 conversion; offline unpaced scoring, not live-display proof.'}, command_descriptions


def simulation_results(paths, profile):
    from simulation.evaluate import center_observations
    results = []
    for path in paths:
        summary = read(path/'summary.json')
        if summary.get('profile') != profile:
            raise ValueError(f'Simulator profile mismatch: {path.name}')
        if summary.get('injected_blank_after_s') is not None:
            raise ValueError('Fault-injection runs cannot be used as normal baseline trials.')
        if summary.get('simulation_configuration') is not None and summary['simulation_configuration'] != read(ROOT/'simulation/config.json'):
            raise ValueError('Simulator track/camera configuration mismatch.')
        records = [json.loads(line) for line in (path/'decisions.jsonl').read_text().splitlines()]
        _, distances, inside, progress = center_observations(records)
        result = circuit_metrics([r['elapsed_s'] for r in records], inside, progress)
        result.update(run=path.name, duration_s=summary['duration_s'],
                      complete_window=summary['duration_s']>=60 and summary['termination_reason']=='time_limit',
                      termination_reason=summary['termination_reason'], frames=summary['frames_processed'],
                      processed_fps=summary['processed_fps'],
                      configuration_recorded='simulation_configuration' in summary,
                      max_center_distance_texture_px=float(max(distances)),
                      native_cte_abs_max=max(abs(r['evaluation']['cte']) for r in records))
        results.append(result)
    return results


def write_gallery(output, gallery, result):
    parts = ['<!doctype html><meta charset="utf-8"><title>Task 7 local benchmark</title>',
             '<style>body{font:18px system-ui;background:#141922;color:white;max-width:1100px;margin:30px auto}img{width:100%}pre{white-space:pre-wrap}select{font:inherit}</style>',
             '<h1>Local benchmark and provisional reference review</h1>',
             '<p>Default: original source only. Magenta: agent reference center; cyan: estimated outer bounds. Yellow: algorithm. Review references before exposing the algorithm. Numeric labels are provisional and not independently human validated.</p>',
             '<p>Select view: <select id="mode"><option>source</option><option>reference</option><option>prediction</option></select></p>',
             '<details><summary>Metrics and provenance</summary><pre>'+html.escape(json.dumps(result,indent=2))+'</pre></details>']
    for ref, point_results in gallery:
        parts += [f'<h2>{html.escape(ref["id"])} — actual PTS {ref["time_s"]:.6f}s / frame {ref["frame"]}</h2>',
                  '<p>'+html.escape(ref.get('note',''))+'</p>',
                  f'<img data-id="{ref["id"]}" src="images/{ref["id"]}-source.jpg">',
                  '<details><summary>Prediction and reference point comparison</summary><pre>'+html.escape(json.dumps(
                      {'status':ref['prediction']['status'],'wheel':ref['prediction']['wheel'],
                       'speed':ref['prediction']['speed'],'points':point_results},indent=2))+'</pre></details>']
    parts.append('<script>document.getElementById("mode").onchange=e=>document.querySelectorAll("img").forEach(i=>i.src="images/"+i.dataset.id+"-"+e.target.value+".jpg");</script>')
    (output/'report.html').write_text('\n'.join(parts),encoding='utf-8')


def compare_results(current, previous):
    """Reject mismatched evidence; show deltas without claiming statistical significance."""
    for key in ['protocol_sha256', 'references_sha256', 'simulation_config_sha256']:
        if current['provenance'][key] != previous['provenance'][key]:
            raise ValueError(f'Cannot compare different benchmark conditions: {key}')
    if current['provenance']['source_manifest'] != previous['provenance']['source_manifest']:
        raise ValueError('Cannot compare different source manifests.')
    ids = lambda r: [(s['id'], s['pts']) for s in r['samples']]
    if ids(current) != ids(previous):
        raise ValueError('Cannot compare different sampled frames or splits.')
    video = {}
    for split in ['development','evaluation']:
        a,b=current['video'][split]['overall'],previous['video'][split]['overall']
        if not a['reference_points']:
            continue
        gain=b['missing_penalized_mae_widths']-a['missing_penalized_mae_widths']
        video[split]={'penalized_error_improvement_widths':gain,
                      'point_coverage_change':a['point_coverage']-b['point_coverage'],
                      'adjacent_flags_change':a['adjacent_road_points']-b['adjacent_road_points'],
                      'unsupported_flags_change':a['unsupported_line_points']-b['unsupported_line_points'],
                      'numeric_project_gate_met':gain>=.01 and a['point_coverage']>=b['point_coverage'] and
                          a['adjacent_road_points']<=b['adjacent_road_points'] and a['unsupported_line_points']<=b['unsupported_line_points']}
    def sim_stats(rows):
        if not rows:
            return None
        lap_times=[lap['lap_time_s'] for r in rows for lap in r['laps']]
        means=[sum(l['lap_time_s'] for l in r['laps'])/len(r['laps']) for r in rows if r['laps']]
        return {'repeats':len(rows),'min_center_compliant_laps':min(r['center_compliant_laps_in_60s'] for r in rows),
                'exit_events':sum(r['exit_events'] for r in rows),'incomplete_windows':sum(not r['complete_window'] for r in rows),
                'mean_lap_time_s':sum(lap_times)/len(lap_times) if lap_times else None,
                'run_mean_lap_time_range_s':max(means)-min(means) if means else None}
    return {'video':video,'simulation_current':sim_stats(current['simulation']),
            'simulation_reference':sim_stats(previous['simulation']),
            'interpretation':'Positive video improvement is better; retain coverage and semantic checks. Never prefer simulator timing differences smaller than repeat variation. Numeric gates alone do not validate provisional annotations.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'evaluation/baseline.json')
    parser.add_argument('--split', choices=['all','evaluation','development'], default='all')
    parser.add_argument('--video-only', action='store_true')
    parser.add_argument('--compare', type=Path, help='Compare against a previous compatible result.json or committed baseline_results.json.')
    parser.add_argument('--reuse-simulation-prefix', type=Path,
                        help='Explicitly re-score existing PREFIX-1 through PREFIX-3 runs, checking their profile.')
    parser.add_argument('--output', type=Path, default=ROOT/'runs'/('benchmark-'+datetime.now().strftime('%Y%m%d-%H%M%S')))
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.output.exists():
        raise FileExistsError('Choose a new output directory; benchmark evidence is never overwritten.')
    profile, protocol = read(args.config), read(ROOT/'evaluation/protocol.json')
    references, manifest = read(ROOT/'evaluation/references.json'), read(ROOT/'evaluation/source_manifest.json')
    validate_profile(profile)
    if args.config.resolve() == (ROOT/'evaluation/baseline.json').resolve() and canonical(profile) != manifest['configuration_sha256']:
        raise ValueError('Frozen baseline profile changed; use a separately named candidate profile.')
    if canonical(protocol) != manifest['protocol_sha256']:
        raise ValueError('Frozen protocol changed: version and re-freeze explicitly before comparison.')
    verify_sources(manifest)  # Fail before launching a simulator if local input is missing.
    args.output.mkdir(parents=True)
    simulation = []
    if not args.video_only:
        paths = []
        for repeat in range(1, protocol['simulation']['repeats']+1):
            if args.reuse_simulation_prefix:
                path = Path(f'{args.reuse_simulation_prefix}-{repeat}').resolve()
            else:
                path = args.output/f'simulation-{repeat}'
                subprocess.run([sys.executable,'-B','-m','simulation.autonomous','--seconds',str(protocol['simulation']['duration_s']),
                                '--config',str(args.config.resolve()),'--output',str(path)],cwd=ROOT,check=True)
            paths.append(path)
        simulation = simulation_results(paths, profile)
    samples, gallery, timing, commands = analyze_videos(profile,references,manifest,args.split,args.output)
    result = {'protocol':protocol['version'],'created_utc':datetime.now(timezone.utc).isoformat(),
              'provenance':{'head':git('rev-parse','HEAD'),'dirty':bool(git('status','--porcelain')),
                            'python':platform.python_version(),'platform':platform.platform(),
                            'config':profile,'configuration_sha256':canonical(profile),
                            'protocol_sha256':canonical(protocol),'references_sha256':canonical(references),
                            'source_manifest':manifest,
                            'code_sha256':{str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_text().replace('\r\n','\n').encode()).hexdigest()
                                           for folder in ['evaluation','simulation','video_overlay'] for p in sorted((ROOT/folder).glob('*.py'))},
                            'simulation_config_sha256':canonical(read(ROOT/'simulation/config.json')),
                            'simulation_reused':bool(args.reuse_simulation_prefix)},
              'simulation':simulation,'video':{split:video_groups([s for s in samples if s['split']==split])
                                              for split in ['development','evaluation']},
              'timing':timing,'command_descriptions':commands,'samples':samples}
    if args.compare:
        result['comparison'] = compare_results(result,read(args.compare))
    (args.output/'result.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    write_gallery(args.output,gallery,result)
    print(json.dumps({'simulation':simulation,'video':{k:v['overall'] for k,v in result['video'].items()},'timing':timing},indent=2))
    if 'comparison' in result:
        print(json.dumps(result['comparison'],indent=2))
    print(f'Local report: {args.output / "report.html"}')


if __name__ == '__main__':
    main()
