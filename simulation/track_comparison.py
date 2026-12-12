"""Compare scene compatibility without inventing cross-scene lane/lap truth."""

import argparse
import hashlib
import html
import json
import math
from pathlib import Path
import statistics
import subprocess
import time
from types import SimpleNamespace

import numpy as np
from PIL import Image, ImageDraw

from .prepare import DEFAULT_PLAYER, ROOT
from .tracks import PROJECT_TRACKS, TRACKS, format_finish

LAP_SCOPE = ('Ranks this controller on the five project layouts using completed laps with its '
             'sampled vehicle center in the painted road. Physical racing requires separate validation.')
CONTINUITY_SCOPE = ('Experimental comparison of driving continuity. Stock scenes lack verified '
                    'lap counts and painted-road boundaries, so this selection is ranked by motion.')
MOTION_EPSILON = .0005  # Telemetry position units per retained interval, not meters.
MIN_MOVING_COVERAGE = .90  # Project diagnostic gate; not a lane-compliance threshold.
LAP_WINDOW_SECONDS = 60


def uncalibrated_assessment(records, output):
    """Do not map another scene onto the Waveshare texture or count oval laps."""
    result = {
        'scope': 'Uncalibrated scene: trajectory only. Painted-lane exits and completed laps are unknown.',
        'observed_frames': len(records), 'centers_outside_asphalt': None,
        'completed_center_circuits': None,
    }
    canvas = Image.new('RGB', (800, 600), (22, 29, 38))
    draw = ImageDraw.Draw(canvas)
    draw.text((15, 12), 'Observed x/z positions; no road geometry or lane-compliance claim', fill='white')
    if records:
        points = np.array([[r['evaluation']['pos'][0], r['evaluation']['pos'][2]] for r in records])
        span = np.maximum(np.ptp(points, axis=0), .01)
        scale = min(740/span[0], 500/span[1])
        screen = (points-points.min(axis=0))*scale + [30, 55]
        if len(screen) > 1:
            draw.line([tuple(p) for p in screen], fill=(0, 180, 255), width=3)
        x, y = screen[0]
        draw.ellipse((x-5, y-5, x+5, y+5), fill='yellow')
    canvas.save(output/'trajectory.png')
    (output/'evaluation.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    return result


def run_metrics(summary, records, seconds):
    """Telemetry observes motion only; controller inputs remain images only."""
    if not math.isfinite(seconds) or seconds <= 0:
        raise ValueError('Comparison window must be finite and positive.')
    moving_s = distance = brake_s = stalled_s = 0.
    collision_samples = sum(r['evaluation'].get('hit') not in (None, '', 'none') for r in records)
    for a, b in zip(records, records[1:]):
        start, end = max(0., a['elapsed_s']), min(seconds, b['elapsed_s'])
        dt = max(0., end-start)
        displacement = math.dist(a['evaluation']['pos'], b['evaluation']['pos'])
        if not math.isfinite(displacement) or not math.isfinite(dt):
            raise ValueError('Non-finite trajectory telemetry.')
        distance += displacement
        active = a['decision']['brake'] == 0 and a['decision']['throttle'] > 0
        if active and displacement > MOTION_EPSILON:
            moving_s += dt
        elif active:
            stalled_s += dt
        else:
            brake_s += dt
    complete = (summary['termination_reason'] == 'time_limit'
                and summary['duration_s'] >= seconds and collision_samples == 0 and len(records) >= 2)
    assessment = summary.get('center_assessment', {})
    calibrated = TRACKS[summary['track']]['painted_assessment']
    completions = assessment.get('completed_center_circuits')
    laps = [lap for lap in (completions or []) if lap['elapsed_s'] <= seconds]
    lap_times = [lap['elapsed_s'] for lap in laps] if calibrated else None
    in_lane_times = [lap['elapsed_s'] for lap in laps
                     if lap.get('sampled_center_inside', lap.get('all_centers_inside_so_far', False))]
    return {
        'duration_s': summary['duration_s'], 'frames': len(records),
        'termination_reason': summary['termination_reason'], 'complete_no_reported_collision': complete,
        'moving_control_s': moving_s, 'moving_control_fraction_of_window': moving_s/seconds,
        'braking_s_observed': brake_s, 'commanded_but_stationary_s': stalled_s,
        'distance_telemetry_units': distance, 'reported_collision_samples': collision_samples,
        'painted_lane_assessment_available': calibrated,
        'painted_center_outside_samples': assessment.get('centers_outside_asphalt') if calibrated else None,
        'geometric_lap_completion_times_s': lap_times,
        'sampled_center_compliant_laps': (
            len(in_lane_times) if calibrated and assessment else None),
        'third_in_lane_finish_s': in_lane_times[2] if calibrated and len(in_lane_times) >= 3 else None,
        'first_lap_under_60_with_sampled_center_inside': (
            bool(completions and completions[0]['elapsed_s'] < 60
                 and completions[0]['all_centers_inside_so_far']) if calibrated else None),
        'native_lap_counter_max_unverified': max((r['evaluation'].get('native_laps', 0) for r in records), default=0),
    }


def rank_results(tracks, repeats, *, laps_only=False):
    """Failures count in every denominator; ties share a rank, not an arbitrary winner."""
    ranking = []
    compare_laps = all(TRACKS[track]['painted_assessment'] for track in tracks)
    if laps_only and not compare_laps:
        raise ValueError('Lap ranking requires measured road geometry for every track.')
    if laps_only and repeats != 1:
        raise ValueError('The minute ranking requires one trial per track.')
    for track, trials in tracks.items():
        if len(trials) != repeats:
            raise ValueError('Incomplete comparison: every track needs every planned repeat.')
        metrics = [t.get('metrics') for t in trials]
        fractions = [m['moving_control_fraction_of_window'] if m else 0. for m in metrics]
        complete = sum(bool(m and m['complete_no_reported_collision']
                            and m['moving_control_fraction_of_window'] >= MIN_MOVING_COVERAGE) for m in metrics)
        key = (complete/repeats, round(min(fractions), 3), round(statistics.median(fractions), 3))
        measured_laps = [m.get('sampled_center_compliant_laps') if m else None for m in metrics]
        laps = [count or 0 for count in measured_laps]
        if laps_only:
            finish = metrics[0].get('third_in_lane_finish_s') if metrics[0] else None
            if metrics[0] and 'third_in_lane_finish_s' not in metrics[0]:
                # Older comparisons recorded all finishes but only a count of compliant laps.
                finishes = metrics[0].get('geometric_lap_completion_times_s') or []
                if len(finishes) == measured_laps[0] and len(finishes) >= 3:
                    finish = finishes[2]
            # Use the displayed precision so equal displayed times share a rank.
            key = (measured_laps[0] is not None, laps[0], finish is not None,
                   -round(finish, 2) if finish is not None else 0)
        elif compare_laps:
            key = (min(laps), statistics.median(laps), *key)
        ranking.append({'track': track, 'name': TRACKS[track]['name'],
                        'completed_windows': complete, 'planned_repeats': repeats,
                        'failed_attempts': sum(m is None for m in metrics),
                        'worst_moving_fraction': min(fractions),
                        'median_moving_fraction': statistics.median(fractions),
                        'compliant_laps_per_attempt': laps if compare_laps else None,
                        'sort_key': list(key)})
        if laps_only:
            ranking[-1]['third_in_lane_finish_s'] = finish
    ranking.sort(key=lambda row: tuple(row['sort_key']), reverse=True)
    previous = None
    for index, row in enumerate(ranking, 1):
        row['rank'] = index if row['sort_key'] != previous else ranking[index-2]['rank']
        previous = row['sort_key']
        if laps_only and not row['sort_key'][0]:
            row['rank'] = None
    return ranking


def write_report(output, result):
    escape = html.escape
    rows = []
    compare_laps = all(TRACKS[track]['painted_assessment'] for track in result['trials'])
    scope = LAP_SCOPE if compare_laps else CONTINUITY_SCOPE
    laps_only = result.get('laps_only', False)
    for row in result['ranking']:
        track = row['track']
        trials = result['trials'][track]
        links = []
        details = []
        for i, trial in enumerate(trials, 1):
            target = f'{trial.get("output", f"{track}-{i}")}/report.html'
            if (output/target).is_file():
                links.append(f'<a href="{escape(target, quote=True)}">Replay {i}</a>')
            elif not trial.get('metrics'):
                links.append(f'Run {i}: unavailable')
            else:
                links.append(f'Run {i}: no Replay')
            if trial.get('metrics'):
                m = trial['metrics']
                laps = m['geometric_lap_completion_times_s']
                lane = (f'{len(laps)} laps; {m["sampled_center_compliant_laps"]} with sampled center in lane; '
                        f'{m["painted_center_outside_samples"]} outside center samples'
                        if laps is not None else 'Laps and lane exits: UNKNOWN')
                details.append(f'<li>Run {i}: {m["duration_s"]:.2f}s, {m["frames"]} frames, '
                               f'{escape(m["termination_reason"])}; {lane}; '
                               f'{m["reported_collision_samples"]} reported collision samples.</li>')
            else:
                details.append(f'<li>Run {i}: {escape(trial["error"])}</li>')
        count = trials[0].get('metrics', {}).get('sampled_center_compliant_laps') if laps_only else None
        lap_cell = ''
        if laps_only:
            finish = format_finish(row.get('third_in_lane_finish_s'))
            lap_cell = f'<td>{count if count is not None else "Unavailable"}</td><td>{finish}</td>'
        rows.append(f'<tr><td>{row["rank"] if row["rank"] is not None else "—"}</td><td>{escape(row["name"])}</td>{lap_cell}'
                    f'<td>{row["completed_windows"]}/{row["planned_repeats"]}</td>'
                    f'<td>{100*row["worst_moving_fraction"]:.1f}%</td>'
                    f'<td>{100*row["median_moving_fraction"]:.1f}%</td>'
                    f'<td>{" | ".join(links)}<ul>{"".join(details)}</ul></td></tr>')
    winners = ', '.join(row['name'] for row in result['ranking'] if row['rank'] == 1)
    if compare_laps and not any(any(row['compliant_laps_per_attempt']) for row in result['ranking']):
        winners = 'No track recorded a complete in-lane lap.'
    elif not compare_laps and not any(row['median_moving_fraction'] > 0 for row in result['ranking']):
        winners = 'No track recorded sustained motion.'
    rank_rule = ('Sort by the fewest in-lane laps across repeats, then median in-lane laps. '
                 'The full-window fraction and moving coverage break ties.' if compare_laps else
                 'Sort by full-window fraction, then worst and median moving-control coverage.')
    lap_column = '<th>Laps in 60 s</th><th>Time to 3rd in-lane lap</th>' if laps_only else ''
    if laps_only:
        rank_rule = ('Equal lap counts are ranked by elapsed time from the start to the third in-lane finish, '
                     'fastest first. Equal times to 0.01 s share a rank, as do equal counts below three.')
    page = f'''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ex4 track comparison</title><style>
body{{background:#141922;color:#eee;font:17px system-ui;margin:24px;line-height:1.5}}
a{{color:#9ed1ff}}table{{border-collapse:collapse;width:100%}}th,td{{padding:12px;border:1px solid #718096;text-align:left;vertical-align:top}}
.scroll{{overflow-x:auto}}.notice{{padding:14px;background:#493b20;border:1px solid #edcf80}}
</style><h1>Which scene does this controller handle most consistently?</h1>
<p class="notice">{escape(scope)}</p><h2>Leader: {escape(winners)}</h2>
<p>Same unchanged controller/profile, camera and {result['seconds']} s requested window;
{result['repeats']} fresh-player runs per track.</p>
<div class="scroll"><table><thead><tr><th>Rank</th><th>Scene</th>{lap_column}<th>Full moving windows</th>
<th>Worst moving-control coverage</th><th>Median coverage</th><th>Evidence / every attempt</th></tr></thead>
<tbody>{''.join(rows)}</tbody></table></div>
<p>A full moving window reaches its time limit, has no reported collision and at least
{100*MIN_MOVING_COVERAGE:.0f}% moving-control coverage. This is a project diagnostic gate.
{rank_rule} Moving coverage has 0.001 resolution for ties.
Moving-control coverage means an interval with forward command, no brake and position change &gt;{MOTION_EPSILON}
telemetry units, divided by the entire requested window. Stationary/no-image/error time cannot improve it.
Distance, confidence and unverified native lap/CTE values do not determine rank.</p>
<p>The painted-road measurement checks the vehicle center at retained samples.
Review the Replay and trajectory to see the full drive and the location of each sample.</p>
<p><a href="results.json">All measurements, errors, configuration and provenance</a></p></html>'''
    (output/'report.html').write_text(page, encoding='utf-8')


def compare(args):
    from .autonomous import run
    from .smoke import open_report
    if not math.isfinite(args.seconds) or args.seconds <= 0 or args.repeats < 1:
        raise ValueError('Use a finite positive duration and at least one repeat.')
    if len(set(args.tracks)) != len(args.tracks):
        raise ValueError('Do not list a track twice.')
    if any(track not in TRACKS for track in args.tracks):
        raise ValueError('Unknown track.')
    laps_only = getattr(args, 'laps_only', False)
    if laps_only and (args.seconds != LAP_WINDOW_SECONDS or args.repeats != 1
                      or any(track not in PROJECT_TRACKS for track in args.tracks)):
        raise ValueError('Use one 60-second trial per project track for a laps-per-minute ranking.')
    stop_file = getattr(args, 'stop_file', None)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    scope = LAP_SCOPE if all(track in PROJECT_TRACKS for track in args.tracks) else CONTINUITY_SCOPE
    result = {'scope': scope, 'seconds': args.seconds, 'repeats': args.repeats, 'laps_only': laps_only,
              'motion_epsilon_telemetry_units': MOTION_EPSILON, 'trials': {}, 'ranking': [],
              'minimum_moving_coverage_for_full_window': MIN_MOVING_COVERAGE,
              'camera_and_player_config': json.loads((ROOT/'simulation/config.json').read_text()),
              'profile': json.loads(args.config.read_text()) if args.config else {},
              'git_head': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
              'git_dirty': bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True).strip()),
              'source_sha256': {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in
                                ['simulation/autonomous.py', 'simulation/controller.py', 'simulation/runtime.py',
                                 'simulation/track.py', 'simulation/tracks.py', 'simulation/evaluate.py',
                                 'simulation/prepare.py', 'simulation/track_comparison.py']}}
    for track in args.tracks:
        result['trials'][track] = []
        for repeat in range(1, args.repeats+1):
            if stop_file and stop_file.exists():
                return result
            folder = output/f'{track}-{repeat}'
            print(f'Comparing {TRACKS[track]["name"]}: run {repeat}/{args.repeats}', flush=True)
            trial = {'output': folder.name}
            try:
                run(SimpleNamespace(output=folder, seconds=args.seconds, player=args.player,
                                    show=args.visible, config=args.config, blank_after=None,
                                    track=track, open_report=False, stop_file=stop_file))
                summary = json.loads((folder/'summary.json').read_text())
                records = [json.loads(line) for line in (folder/'decisions.jsonl').read_text().splitlines()]
                trial['metrics'] = run_metrics(summary, records, args.seconds)
            except Exception as exc:
                trial['error'] = f'{type(exc).__name__}: {exc}'
                print(f'Attempt failed (retained): {trial["error"]}', flush=True)
            result['trials'][track].append(trial)
            (output/'partial-results.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    if stop_file and stop_file.exists():
        return result
    result['ranking'] = rank_results(result['trials'], args.repeats, laps_only=laps_only)
    (output/'results.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    write_report(output, result)
    print(f'Comparison report: {output/"report.html"}', flush=True)
    for row in result['ranking']:
        laps = row['compliant_laps_per_attempt']
        lap_result = f'in-lane laps {laps}; ' if laps is not None else ''
        if laps_only:
            lap_result += f'time to 3rd in-lane lap {format_finish(row["third_in_lane_finish_s"])}; '
        print(f'{row["rank"]}. {row["name"]}: {row["completed_windows"]}/{row["planned_repeats"]} full moving windows; '
              f'{lap_result}median moving coverage {100*row["median_moving_fraction"]:.1f}%', flush=True)
    if args.show:
        open_report(output/'report.html')
    if any(row['failed_attempts'] for row in result['ranking']):
        raise RuntimeError('Comparison contains failed attempts; inspect the report. No failed run is a success.')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tracks', choices=TRACKS, nargs='+', default=list(PROJECT_TRACKS))
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--player', type=Path, default=DEFAULT_PLAYER)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--output', type=Path, default=ROOT/'runs'/('track-comparison-'+time.strftime('%Y%m%d-%H%M%S')))
    parser.add_argument('--show', action='store_true', help='Open the comparison HTML after every attempt finishes.')
    parser.add_argument('--visible', action='store_true', help='Show each DonkeySim player while running.')
    parser.add_argument('--laps-only', action='store_true', help='Rank single 60-second trials by in-lane laps, then time to the third in-lane finish.')
    parser.add_argument('--stop-file', type=Path, help='Stop the comparison when the launcher requests it.')
    compare(parser.parse_args())
