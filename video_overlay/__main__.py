"""Analyze recorded RC FPV video, export verified overlays, optionally display live."""

import argparse
from collections import Counter
from dataclasses import asdict
import json
import html
from pathlib import Path
import platform
import time

import av
import numpy as np

from .analysis import LaneAnalyzer
from .io import VideoWriter, read_video, stamp, verify
from .preview import Preview
from .render import overlay


def process(source, output, show=False, encode=True, profile=None):
    output.mkdir(parents=True, exist_ok=True)
    target, partial = output/'overlay.mp4', output/'overlay.partial.mp4'
    if target.exists() or partial.exists() or (output/'decisions.jsonl').exists():
        raise FileExistsError('Choose a new --output directory; existing runs are protected.')
    analyzer, expected, rows = LaneAnalyzer((profile or {}).get('video')), [], []
    writer, preview = None, None
    try:
        if show:
            preview = Preview()
        started = time.perf_counter()
        samples = iter(read_video(source))
        with (output/'decisions.jsonl').open('w', encoding='utf-8') as log:
            while True:
                tick = time.perf_counter()
                try:
                    sample = next(samples)
                except StopIteration:
                    break
                expected.append(stamp(sample))
                rgb = sample.frame.to_ndarray(format='rgb24', threads=1,
                                              **({'width':960, 'height':540} if show else {}))
                before_analysis = time.perf_counter()
                small = sample.frame.to_ndarray(format='rgb24', width=320, height=180, threads=1)
                result = analyzer.update(small, sample.seconds)
                analysis_s = time.perf_counter()-before_analysis
                canvas = overlay(rgb, result, sample.index, sample.seconds)
                if encode:
                    if writer is None:
                        writer = VideoWriter(partial, sample)
                    writer.write(av.VideoFrame.from_image(canvas), sample)
                active_s = time.perf_counter()-tick
                delivery = None
                if preview:
                    delivery = preview.present(canvas, sample, started)
                    active_s += delivery['jpeg_s']+delivery['delivery_s']
                row = {'frame': sample.index, 'pts': sample.pts,
                       'time_base': str(sample.time_base), 'time_s': sample.seconds,
                       'duration_s': float(sample.duration*sample.time_base),
                       'analysis': asdict(result), 'analysis_s': analysis_s,
                       'pipeline_active_s': active_s, 'preview': delivery}
                log.write(json.dumps(row)+'\n')
                rows.append(row)
                if sample.index % 200 == 0:
                    print(f'{sample.seconds:.2f}s frame={sample.index} {result.status}', flush=True)
        if preview:
            time.sleep(max(0, started+float(sum(expected[-1][:2]))-time.perf_counter()))
        if writer is not None:
            writer.close()
            writer = None
        pipeline_wall = time.perf_counter()-started
        verify_started = time.perf_counter()
        validation = verify(partial, expected) if encode else {
            'frames': len(expected), 'dimensions': list(expected[0][2:]),
            'total_presentation_s': float(sum(expected[-1][:2])),
            'note': 'Live analysis pass; no video encoding in this measurement.'}
        verification_s = time.perf_counter()-verify_started
        if encode:
            partial.replace(target)
        counts = Counter(row['analysis']['status'] for row in rows)
        analysis_ms = np.array([row['analysis_s']*1000 for row in rows])
        active = sum(row['pipeline_active_s'] for row in rows)
        lags = [row['preview']['lag_s'] for row in rows] if preview else []
        summary = {'source': source.name, 'profile': profile, 'mode': 'source-paced live analysis (no video encoding)' if show else 'unpaced export',
                   'python': platform.python_version(), 'platform': platform.platform(), 'av': av.__version__,
                   'validation': validation, 'frames': len(rows), 'pipeline_wall_s': pipeline_wall,
                   'pipeline_wall_fps': len(rows)/pipeline_wall, 'active_pipeline_fps': len(rows)/active,
                   'analysis_ms_median': float(np.median(analysis_ms)),
                   'analysis_ms_p95': float(np.percentile(analysis_ms,95)),
                   'analysis_ms_max': float(max(analysis_ms)),
                   'verification_decode_s': verification_s,
                   'status_counts': {key: counts[key] for key in ['VALID','PARTIAL','INVALID']},
                   'status_percent': {key: 100*counts[key]/len(rows) for key in ['VALID','PARTIAL','INVALID']},
                   'preview_delivery_lag_s_max': max(lags) if lags else None,
                   'preview_delivery_lag_s_p95': float(np.percentile(lags,95)) if lags else None,
                   'preview_delivery_lag_s_final': lags[-1] if lags else None,
                   'preview_delivered_frames': preview.delivered+1 if preview else 0,
                   'preview_dimensions': [960,540] if preview else None,
                   'timing_scope': 'Analysis: downscale to RGB, lane analysis and commands. Pipeline wall time: decode, RGB conversion, drawing and log writing; export draws at source resolution and adds H264 encoding; live draws a 960x540 preview and adds JPEG, socket delivery and source pacing. Active FPS excludes pacing, log writes and final flushing. Verification is separate. Browser paint and monitor latency are not measured.'}
        (output/'summary.json').write_text(json.dumps(summary,indent=2), encoding='utf-8')
        (output/'report.html').write_text(
            '<!doctype html><meta charset="utf-8"><title>FPV overlay result</title>'
            '<style>body{font:18px system-ui;background:#141922;color:white;margin:25px}video{width:960px;max-width:95vw}pre{white-space:pre-wrap}</style>'
            '<h1>FPV overlay result</h1><p>Saved-video player: python -m video_overlay.play '+
            html.escape(str(target if encode else output.parent/'overlay.mp4'))+'</p><pre>'+
            html.escape(json.dumps(summary,indent=2))+'</pre>',encoding='utf-8')
        print(json.dumps(summary,indent=2),flush=True)
        print(f'Validated video: {target.resolve()}' if encode else 'Live analysis pass complete.',flush=True)
        return summary
    except Exception as exc:
        (output/'failure.json').write_text(json.dumps({'error':str(exc),'validated':False}),encoding='utf-8')
        raise
    finally:
        if writer is not None:
            writer.container.close()
        if preview:
            preview.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--config', type=Path, help='Optional frozen benchmark/tuning JSON profile.')
    parser.add_argument('--show', action='store_true', help='Analyze now at source timing in a local browser preview.')
    parser.add_argument('--live-only', action='store_true', help='Live measurement only; no encoded video.')
    args = parser.parse_args()
    output = args.output or Path('runs/video-overlay')/args.source.stem/time.strftime('%Y%m%d-%H%M%S')
    try:
        profile = json.loads(args.config.read_text()) if args.config else None
        if args.show or args.live_only:
            print('Phase 1: live source-paced processing; encoding is measured separately.',flush=True)
            process(args.source, output/'live', show=True, encode=False, profile=profile)
        if not args.live_only:
            print('Exporting and validating the full-resolution overlay...',flush=True)
            process(args.source, output, profile=profile)
            if args.show:
                from .play import play_file
                play_file(output/'overlay.mp4')
    except Exception as exc:
        parser.exit(1,f'FPV processing failed: {exc}\nPartial files are not validated outputs.\n')


if __name__ == '__main__':
    main()
