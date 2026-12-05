"""Create self-contained runs and re-validate their timing, decisions and pixels."""

from collections import Counter
from contextlib import closing, ExitStack
import csv
from dataclasses import asdict
from datetime import datetime, timezone
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile
import time
import uuid

import av
import numpy as np
from PIL import __version__ as pillow_version

from video_overlay.analysis import LaneAnalyzer
from video_overlay.io import Sample, VideoWriter, read_video, rational
from video_overlay.render import overlay

ROOT = Path(__file__).resolve().parents[1]
HEADER = ['time', 'frame', 'wheel', 'speed']
CSV_TOLERANCE = Fraction(1, 2_000_000_000)  # nearest decimal nanosecond


class ValidationError(ValueError):
    pass


def sha256(path):
    result = hashlib.sha256()
    with Path(path).open('rb') as handle:
        for block in iter(lambda: handle.read(1024*1024), b''):
            result.update(block)
    return result.hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def write_json(path, value):
    path = Path(path)
    temporary = path.with_suffix(path.suffix+'.pending')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    temporary.replace(path)


def software():
    paths = ['run_recording/core.py', 'video_overlay/io.py', 'video_overlay/analysis.py',
             'video_overlay/render.py', 'simulation/controller.py']
    font = Path('C:/Windows/Fonts/arial.ttf')
    return {'python':platform.python_version(), 'av':av.__version__, 'numpy':np.__version__,
            'pillow':pillow_version, 'ffmpeg':{k:list(v) for k,v in av.library_versions.items()},
            'renderer_font_sha256':sha256(font) if font.is_file() else 'Pillow-default',
            'code_sha256':{p:hashlib.sha256((ROOT/p).read_text(encoding='utf-8').encode()).hexdigest() for p in paths}}


def git_version():
    try:
        return {'head':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                'dirty':bool(subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).strip())}
    except (OSError, subprocess.CalledProcessError):
        return {'head':None, 'dirty':None}


def fixed_time(seconds):
    units = round(seconds*1_000_000_000)  # Fraction rounding is exact, ties-to-even.
    return f'{units//1_000_000_000}.{units%1_000_000_000:09d}'


def command_fields(result):
    if result.status == 'INVALID':
        if result.wheel is not None or result.speed != 0:
            raise ValidationError('INVALID must have no Wheel request and zero Speed request.')
        return '', '0.0'
    if result.wheel is None or not 0 <= result.wheel <= 100 or not 0 <= result.speed <= 100:
        raise ValidationError('Proposed commands are outside the recorded-analysis contract.')
    return f'{result.wheel:.1f}', f'{result.speed:.1f}'


def normalized_video(path):
    first = None
    with closing(read_video(path)) as samples:
        for sample in samples:
            if first is None:
                first = sample.pts
            yield Sample(sample.index, sample.frame, sample.pts-first, sample.duration, sample.time_base), sample.pts


def analyze(analyzer, sample):
    small = sample.frame.to_ndarray(format='rgb24',width=320,height=180,threads=1)
    return analyzer.update(small,sample.seconds)


def decision_record(sample, source_pts, result, run_id):
    return {'run_id':run_id, 'frame':sample.index, 'source_pts':source_pts, 'pts':sample.pts,
            'time_base':str(sample.time_base), 'duration_pts':sample.duration,
            'analysis':asdict(result)}


def file_entry(path):
    return {'name':path.name, 'bytes':path.stat().st_size, 'sha256':sha256(path)}


def create(source, output, config=None):
    source, output = Path(source).resolve(), Path(output).resolve()
    if not source.is_file():
        raise FileNotFoundError(f'Source video not found: {source.name}')
    profile = read_json(config or ROOT/'evaluation/baseline.json')
    output.mkdir(parents=True,exist_ok=False)  # Never touch a prior run, even a partial one.
    manifest = {'schema_version':1, 'run_id':str(uuid.uuid4()), 'mode':'recorded_analysis',
                'status':'recording', 'created_utc':datetime.now(timezone.utc).isoformat(),
                'git':git_version(), 'software':software(), 'profile':profile,
                'profile_sha256':hashlib.sha256(canonical(profile).encode()).hexdigest(),
                'command_semantics':{'kind':'proposed_only', 'physical_dispatch':False,
                    'wheel':'Percent: 50 straight, lower left, higher right; not measured wheel angle.',
                    'speed':'0-100 percent forward demand, not measured speed.',
                    'precision':'CSV and overlay commands both use Python .1f formatting of the same decision.',
                    'invalid':'wheel empty, speed 0.0; display Wheel N/A, Speed 0.0%; no valid center.'},
                'time_semantics':{'origin':'First presented source frame', 'frame_origin':0,
                    'csv_seconds_decimals':9, 'csv_tolerance_s':str(CSV_TOLERANCE),
                    'overlay_text_decimals':3, 'mux_tolerance':'One actual output time-base tick.'},
                'input_name':source.name,
                'original_storage':'Independent byte-for-byte copy; no link to external source required.',
                'files':{}}
    write_json(output/'manifest.json',manifest)
    writer = None
    started = time.perf_counter()
    try:
        original = output/('original'+(source.suffix.lower() or '.video'))
        original_hash = sha256(source)
        shutil.copy2(source,original)
        if sha256(original) != original_hash:
            raise ValidationError('Original copy differs from the supplied source bytes.')
        analyzer = LaneAnalyzer(profile.get('video'))
        count, first_source_pts, last = 0, None, None
        with closing(normalized_video(original)) as source_frames, \
             (output/'commands.partial.csv').open('w',newline='',encoding='utf-8') as csvfile, \
             (output/'decisions.partial.jsonl').open('w',encoding='utf-8') as log:
            rows = csv.writer(csvfile,lineterminator='\n')
            rows.writerow(HEADER)
            for sample, source_pts in source_frames:
                if writer is None:
                    first_source_pts = source_pts
                    writer = VideoWriter(output/'overlay.partial.mp4',sample)
                result = analyze(analyzer,sample)
                wheel, speed = command_fields(result)
                # One object supplies the renderer, CSV values and full-precision ledger.
                canvas = overlay(sample.frame.to_ndarray(format='rgb24',threads=1),result,sample.index,sample.seconds)
                writer.write(av.VideoFrame.from_image(canvas),sample)
                rows.writerow([fixed_time(sample.pts*sample.time_base),str(sample.index),wheel,speed])
                log.write(canonical(decision_record(sample,source_pts,result,manifest['run_id']))+'\n')
                count += 1
                last = sample
                if count%200 == 0:
                    print(f'Create: {count} frames, {sample.seconds:.3f}s',flush=True)
        if writer is None:
            raise ValidationError('Source has no presented frames.')
        writer.close()
        writer = None
        for name in ['overlay.mp4','commands.csv','decisions.jsonl']:
            stem,suffix = name.rsplit('.',1)
            (output/f'{stem}.partial.{suffix}').replace(output/name)
        manifest['files'] = {kind:file_entry(output/name) for kind,name in {
            'original':original.name, 'overlay':'overlay.mp4', 'csv':'commands.csv', 'decisions':'decisions.jsonl'}.items()}
        manifest.update(status='pending_verification', frames=count, first_source_pts=first_source_pts,
                        source_time_base=str(last.time_base),
                        total_presentation_s=float((last.pts+last.duration)*last.time_base),
                        creation_wall_s=time.perf_counter()-started)
        write_json(output/'manifest.json',manifest)
        return verify(output)
    except Exception as exc:
        manifest['status'] = 'failed'
        manifest['failure'] = str(exc)
        write_json(output/'manifest.json',manifest)
        write_json(output/'failure.json',{'validated':False,'error':str(exc)})
        raise
    finally:
        if writer is not None:
            writer.container.close()


def checked_files(output, manifest):
    if manifest.get('schema_version') != 1 or manifest.get('mode') != 'recorded_analysis':
        raise ValidationError('Unsupported schema/mode: only recorded_analysis v1 is implemented.')
    if manifest.get('status') not in ['pending_verification','verified','verification_failed']:
        raise ValidationError('Run is incomplete; generation did not reach a verifiable state.')
    if set(manifest.get('files',{})) != {'original','overlay','csv','decisions'}:
        raise ValidationError('Manifest is missing a required artifact.')
    paths = {}
    for kind,entry in manifest['files'].items():
        name = entry['name']
        if Path(name).name != name or '/' in name or '\\' in name or name in ['.','..']:
            raise ValidationError(f'Artifact path is not a local basename: {kind}')
        path = output/name
        if path.is_symlink() or not path.is_file() or path.stat().st_size != entry['bytes'] or sha256(path) != entry['sha256']:
            raise ValidationError(f'Artifact hash/size mismatch or missing file: {kind} ({name})')
        paths[kind] = path
    if len(set(paths.values())) != 4:
        raise ValidationError('Different artifact roles must name different files.')
    if manifest['software'] != software():
        raise ValidationError('Reproduction software/font fingerprint differs. Use the recorded source/dependency versions.')
    if manifest['profile_sha256'] != hashlib.sha256(canonical(manifest['profile']).encode()).hexdigest():
        raise ValidationError('Profile fingerprint mismatch.')
    if manifest['command_semantics']['kind'] != 'proposed_only' or manifest['command_semantics']['physical_dispatch'] is not False:
        raise ValidationError('Recorded-analysis requests cannot be labeled as physical dispatch.')
    return paths


def verify_contents(output, manifest):
    paths = checked_files(output,manifest)
    started = time.perf_counter()
    counts, samples = Counter(), []
    max_csv_error = Fraction(0)
    count, last = 0, None
    # Regenerate the full encoded overlay from source + causal recomputation,
    # independent of CSV/ledger. Exact decoded pixel comparison avoids OCR or
    # a lossy-image similarity threshold that could hide a changed digit/line.
    with tempfile.TemporaryDirectory(prefix='verify-',dir=output) as temporary:
        expected_path = Path(temporary)/'expected.mp4'
        writer = None
        analyzer = LaneAnalyzer(manifest['profile'].get('video'))
        try:
            with closing(normalized_video(paths['original'])) as source_frames, \
                 paths['csv'].open(newline='',encoding='utf-8') as csvfile, paths['decisions'].open(encoding='utf-8') as log:
                rows = csv.reader(csvfile)
                if next(rows,None) != HEADER:
                    raise ValidationError('CSV header must be exactly time,frame,wheel,speed.')
                for sample,source_pts in source_frames:
                    row = next(rows,None)
                    if row is None:
                        raise ValidationError(f'CSV missing row for frame {sample.index}.')
                    if len(row) != 4 or row[1] != str(sample.index):
                        raise ValidationError(f'CSV frame sequence/columns mismatch at frame {sample.index}; missing, duplicated or reordered row.')
                    try:
                        csv_time = Fraction(row[0])
                    except (ValueError,ZeroDivisionError):
                        raise ValidationError(f'CSV invalid time at frame {sample.index}.')
                    time_error = abs(csv_time-sample.pts*sample.time_base)
                    if row[0] != fixed_time(sample.pts*sample.time_base) or time_error > CSV_TOLERANCE:
                        raise ValidationError(f'CSV time mismatch at frame {sample.index}; tolerance {float(CSV_TOLERANCE)} s.')
                    max_csv_error = max(max_csv_error,time_error)
                    result = analyze(analyzer,sample)
                    if row[2:] != list(command_fields(result)):
                        raise ValidationError(f'CSV command mismatch at frame {sample.index}: expected {command_fields(result)}, got {row[2:]}.')
                    raw = log.readline()
                    try:
                        recorded = json.loads(raw)
                    except (ValueError,TypeError):
                        raise ValidationError(f'Decision ledger missing/malformed at frame {sample.index}.')
                    if canonical(recorded) != canonical(decision_record(sample,source_pts,result,manifest['run_id'])):
                        raise ValidationError(f'Causal decision/source-frame ledger mismatch at frame {sample.index}.')
                    if writer is None:
                        if source_pts != manifest['first_source_pts']:
                            raise ValidationError('First-source-frame origin mismatch.')
                        writer = VideoWriter(expected_path,sample)
                    canvas = overlay(sample.frame.to_ndarray(format='rgb24',threads=1),result,sample.index,sample.seconds)
                    writer.write(av.VideoFrame.from_image(canvas),sample)
                    counts[result.status] += 1
                    if sample.index == 0 or (result.status not in {s['status'] for s in samples}) or any(
                            abs(sample.seconds-t)<.022 for t in [6.75,20.]):
                        samples.append({'frame':sample.index,'time_s':sample.seconds,'status':result.status,
                                        'wheel':row[2],'speed':row[3]})
                    count += 1
                    last = sample
                    if count%200 == 0:
                        print(f'Verify causal decisions: {count} frames',flush=True)
                if next(rows,None) is not None:
                    raise ValidationError('CSV contains extra/duplicated rows after the final source frame.')
                if log.readline():
                    raise ValidationError('Decision ledger has extra rows.')
            if writer is None:
                raise ValidationError('Original video is empty.')
            writer.close()
            writer = None
        finally:
            if writer is not None:
                writer.container.close()
        timing = compare_video(paths['original'],paths['overlay'],expected_path)
    if count != manifest['frames'] or manifest['source_time_base'] != str(last.time_base):
        raise ValidationError('Manifest frame count/source time-base mismatch.')
    if abs(Fraction(str(manifest['total_presentation_s']))-(last.pts+last.duration)*last.time_base) > CSV_TOLERANCE:
        raise ValidationError('Manifest total presentation duration mismatch.')
    result = {'validated':True,'run_id':manifest['run_id'],'mode':'recorded_analysis',
              'frames':count,'csv_rows':count, 'status_counts':dict(counts),
              'max_csv_time_error_s':float(max_csv_error),'csv_tolerance_s':float(CSV_TOLERANCE),
              'timing':timing,'decision_checks':'Every frame causally recomputed; every CSV and full-precision ledger decision matched.',
              'overlay_content_checks':'Every decoded RGB pixel equals independently regenerated overlay under pinned software/font.',
              'examples':samples,'verification_wall_s':time.perf_counter()-started,
              'completed_utc':datetime.now(timezone.utc).isoformat()}
    return result


def compare_video(original,actual,expected):
    with av.open(str(actual)) as container:
        tick = rational(container.streams.video[0].time_base)
    with ExitStack() as stack:
        streams = [stack.enter_context(closing(stream)) for stream in
                   [normalized_video(original),read_video(actual),read_video(expected)]]
        return compare_streams(streams,tick)


def compare_streams(streams,tick):
    max_pts, max_duration, count = Fraction(0), Fraction(0), 0
    last_source, last_actual = None, None
    for source,_ in streams[0]:
        observed, regenerated = next(streams[1],None),next(streams[2],None)
        if observed is None or regenerated is None:
            raise ValidationError(f'Overlay missing frame {source.index}.')
        if (observed.frame.width,observed.frame.height)!=(source.frame.width,source.frame.height):
            raise ValidationError(f'Overlay dimensions mismatch at frame {source.index}.')
        pe = abs(observed.pts*observed.time_base-source.pts*source.time_base)
        de = abs(observed.duration*observed.time_base-source.duration*source.time_base)
        max_pts,max_duration = max(max_pts,pe),max(max_duration,de)
        if max(pe,de) > tick:
            raise ValidationError(f'Overlay presentation timing mismatch at frame {source.index}; tolerance {tick} s.')
        if not np.array_equal(observed.frame.to_ndarray(format='rgb24',threads=1),
                              regenerated.frame.to_ndarray(format='rgb24',threads=1)):
            raise ValidationError(f'Overlay content mismatch at frame {source.index}; displayed decision/source image differs from causal regeneration.')
        last_source,last_actual = source,observed
        count += 1
    if count == 0 or any(next(stream,None) is not None for stream in streams[1:]):
        raise ValidationError('Overlay frame count differs from the original.')
    end_error = abs((last_source.pts+last_source.duration)*last_source.time_base-
                    (last_actual.pts+last_actual.duration)*last_actual.time_base)
    if end_error > tick:
        raise ValidationError('Overlay total presentation endpoint mismatch.')
    return {'frames':count,'max_pts_error_s':float(max_pts),'max_duration_error_s':float(max_duration),
            'total_end_error_s':float(end_error),'output_tick_s':float(tick),
            'last_frame_duration_s':float(last_actual.duration*last_actual.time_base),
            'total_presentation_s':float((last_actual.pts+last_actual.duration)*last_actual.time_base)}


def verify(output):
    output = Path(output).resolve()
    manifest = read_json(output/'manifest.json')
    try:
        result = verify_contents(output,manifest)
    except Exception as exc:
        manifest['status'] = 'verification_failed'
        manifest['failure'] = str(exc)
        write_json(output/'manifest.json',manifest)
        write_json(output/'verification.json',{'validated':False,'error':str(exc)})
        raise
    manifest['status'] = 'verified'
    manifest.pop('failure',None)
    write_json(output/'manifest.json',manifest)
    write_json(output/'verification.json',result)
    return result
