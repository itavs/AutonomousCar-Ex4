"""E.4. Replay one complete E.3 ground run. No vehicle connection or commands."""

import argparse
from bisect import bisect_right
from collections import Counter, deque
from dataclasses import asdict, replace
import json
from pathlib import Path
from statistics import median, pstdev
from uuid import uuid4

import av
import cv2

from physical_camera.continuation import ContinuationAnalyzer
from physical_camera.calibrate import describe, draw_geometry
from physical_camera.shadow import COUNT, NEAR, PROFILE, Shadow, measure, stable_reference
from vehicle_control.protocol import IPHONE_THROTTLE
from video_overlay.io import VideoWriter, read_video, stamp, verify


# Historical E.3 verification vector only. Never passed to a transport.
SLOW_THROTTLE = IPHONE_THROTTLE[:-1] + (138,) * 112 + (128,)
ROOT = Path('runs/straight-review')


def commands(log):
    if log[0]['mode'] != 'TIMED / UDP' or log[1]['profile'] != 'E.3':
        raise ValueError('Expected an E.3 ground log.')
    events = [e for e in log if e.get('since_pulse_ms') is not None]
    expected = SLOW_THROTTLE + (128, 128)
    if len(events) != len(expected):
        raise ValueError('Incomplete trial. Review the stop reason in the original log.')
    for i, (event, drive) in enumerate(zip(events, expected)):
        packet = bytes.fromhex('ca47d500080000006680') + bytes((drive, 128, 0, 0, drive, 153))
        if (not event['transmitted'] or event['handoff'] != 'accepted'
                or bytes.fromhex(event['packet_hex']) != packet or event['armed'] != (drive > 128)
                or (i and event['tx_s'] < events[i-1]['tx_s'])):
            raise ValueError(f'Unexpected local handoff at sequence index {i}.')
    return [e['tx_s'] for e in events[:-2]]  # First active through first neutral.


def measurement(result):
    center = midpoint = wheel = direction = left_x = right_x = None
    confident = False
    if result.wheel is not None:
        center = next((float(x) for x, y, _ in result.centers if y == NEAR), None)
        for left, right, y, miss_left, miss_right in result.boundaries:
            if y == NEAR and not miss_left and not miss_right:
                left_x, right_x = float(left), float(right)
                midpoint = float((left + right) / 2)
        wheel = float(result.wheel)
        direction = result.direction
        confident = bool(result.confidence[-1] and not result.conflict)
    return dict(state=result.status, trace_x=center, midpoint_x=midpoint,
                left_x=left_x, right_x=right_x, dash_trace=bool(getattr(result, 'marks', ())),
                proposed_wheel_pct=wheel, direction=direction, confident=confident)


def annotated(rgb, result, row, road, reference, proposal):
    view = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    draw_geometry(view, result, reference, road)
    wheel = row['proposed_wheel_pct']
    wheel_label = 'N/A' if wheel is None else f'{wheel:.1f}%'
    certainty = 'high' if row['confident'] else 'low'
    lines = [
        f"E.4   OFFLINE ONLY    +{row['elapsed_s']:.3f} s    |    Logged steer 128    Throttle {row['throttle_byte']}",
        f"Kappa   {row['state']}    Wheel {wheel_label} (50% straight)    Confidence {certainty}",
        describe(proposal),
        'Magenta: pre-drive reference    Green: edge midpoint    Yellow: dash trace',
    ]
    cv2.rectangle(view, (0, 0), (view.shape[1], 160), (27, 23, 18), -1)
    for i, line in enumerate(lines):
        cv2.putText(view, line, (20, 34 + 37*i), cv2.FONT_HERSHEY_SIMPLEX, .77,
                    (232, 240, 245) if i != 1 else (60, 215, 255), 2, cv2.LINE_AA)
    return av.VideoFrame.from_ndarray(view, format='bgr24')


def summarize(rows, duration):
    def positions(group):
        paired = [r for r in group if r['trace_x'] is not None and r['midpoint_x'] is not None]
        keys = ('trace_x', 'midpoint_x', 'left_x', 'right_x')
        return dict(paired=len(paired), **{key: round(median(r[key] for r in paired), 2)
                                         if paired else None for key in keys})

    offsets = [r['trace_x']-r['midpoint_x'] for r in rows
               if r['trace_x'] is not None and r['midpoint_x'] is not None]
    arrival = [0.] + [r['elapsed_s'] for r in rows] + [duration]
    return dict(command_seconds=duration, frames=len(rows), states=Counter(r['state'] for r in rows),
                max_gap_s=max(b-a for a, b in zip(arrival, arrival[1:])),
                directions=Counter(r['direction'] or 'unknown' for r in rows),
                paired=len(offsets), dash_frames=sum(r['dash_trace'] for r in rows),
                median_trace_minus_midpoint=median(offsets) if offsets else None,
                confident=sum(r['confident'] for r in rows),
                first_half_second=positions(r for r in rows if r['elapsed_s'] < .5),
                last_half_second=positions(r for r in rows if r['elapsed_s'] >= duration-.5))


def phase_stats(rows):
    values = [r['correction_pct'] for r in rows if r['correction_pct'] is not None]
    signs = [1 if v > 0 else -1 for v in values if v]
    return dict(frames=len(rows), available=len(values), left=signs.count(-1),
                center=values.count(0.), right=signs.count(1),
                reversals=sum(a != b for a, b in zip(signs, signs[1:])),
                first_nonzero_s=next((r['elapsed_s'] for r in rows if r['correction_pct']), None),
                **{k: f(values) if values else None for k, f in
                   [('min_pct', min), ('max_pct', max), ('median_pct', median), ('sd_pct', pstdev)]})


def review(source):
    meta = json.loads((source/'capture.json').read_text())
    if meta['mode'] != 'timed_ground':
        raise ValueError('Select an E.3 ground recording.')
    logs = list(source.glob('timed-*.jsonl'))
    if len(logs) != 1:
        raise ValueError('Expected exactly one timed trial log.')
    log = logs[0]
    times = commands([json.loads(line) for line in log.read_text().splitlines()])
    start, end = times[0], times[-1]
    frames = meta['frames']
    origin = frames[0]['received_s']
    if origin > start or frames[-1]['received_s'] < end:
        raise ValueError('Recording does not span the command window.')
    folder = ROOT / uuid4().hex
    folder.mkdir(parents=True)
    partial = folder/'review.partial.mp4'
    expected, rows, timeline = [], [], []
    baseline = deque(maxlen=COUNT)
    reference = None
    shadow = Shadow()
    writer = previous = None
    try:
        for sample, frame in zip(read_video(source/'camera.mp4'), frames, strict=True):
            t = frame['received_s']
            if (abs(sample.seconds - frame['pts_us']/1e6) > 1e-6
                    or abs(sample.seconds - (t-origin)) > 1e-6):
                raise ValueError(f'Frame clock mismatch at {sample.index}.')
            if (previous is None or frame['attempt'] != previous['attempt']
                    or t-previous['received_s'] > PROFILE.max_age):
                analyzer = ContinuationAnalyzer(kappa=True)
                baseline.clear()
            previous = frame
            rgb = sample.frame.to_ndarray(format='rgb24', threads=1)
            x, y, w, h = PROFILE.region(rgb)
            image = cv2.resize(rgb[y:y+h, x:x+w], (320, 180), interpolation=cv2.INTER_AREA)
            result = analyzer.update(image, t)
            road = measure(result)
            if t < start and reference is None:
                if road is None:
                    baseline.clear()
                else:
                    baseline.append(road)
                    reference = stable_reference(baseline)
            proposal = shadow.update(road, reference, t, frame['attempt'])
            phase = 'before' if t < start else 'active' if t < end else 'after'
            row = dict(**frame, frame=sample.index, elapsed_s=t-start, phase=phase,
                       road=asdict(road) if road else None, **measurement(result),
                       horizon_x=road.horizon_x if road else None,
                       lateral_px=proposal.lateral_px if proposal else None,
                       heading_px=proposal.heading_px if proposal else None,
                       correction_pct=proposal.correction_pct if proposal else None)
            timeline.append(row)
            if phase != 'active':
                continue
            slot = bisect_right(times, t)-1
            row.update(tx_s=times[slot], steering_byte=128, throttle_byte=SLOW_THROTTLE[slot])
            rows.append(row)
            if writer is None:
                first_pts = sample.pts
                writer = VideoWriter(partial, sample)
            duration = min(sample.duration, max(1, round((end-t)/sample.time_base)))
            clip = replace(sample, pts=sample.pts-first_pts, duration=duration)
            writer.write(annotated(rgb, result, row, road, reference, proposal), clip)
            expected.append(stamp(clip))
    finally:
        if writer is not None:
            writer.close()
    if not rows:
        raise ValueError('No video frames during propulsion.')
    summary = summarize(rows, end-start)
    summary['provisional_reference'] = asdict(reference) if reference else None
    summary['shadow'] = {phase: phase_stats([r for r in timeline if r['phase'] == phase])
                         for phase in ('before', 'active', 'after')}
    (folder/'timeline.json').write_text(json.dumps(timeline, indent=2), encoding='utf-8')
    report = dict(summary=summary, timing=verify(partial, expected), frames=rows)
    (folder/'review.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    partial.rename(folder/'review.mp4')
    return folder/'review.mp4', summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='Private E.3 ground run folder')
    args = parser.parse_args()
    path, stats = review(args.source)
    print(json.dumps(stats, indent=2))
    print(path)
