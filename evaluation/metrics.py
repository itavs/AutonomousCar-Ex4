"""Annotation-relative video metrics and post-run simulator metrics, never control inputs."""

import numpy as np


def estimate_at(analysis, y, width=1920, height=1080):
    """Interpolate the displayed polyline only; pixel-center coordinate mapping."""
    centers = analysis['centers']
    if analysis['status'] == 'INVALID' or not centers:
        return None
    points = sorted((float(p[1]), float(p[0])) for p in centers)
    small_y = (y+.5)*180/height-.5
    if small_y < points[0][0] or small_y > points[-1][0]:
        return None
    x = np.interp(small_y, [p[0] for p in points], [p[1] for p in points])
    return float((x+.5)*width/320-.5)


def video_metrics(samples):
    """All denominators explicit. Null references do not create numeric accuracy."""
    result = dict(frames=len(samples), reference_frames=0, estimated_reference_frames=0,
                  reference_points=0, paired_points=0, missing_points=0,
                  null_reference_points=0, ambiguous_points=0, outside_view_points=0,
                  good_points=0, false_invalid_frames=0, adjacent_road_points=0,
                  unsupported_line_points=0, outside_corridor_points=0,
                  boundary_hugging_points=0)
    errors = []
    statuses = {s: 0 for s in ['VALID', 'PARTIAL', 'INVALID']}
    for sample in samples:
        prediction = sample['prediction']
        status = prediction['status']
        statuses[status] += 1
        has_reference = any(p['center_x'] is not None for p in sample['points'])
        result['reference_frames'] += has_reference
        result['estimated_reference_frames'] += has_reference and status != 'INVALID'
        result['false_invalid_frames'] += has_reference and status == 'INVALID'
        for point in sample['points']:
            estimated = estimate_at(prediction, point['y'], sample['width'], sample['height'])
            result['adjacent_road_points'] += estimated is not None and any(
                a <= estimated <= b for a, b in point['adjacent'])
            if point['center_x'] is None:
                result['null_reference_points'] += 1
                reason = point['reason']
                result['ambiguous_points'] += reason == 'ambiguous'
                result['outside_view_points'] += reason == 'outside_view'
                result['unsupported_line_points'] += estimated is not None and reason == 'ambiguous'
                continue
            result['reference_points'] += 1
            if estimated is None:
                result['missing_points'] += 1
                continue
            result['paired_points'] += 1
            error = abs(estimated-point['center_x'])/sample['width']
            errors.append(error)
            result['good_points'] += error <= .05
            result['outside_corridor_points'] += not point['left_x'] <= estimated <= point['right_x']
            half_width = (point['right_x']-point['left_x'])/2
            result['boundary_hugging_points'] += abs(estimated-point['center_x']) >= .6*half_width
    n, paired = result['reference_points'], result['paired_points']
    result.update(status_counts=statuses,
                  frame_coverage=result['estimated_reference_frames']/result['reference_frames'] if result['reference_frames'] else None,
                  point_coverage=paired/n if n else None,
                  paired_mae_widths=sum(errors)/paired if paired else None,
                  missing_penalized_mae_widths=(sum(errors)+result['missing_points'])/n if n else None,
                  good_point_fraction=result['good_points']/n if n else None)
    return result


def video_groups(samples):
    return {'overall': video_metrics(samples),
            'by_video': {v: video_metrics([s for s in samples if s['video'] == v]) for v in 'ABC'},
            'by_status': {v: video_metrics([s for s in samples if s['prediction']['status'] == v])
                          for v in ['VALID', 'PARTIAL', 'INVALID']}}


def circuit_metrics(times, inside, progress, window=60.):
    """Sampled center compliance per circuit; <=window differs from strictly <window."""
    times, inside, progress = np.asarray(times), np.asarray(inside), np.asarray(progress)
    select = times <= window
    times, inside, progress = times[select], inside[select], progress[select]
    if not len(times):
        raise ValueError('No simulator observations in the benchmark window.')
    outside = ~inside
    events = int((outside & np.r_[True, ~outside[:-1]]).sum())
    laps, previous = [], 0
    for lap in range(1, int(max(progress))+1):
        index = int(np.flatnonzero(progress >= lap)[0])
        elapsed = float(times[index])
        start = float(times[previous]) if lap > 1 else 0.
        laps.append({'lap': lap, 'completed_s': elapsed, 'lap_time_s': elapsed-start,
                     'sampled_center_inside': bool(inside[previous:index+1].all())})
        previous = index
    return {'laps_in_60s': len(laps), 'center_compliant_laps_in_60s': sum(l['sampled_center_inside'] for l in laps),
            'laps': laps, 'strict_first_lap_under_60s': bool(laps and laps[0]['completed_s'] < window),
            'strict_first_lap_center_compliant': bool(laps and laps[0]['completed_s'] < window and laps[0]['sampled_center_inside']),
            'exit_events': events, 'outside_samples': int(outside.sum()),
            'window_samples': len(times), 'last_sample_s': float(times[-1]),
            'max_sample_interval_s': float(max(np.diff(times))) if len(times)>1 else None}
