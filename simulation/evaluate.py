"""Post-run observation of the painted oval; never imported by the controller."""

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import ImageDraw

from .track import make_texture, road_geometry
from .tracks import DEFAULT_TRACK, INFIELD_LAYOUT_VERSION, LEGACY_INFIELD_GEOMETRY, PROJECT_TRACKS


def center_observations(records, track='waveshare'):
    """Map logged vehicle centers to the pinned player's mat, not its native CTE."""
    # Inspected v25.10.06 Waveshare assets: Unity Plane spans 10 x 10,
    # local scale (.3, 1, .2), parent scale 11, zero ground translation.
    # Plane UV: +x -> u=0, +z -> v=0; PIL uses top-left origin.
    # Official TcpCarHandler emits transform.position / 8. Confirmed against
    # donkey_start at world z=-7.7 and stopped telemetry z approximately -.9625.
    pos = np.array([row['evaluation']['pos'] for row in records])
    uv = np.column_stack((512-pos[:, 0]*8/33*1024, 512+pos[:, 2]*8/22*1024))
    curve, width = road_geometry(track)
    # Bounded chunks keep long local recordings from allocating a giant matrix.
    distances = np.concatenate([
        np.linalg.norm(chunk[:, None, :]-curve[None, :, :], axis=2).min(axis=1)
        for chunk in np.array_split(uv, max(1, len(uv)//200))])
    inside = distances <= width/2
    phase = np.unwrap(np.arctan2(uv[:, 1]-523, uv[:, 0]-512))
    progress = -(phase-phase[0])/(2*np.pi)
    return uv, distances, inside, progress


def evaluate(records, output, track='waveshare'):
    """Map logged vehicle centers to the pinned player's mat, not its native CTE."""
    if not records:
        return {}
    uv, distances, inside, progress = center_observations(records, track)
    completions = []
    previous = 0
    for lap in range(1, int(max(progress))+1):
        index = int(np.flatnonzero(progress >= lap)[0])
        completions.append({'circuit': lap, 'elapsed_s': records[index]['elapsed_s'],
                            'frame': index, 'all_centers_inside_so_far': bool(inside[:index+1].all()),
                            'sampled_center_inside': bool(inside[previous:index+1].all())})
        previous = index
    result = {
        'method': 'Post-run geometric observation, never used to compute commands',
        'scope': 'Vehicle transform center only, not wheels or full vehicle footprint; not the official benchmark',
        'observed_frames': len(records), 'centers_outside_asphalt': int((~inside).sum()),
        'max_center_distance_texture_px': float(max(distances)),
        'asphalt_half_width_texture_px': road_geometry(track)[1]/2,
        'winding_circuits': float(progress[-1]), 'completed_center_circuits': completions,
    }
    canvas = make_texture(track)
    draw = ImageDraw.Draw(canvas)
    draw.line([tuple(p) for p in uv], fill=(0, 180, 255), width=3)
    for point, ok in zip(uv, inside):
        if not ok:
            x, y = point
            draw.ellipse((x-3, y-3, x+3, y+3), fill='red')
    x, y = uv[0]
    draw.ellipse((x-7, y-7, x+7, y+7), fill='yellow')
    canvas.save(output/'trajectory.png')
    (output/'evaluation.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    return result


def recorded_geometry(summary):
    track = summary.get('track', DEFAULT_TRACK)
    if track not in PROJECT_TRACKS:
        raise ValueError('Painted-road geometry is available for project tracks only.')
    if track == 'infield-bend':
        version = summary.get('simulation_configuration', {}).get('project_layout_version', 1)
        if version == 1:
            return LEGACY_INFIELD_GEOMETRY
        if version != INFIELD_LAYOUT_VERSION:
            raise ValueError(f'Unknown Infield Bend layout version: {version}')
    return track


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rows = [json.loads(line) for line in (args.output/'decisions.jsonl').read_text().splitlines()]
    summary_file = args.output/'summary.json'
    summary = json.loads(summary_file.read_text(encoding='utf-8')) if summary_file.is_file() else {}
    try:
        track = recorded_geometry(summary)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(evaluate(rows, args.output, track), indent=2))
