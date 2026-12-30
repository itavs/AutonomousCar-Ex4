"""Compare both controllers on private captures and a memory-only loop."""
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import cv2
import numpy as np

from physical_camera.continuation import ContinuationAnalyzer
from physical_camera.observation import Observation
from simulation import board_loop
from .keeping import validated_axis
from .racing import AppRaceLink, RaceVision


def manual(log):
    frames = json.loads((log.parent/'capture.json').read_text())['frames']
    records = [json.loads(line) for line in log.read_text().splitlines() if line.strip()]
    packets = [r for r in records if r.get('transmitted') and r.get('packet_hex')]
    start = next(r['tx_s'] for r in packets if r.get('keys'))
    actions = defaultdict(list)
    for r in packets:
        keys = r.get('keys') or ''
        if r.get('reason') == 'manual' and 'w' in keys and r.get('frame_sequence'):
            actions[r['frame_sequence']].append((r['tx_s'], int('d' in keys)-int('a' in keys)))
    for frame in frames:
        t = frame['received_s']
        if start-1 <= t <= packets[-1]['tx_s']:
            grid = cv2.cvtColor(cv2.imread(str(log.parent/frame['grid'])), cv2.COLOR_BGR2RGB)
            yield frame['sequence'], t, grid, grid, actions[frame['sequence']]


def phone():
    root = Path('runs/iphone-reconstruction-1223')
    images = np.load(root/'ref.npy', mmap_mode='r')
    times = np.load(root/'t.npy')
    actions = defaultdict(list)
    with (root/'controls.csv').open() as source:
        for row in csv.DictReader(source):
            t = float(row['capture_s'])
            if 27 <= t <= 37:
                actions[np.searchsorted(times, t, side='right')-1].append(
                    (t, -1 if row['wheel']=='0' else None))
    for i, t in enumerate(times):
        if 26 <= t <= 37:
            image = cv2.cvtColor(images[i], cv2.COLOR_GRAY2RGB)
            grid = cv2.resize(image[81:], (320,180), interpolation=cv2.INTER_AREA)
            yield i+1, float(t), image, grid, actions[i]


def replay(source, axis, anchor, directory):
    now = 0.
    feed = Mock()
    feed.status.return_value = dict(phase='live', attempts=1)
    vision = RaceVision(feed, directory, axis, clock=lambda: now)
    link = AppRaceLink(vision, physical=False, seconds=12, align=True, edge_align=True,
                       board_core=False, anchor=anchor, clock=lambda: now)
    vision.ground = vision.driving = True
    detector = ContinuationAnalyzer(kappa=True)
    score = Counter()
    slot = 20  # Start post-launch, then advance on each steering decision.
    for seq, t, image, grid, actions in source:
        now = t
        a = detector.update(grid, t)
        vision.publish(Observation(seq,1,t,image,a if a.wheel is not None else None,
                                   0.,a.status,grid=grid))
        frame, epoch, _ = vision.latest
        vision.saved = vision.displayed = (epoch,t)
        for now, expected in actions:
            ok, e = vision()
            turn = None
            if ok:
                link.evidence = e
                link.active_packets = slot
                try:
                    requested = link.correction()
                    link._check_steering(requested)
                    turn = requested
                except (ValueError, PermissionError):
                    pass
            if turn is None:
                link.edge_start = link.recovery_start = link.handoff_deadline = None
                link.setup_frame = link.setup_slot = None
                link.pd = type(link.pd)(axis)
                link.history.clear()
                slot = 20
                if anchor:
                    vision.anchor.handoff = (now,0.,128)
            else:
                link.history.append(turn)
                link.pd.accepted(now,turn)
                if anchor:
                    vision.anchor.handoff = (now,turn,link.sequence[slot])
                slot += 1
                if slot >= len(link.sequence)-1:
                    raise RuntimeError('Continuous sample window exceeds the trial duration.')
            if expected is None:
                continue
            score['samples'] += 1
            if anchor:
                z = frame.anchor_result
                score[z.state] += 1
                if expected and (z.wheel-50)*expected > 0:
                    score['raw_turn'] += 1
            if turn is not None:
                score['available'] += 1
                score['match'] += int(np.sign(turn)==expected)
                score['turn'] += int(turn*expected>0)
                score['opposite'] += int(turn*expected<0)
                score['extra'] += int(turn!=0 and not expected)
                score[f'drive_{link.sequence[link.active_packets]}'] += 1
    return score


def simulate(anchor, radius, direction):
    def profile(vision, **options):
        if options['physical']:
            raise RuntimeError('Offline only')
        link = AppRaceLink(vision, board_core=False, align=True, edge_align=True,
                           anchor=anchor, **options)
        vision.ground = True
        return link

    with patch.object(board_loop, 'AppRaceLink', profile):
        result = board_loop.run(radius=radius, lock=14, app_range=True, short=True,
                                direction=direction)
        print(radius,direction,result['stop'],result['elapsed_s'],
              result['first_curve_exit_s'],result['passed'],flush=True)


def main():
    cv2.setNumThreads(1)
    axis = validated_axis(next(Path('runs/calibration').glob('axis-b642*')))
    logs = list(Path('runs/races').glob('2026-12-26*/race-*.jsonl'))
    with patch('socket.socket', side_effect=AssertionError('Offline only')), TemporaryDirectory() as tmp:
        for anchor in (False, True):
            print('anchor' if anchor else 'legacy', flush=True)
            folder = Path(tmp)/str(anchor)
            print('phone',dict(replay(phone(),axis,anchor,folder/'phone')),flush=True)
            total = Counter()
            for label in ('17-58-12','17-57-41','17-45-07','17-43-54','17-43-10','17-42-38'):
                log = next(p for p in logs if label in p.name)
                result = replay(manual(log),axis,anchor,folder/label)
                print(label,dict(result),flush=True)
                total.update(result)
            print('manual',dict(total),flush=True)
            for radius in (.65,1.2):
                for direction in (-1,1):
                    simulate(anchor,radius,direction)


if __name__ == '__main__':
    main()
