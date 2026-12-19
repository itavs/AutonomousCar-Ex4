"""Offline evidence checks. No camera, network or owner files."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from physical_camera.recording import CameraRecording
from vehicle_control.straight_vision import SyntheticStraight
from .straight_review import commands, measurement, review, summarize


def ground_log():
    log = [dict(mode='TIMED / UDP'), dict(profile='E.3')]
    for i, byte in enumerate([131, 131, 131, 138, 143, 146, 146, 146] + [138]*112 + [128]*3):
        t = min(i*.05, 5.98)
        packet = f'ca47d500080000006680{byte:02x}800000{byte:02x}99'
        log.append(dict(tx_s=t, since_pulse_ms=t*1000, packet_hex=packet,
                        transmitted=True, handoff='accepted', armed=byte != 128))
    return log


class StraightReviewTests(unittest.TestCase):
    def test_replay_all_frames_but_only_clip_active_window(self):
        with TemporaryDirectory() as root, patch('socket.socket', side_effect=AssertionError):
            directory = Path(root)/'source'
            recorder = CameraRecording(directory)
            image = SyntheticStraight(None).image
            for i in range(88):
                t = (i-26)/10
                recorder.add(dict(sequence=i+1, received=t, attempt=1,
                                  image=image if i < 87 else image*0))
                recorder.events[-1]['received_s'] = t
            recorder.finish(dict(received=88), 6.2, mode='timed_ground')
            (directory/'timed-test.jsonl').write_text('\n'.join(map(json.dumps, ground_log())))
            with patch('evaluation.straight_review.ROOT', Path(root)/'out'):
                path, stats = review(directory)
            timeline = json.loads((path.parent/'timeline.json').read_text())
            self.assertEqual(len(timeline), 88)
            self.assertEqual(stats['shadow']['active']['center'], 60)
            self.assertEqual(timeline[26]['throttle_byte'], 131)
            self.assertEqual(timeline[29]['throttle_byte'], 146)
            self.assertIsNone(timeline[-1]['correction_pct'])
            self.assertEqual(timeline[-1]['phase'], 'after')
            self.assertTrue(path.exists())

    def test_ground_window_ends_at_first_neutral(self):
        times = commands(ground_log())
        self.assertEqual(len(times), 121)
        self.assertEqual((times[0], times[-1]), (0, 5.98))

    def test_rejects_partial_mock_failed_and_corrupt_commands(self):
        with self.assertRaises(ValueError):
            commands(ground_log()[:-1])
        for change in [dict(transmitted=False), dict(handoff='failed'),
                       dict(packet_hex='00'), dict(tx_s=-1), dict(armed=False)]:
            log = ground_log()
            log[5].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                commands(log)

    def test_valid_trace_and_geometric_midpoint_are_distinct(self):
        trace = SimpleNamespace(status='VALID', wheel=46., centers=[(138,145,False)],
                                boundaries=[(70,246,145,False,False)], direction='S',
                                confidence=(True, True, False, False), conflict=False)
        row = measurement(trace)
        self.assertEqual((row['trace_x'], row['midpoint_x']), (138,158))
        self.assertFalse(row['confident'])
        trace.boundaries = [(None,246,145,True,False)]
        partial = measurement(trace)
        self.assertIsNone(partial['midpoint_x'])
        missing = measurement(SimpleNamespace(status='INVALID', wheel=None))
        self.assertIsNone(missing['proposed_wheel_pct'])
        stats = summarize([dict(row, elapsed_s=.05), dict(partial, elapsed_s=2.),
                           dict(missing, elapsed_s=5.9)], 5.98)
        self.assertEqual((stats['frames'], stats['paired']), (3, 1))
        self.assertEqual(stats['median_trace_minus_midpoint'], -20)
        self.assertIsNone(stats['last_half_second']['trace_x'])
        self.assertEqual(stats['directions']['unknown'], 1)
