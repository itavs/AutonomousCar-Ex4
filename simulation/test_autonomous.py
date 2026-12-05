"""Exercise the actual drive loop without a player, video files, or wall-clock waits."""

from contextlib import contextmanager, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from .autonomous import run
from .test_controller import corridor


class Clock:
    def __init__(self):
        self.now = 0.

    def perf_counter(self):
        self.now += .01
        return self.now


class DriveLoopChecks(unittest.TestCase):
    def exercise(self, images, *, telemetry=0, initial='fresh', disconnected=False, interval=.1):
        clock, commands, cleanup = Clock(), [], []

        def packet(index):
            return {'image':images[index], 'received':clock.now, 'sequence':index+1,
                    'terminated':False,
                    'evaluation':{'pos':[telemetry,0,telemetry], 'yaw':telemetry,
                                  'cte':telemetry, 'native_laps':telemetry}}

        class Feed:
            def __init__(self):
                self.disconnected = disconnected

            def next(self, previous, timeout):
                clock.now += interval
                return packet(previous) if previous < len(images) else None

        @contextmanager
        def session(*args):
            first = packet(0)
            if initial == 'stale':
                first['received'] = -2.
            if initial == 'terminal':
                first['terminated'] = True
            handler = SimpleNamespace(send_control=lambda *values: commands.append(values))
            env = SimpleNamespace(unwrapped=SimpleNamespace(viewer=SimpleNamespace(handler=handler)))
            try:
                yield env, Feed(), first
            finally:
                cleanup.append(True)

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'run'
            args = SimpleNamespace(output=output, seconds=10., config=None,
                                   player=Path('unused-player'), show=False, blank_after=None)
            # Only the simulator transport, post-run plotting and clock are replaced.
            # The actual run loop, image controller, command sends and logs execute.
            with patch('simulation.autonomous.player_session',session), \
                 patch('simulation.autonomous.time',clock), \
                 patch('simulation.autonomous.evaluate',return_value={}), \
                 patch('simulation.autonomous.report'), redirect_stdout(io.StringIO()):
                run(args)
            summary = json.loads((output/'summary.json').read_text())
            records = [json.loads(line) for line in (output/'decisions.jsonl').read_text().splitlines()]
        self.assertEqual(cleanup,[True])
        return summary, records, commands

    def test_same_images_ignore_different_evaluation_telemetry(self):
        images = [corridor(-50),corridor(0),corridor(50)]
        _, a, commands_a = self.exercise(images,telemetry=0)
        _, b, commands_b = self.exercise(images,telemetry=999)
        self.assertEqual(len(commands_a),3)
        self.assertEqual(commands_a,commands_b)
        self.assertEqual([r['decision'] for r in a],[r['decision'] for r in b])
        self.assertNotEqual(a[0]['evaluation'],b[0]['evaluation'])

    def test_stale_and_terminal_packets_stop_before_sending_commands(self):
        for initial,reason in [('stale','fresh_frame_timeout'),('terminal','simulator_terminated')]:
            with self.subTest(initial=initial):
                summary, records, commands = self.exercise([corridor()],initial=initial)
                self.assertEqual(summary['termination_reason'],reason)
                self.assertEqual(records,[])
                self.assertEqual(commands,[])

    def test_missing_fresh_frame_reports_timeout_or_disconnect(self):
        for disconnected,reason in [(False,'fresh_frame_timeout'),(True,'camera_disconnected')]:
            with self.subTest(disconnected=disconnected):
                summary, records, commands = self.exercise([corridor()],disconnected=disconnected)
                self.assertEqual(summary['termination_reason'],reason)
                self.assertEqual(len(records),1)
                self.assertEqual(len(commands),1)

    def test_persistent_visual_loss_sends_brakes_and_ends(self):
        images = [np.zeros((180,320,3),np.uint8) for _ in range(12)]
        summary, records, commands = self.exercise(images,interval=.3)
        self.assertEqual(summary['termination_reason'],'prolonged_visual_loss')
        self.assertLess(summary['duration_s'],10.)
        self.assertGreater(len(records),1)
        self.assertTrue(all(throttle==0 and brake==1 for steering,throttle,brake in commands))
        self.assertGreaterEqual(records[-1]['elapsed_s']-records[0]['elapsed_s'],.75)


if __name__=='__main__':
    unittest.main(verbosity=2)
