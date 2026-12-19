"""Synthetic USB mirror, no vehicle or iPhone connection."""

import asyncio
from contextlib import redirect_stdout
from importlib.util import find_spec
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from . import CAR, RUNS
from .__main__ import write_capture
from .pc import Packet
from .propulsion import finish, is_neutral_frame, summarize
from .test_capture import frame


def command(value, steering=128):
    data = bytearray.fromhex('ca47d500080000006680808000008099')
    data[9], data[10], data[14] = steering, value, steering ^ value ^ 128
    return bytes(data)


def sequence(*values):
    return [Packet(i*50000, ('172.16.11.2', 23458), command(v)) for i, v in enumerate(values)]


def wire(value):
    pkt = bytearray(frame(command(value)))
    pkt[34:38] = (23458).to_bytes(2, 'big') * 2
    return bytes(pkt)


class PropulsionTests(unittest.TestCase):
    def test_constant_trials_and_pc_comparison(self):
        packets = sequence(128, 131, 131, 128, 128, 141, 141, 141, 128, 128)
        result = summarize(packets, 2, 'forward')
        self.assertEqual(result['first_tested_forward_rotation_byte'], 141)
        self.assertEqual(result['timing']['hz'], 20)
        first, last = result['bursts']
        self.assertEqual(first['exact_pc_packets'], 2)
        self.assertEqual(last['exact_pc_packets'], 0)
        self.assertEqual(last['to_neutral_ms'], 150)
        self.assertEqual(last['timing']['hz'], 20)
        self.assertEqual(last['neutral_packets_after'], 2)
        for count, outcome in [(None, None), (1, 'forward'), (2, 'none'), (2, 'reverse'), (2, 'unclear')]:
            self.assertIsNone(summarize(packets, count, outcome)['first_tested_forward_rotation_byte'])

    def test_no_inferred_threshold_for_ramps_faults_or_missing_neutral(self):
        corrupt = sequence(128, 134, 128)
        corrupt[1] = Packet(50000, corrupt[0].source, command(134)[:-1]+bytes(1))
        steering = sequence(128, 134, 128)
        steering[1] = Packet(50000, steering[0].source, command(134, 137))
        for packets in (corrupt, steering, sequence(128,129,130,128), sequence(128,128),
                        sequence(128,129,127,128), sequence(128,130), sequence(130,128)):
            info = summarize(packets, 1, 'forward')
            self.assertIsNone(info['first_tested_forward_rotation_byte'])
            self.assertTrue(info['issues'])
        self.assertIsNone(summarize(sequence(128,130))['bursts'][0]['to_neutral_ms'])

    def test_byte_sign_does_not_assign_wheel_direction(self):
        packets = sequence(128, 115, 128)
        info = summarize(packets, 1, 'forward')
        self.assertEqual(info['bursts'][0]['relative_to_128'], 'below')
        self.assertEqual(info['first_tested_forward_rotation_byte'], 115)
        self.assertIsNone(summarize(packets)['first_tested_forward_rotation_byte'])
        self.assertTrue(is_neutral_frame(wire(128)))
        self.assertFalse(is_neutral_frame(wire(130)))
        self.assertFalse(is_neutral_frame(frame(command(128))))

    @unittest.skipUnless(find_spec('pcapng'), 'Use the iPhone environment for PCAPNG')
    def test_capture_through_tshark_and_manual_observation(self):
        async def stream():
            frames = [frame(b'inbound-private', CAR, '172.16.11.2'), frame(b'other', dst='192.0.2.3'),
                      wire(128), wire(132), wire(132), wire(128)]
            for i, data in enumerate(frames):
                yield SimpleNamespace(seconds=1234567890, microseconds=i*50000, data=data)
            await asyncio.sleep(2)

        RUNS.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=RUNS) as tmp, redirect_stdout(StringIO()) as out:
            path = Path(tmp)/'propulsion.pcapng'
            with path.open('xb') as f:
                self.assertEqual(asyncio.run(write_capture(f, stream(), 1, propulsion=True)), 4)
            self.assertNotIn(b'inbound-private', path.read_bytes())
            self.assertIn('NEUTRAL SEEN', out.getvalue())
            with patch('builtins.input', return_value='1 forward'):
                finish(path)
            result = json.loads(path.with_suffix('.observed.json').read_text())
            self.assertEqual(result['first_tested_forward_rotation_byte'], 132)
            self.assertEqual(result['bursts'][0]['to_neutral_ms'], 100)
            self.assertTrue(path.with_suffix('.timeline.csv').is_file())
