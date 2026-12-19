"""Compare Stage B handoffs with the pinned naomital vectors. No network or GUI."""

from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from .control import SafetyController
from .diagnose import VECTORS, compare, describe, main, read_trial
from .model import VehicleCommand
from .protocol import encode
from .steering_test import SteeringDashboard
from .transport import ReferenceTransport


class ComparisonTests(unittest.TestCase):
    def test_all_nine_steering_octets_match_zero_drive_reference(self):
        for turn in range(124, 133):
            packet = encode(VehicleCommand((turn - 128) / 64, 0), steering_only=True)
            # At neutral drive the two 0x80 terms cancel in the reference XOR.
            expected = bytes.fromhex(f'ca47d5000000000066{turn:02x}80800000{turn:02x}99')
            self.assertEqual(packet, expected)

    def test_compare_detects_direction_and_corruption_even_with_valid_xor(self):
        with self.assertRaisesRegex(ValueError, r'\[9\].*\[14\]'):
            compare('left', VECTORS['right'])
        for index in (0, 10, 14, 15):
            packet = bytearray(VECTORS['center'])
            packet[index] ^= 1
            with self.assertRaisesRegex(ValueError, rf'\[{index}\]'):
                compare('center', bytes(packet))
        with self.assertRaisesRegex(ValueError, '16 bytes'):
            compare('center', b'')

    @patch('socket.socket', side_effect=AssertionError('network forbidden'))
    def test_held_input_matches_first_reference_packet_but_does_not_refresh(self, socket):
        # Reference fixture: 11 frames at 40 ms, one key event at 40 ms.
        # The immediate send is followed by heartbeats at 80, 160, 240, 320 and 400.
        for key, direction in [('a', 'left'), ('d', 'right')]:
            now = 0
            link = ReferenceTransport(clock=lambda: now)
            link.open()
            self.addCleanup(link.close)
            controller = SafetyController(link, clock=lambda: now, trial_seconds=15)
            ui = Mock(control=controller, pulse_key=None, center_at=None)
            with patch.object(link._socket, 'sendto', wraps=link._socket.sendto) as sink:
                controller.arm(focused=True, keys=set())
                for ms in range(40, 401, 40):
                    now = ms / 1000
                    SteeringDashboard.steer(ui, {key}, now)
                packets = [call.args[0] for call in sink.call_args_list]
                self.assertTrue(all(call.args[1] == ('172.16.11.1', 23458)
                                    for call in sink.call_args_list))
                reference = [VECTORS['center']] + [VECTORS[direction]] * 6
                self.assertEqual(packets[:2], reference[:2])
                self.assertEqual(packets[2:], [VECTORS['center']] * 6)
                self.assertNotEqual(packets[2], reference[2])
                controller.shutdown()
        socket.assert_not_called()


class TrialTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / 'test.jsonl'
        self.header = [{'mode': 'UDP / STEERING'}, {'max_throttle': 0}]

    def decision(self, time, steering=0, **overrides):
        return dict(dict(time_s=time, armed=True, handoff='accepted', transmitted=True,
                         failed_demand=None, reason='manual',
                         validated=dict(steering=steering, throttle=0)), **overrides)

    def write(self, *rows):
        self.path.write_text(''.join(json.dumps(r) + '\n' for r in self.header + list(rows)),
                             encoding='utf-8')

    @patch('socket.socket', side_effect=AssertionError('network forbidden'))
    def test_cli_ignores_idle_and_groups_refreshes_until_neutral(self, socket):
        self.write(self.decision(0, transmitted=False, handoff='idle', armed=False),
                   self.decision(10, reason='armed'), self.decision(10.05, -.0625),
                   self.decision(10.10, -.0625), self.decision(10.20),
                   self.decision(10.25, .0625), self.decision(10.30, armed=False, reason='trial ended'))
        out = StringIO()
        with redirect_stdout(out):
            main(['--log', str(self.path)])
            main(['--compare', 'right', VECTORS['right'].hex(' ')])
        for expected in ('6 local accepts', '16 bytes match', '16.67 Hz', 'center=3',
                         '+0.050 s left x2 to neutral: 150.0 ms', 'right x1 to neutral: 50.0 ms'):
            self.assertIn(expected, out.getvalue())
        socket.assert_not_called()

    def test_incomplete_pulse_has_no_invented_duration(self):
        self.write(self.decision(5, .0625))
        output = describe(read_trial(self.path))
        self.assertIn('Partial trial', output[1])
        self.assertIn('unknown', output[-1])

    def test_bad_time_unsafe_demand_or_fallback_cannot_pass_as_accepted(self):
        for row in [self.decision(1), self.decision(3, .0625, armed=False),
                    self.decision(3, validated=dict(steering=0, throttle=.01)),
                    self.decision(3, handoff='failed, neutral accepted'),
                    self.decision(3, transmitted=False)]:
            self.write(self.decision(2), row)
            with self.assertRaises(ValueError):
                read_trial(self.path)
