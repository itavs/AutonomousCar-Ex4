"""Stage A. Independent expected bytes and injected socket failures only."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from .control import ControlLogger, SafetyController
from .model import NEUTRAL, VehicleCommand, VehicleConfig
from .protocol import STEERING_STEP, encode, validate
from .transport import LinkConfig, ReferenceTransport


IDLE = bytes.fromhex('ca47d500000000006680808000008099')


class WireTests(unittest.TestCase):
    def test_reference_examples(self):
        # Independent expected hex for the keyboard values in the cited reference.
        examples = [
            (0, 0, IDLE.hex()),
            (-1, 0, 'ca47d500000000006640808000004099'),
            (1, 0, 'ca47d5000000000066c080800000c099'),
            (0, 1, 'ca47d5000000000066808a8000008a99'),
            (0, -1, 'ca47d500000000006680768000007699'),
            (-.0625, 1, 'ca47d50000000000667c8a8000007699'),
            (.0625, -1, 'ca47d500000000006684768000007299'),
        ]
        for steer, throttle, expected in examples:
            with self.subTest(steer=steer, throttle=throttle):
                packet = encode(VehicleCommand(steer, throttle), steering_only=False)
                self.assertEqual(packet.hex(), expected)
                validate(packet, steering_only=False)

    def test_entire_manual_envelope(self):
        for turn in range(-64, 65):
            for drive in range(-10, 11):
                packet = encode(VehicleCommand(turn / 64, drive / 10), steering_only=False)
                self.assertEqual(packet[9:11], bytes((128 + turn, 128 + drive)))
                self.assertEqual(packet[9] ^ packet[10] ^ packet[11] ^ packet[14], 0)
                validate(packet, steering_only=False)

    def test_all_single_bit_changes_and_wrong_size(self):
        for index in range(128):
            data = bytearray(IDLE)
            data[index // 8] ^= 1 << (index % 8)
            with self.assertRaises(ValueError):
                validate(bytes(data), steering_only=False)
        for data in (IDLE[:-1], IDLE + b'x', None):
            with self.assertRaises(ValueError):
                validate(data, steering_only=True)

    def test_steering_profile_enforced_before_and_after_encoding(self):
        for command in (VehicleCommand(.063, 0), VehicleCommand(0, -.001), VehicleCommand(0, 1), None):
            with self.assertRaises(ValueError):
                encode(command, steering_only=True)
        for command in (VehicleCommand(1, 0), VehicleCommand(0, -1)):
            packet = encode(command, steering_only=False)
            with self.assertRaises(ValueError):
                validate(packet, steering_only=True)

    def test_configuration_rejects_bad_endpoints_and_physical_propulsion(self):
        for options in (dict(host='example.org'), dict(host='8.8.8.8'), dict(port=True),
                        dict(port=0), dict(port=65536), dict(physical=1),
                        dict(physical=True, steering_only=False)):
            with self.assertRaises(ValueError):
                LinkConfig(**options)


class MemoryTests(unittest.TestCase):
    def test_dry_run_has_no_socket_even_with_throttle(self):
        with patch('socket.socket', side_effect=AssertionError('unexpected socket')) as factory:
            link = ReferenceTransport(LinkConfig(steering_only=False))
            link.open()
            control = SafetyController(link)
            self.assertIsNone(link.last_packet)
            control.arm(focused=True, keys=set())
            self.assertFalse(control.manual({'a'}, focused=True).transmitted)
            self.assertLess(link.last_packet[9], 128)
            control.shutdown()
            self.assertEqual(link.last_packet, IDLE)
            factory.assert_not_called()

    def test_manual_release_overrides_smoothing_in_both_directions(self):
        now = 0.
        link = ReferenceTransport(LinkConfig(steering_only=False), clock=lambda: now)
        link.open()
        control = SafetyController(link, clock=lambda: now)
        control.arm(focused=True, keys=set())
        for key, expected in [('up', 129), ('down', 127)]:
            now += .2
            result = control.manual({key, 'a'}, focused=True)
            self.assertFalse(result.transmitted)
            self.assertEqual(link.last_packet[10], expected)
            now += .01
            control.manual(set(), focused=True)
            self.assertEqual(link.last_packet, IDLE)
        control.shutdown()

    def test_preview_disconnect_requires_new_arm(self):
        link = ReferenceTransport()
        link.open()
        control = SafetyController(link)
        control.arm(focused=True, keys=set())
        control.manual({'left'}, focused=True)
        control.toggle_link()
        self.assertFalse(link.connected)
        self.assertEqual(link.last_packet, IDLE)
        control.toggle_link()
        self.assertFalse(control.manual({'left'}, focused=True).armed)
        self.assertIsNone(link.last_packet)
        control.shutdown()


class SocketTests(unittest.TestCase):
    """The OS branch is always replaced before opening the endpoint."""

    def setUp(self):
        self.now = 3.
        self.factory = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.sock = self.factory.return_value
        self.sock.sendto.return_value = 16
        cfg = LinkConfig(host='192.168.20.5', port=20001, physical=True)
        self.link = ReferenceTransport(cfg, clock=lambda: self.now)
        self.link.open()
        self.addCleanup(self.link.close)
        self.control = SafetyController(self.link, clock=lambda: self.now)

    def packets(self):
        return [call.args[0] for call in self.sock.sendto.call_args_list]

    def arm(self):
        self.assertTrue(self.control.arm(focused=True, keys=set()).armed)

    def test_open_idle_and_unarmed_are_silent(self):
        self.sock.setblocking.assert_called_once_with(False)
        self.control.manual({'w'}, focused=True)
        self.control.arm(focused=True, keys={'left'})
        self.control.shutdown()
        self.sock.sendto.assert_not_called()
        self.sock.close.assert_called_once()

    def test_steering_neutral_and_explicit_destination(self):
        self.arm()
        for key, expected in [('left', 124), ('right', 132)]:
            result = self.control.manual({key}, focused=True)
            self.assertTrue(result.transmitted)
            self.assertIsNone(result.confirmed)
            self.assertEqual(abs(result.validated.steering), STEERING_STEP)
            self.assertEqual(self.packets()[-1][9:11], bytes([expected, 128]))
            self.control.manual(set(), focused=True)
            self.sock.sendto.assert_called_with(IDLE, ('192.168.20.5', 20001))
        self.control.shutdown()

    def test_throttle_disarms_and_cannot_be_serialized_even_at_tiny_values(self):
        for value in (-1, .000001, 1):
            self.arm()
            result = self.control.apply(VehicleCommand(.25, value), self.now)
            self.assertFalse(result.armed)
            self.assertEqual(result.reason, 'propulsion blocked')
        self.assertEqual(set(self.packets()), {IDLE})

    def test_emergency_and_focus_override_held_keys(self):
        for emergency in (True, False):
            self.arm()
            self.control.manual({'left'}, focused=True)
            keys = {'space', 'left', 'up'} if emergency else {'right'}
            result = self.control.manual(keys, focused=emergency)
            self.assertFalse(result.armed)
            self.assertEqual(result.emergency, emergency)
            self.control.manual({'right'}, focused=True)
            self.assertEqual(self.packets()[-1], IDLE)

    def test_expiry_between_validation_and_handoff(self):
        self.arm()
        self.link.clock = lambda: self.now + .25
        result = self.control.manual({'left'}, focused=True)
        self.assertFalse(result.armed)
        self.assertEqual(self.link.last_error, 'TimeoutError')
        self.assertEqual(self.packets(), [IDLE, IDLE])
        self.assertFalse(self.link.connected)

    def test_watchdog_and_shutdown_request_neutral(self):
        self.arm()
        self.control.manual({'a'}, focused=True)
        self.now += .3
        self.control.check()
        self.assertEqual(self.packets()[-1], IDLE)
        self.assertFalse(self.control.armed)
        self.arm()
        self.control.manual({'d'}, focused=True)
        self.control.shutdown()
        self.control.shutdown()
        self.assertEqual(self.packets()[-1], IDLE)
        self.sock.close.assert_called_once()

    def test_corrupted_output_with_valid_checksum_blocked_at_boundary(self):
        self.arm()
        forged = encode(VehicleCommand(0, .1), steering_only=False)
        with patch('vehicle_control.transport.encode', side_effect=[forged, IDLE]):
            result = self.control.manual({'left'}, focused=True)
        self.assertFalse(result.armed)
        self.assertEqual(self.link.last_error, 'ValueError')
        self.assertEqual(self.packets(), [IDLE, IDLE])

    def test_short_write_neutral_fallback_and_reconnect(self):
        self.arm()
        self.sock.sendto.side_effect = [3, 16]
        result = self.control.manual({'a'}, focused=True)
        self.assertEqual(result.handoff, 'failed, neutral accepted')
        self.assertEqual(self.packets()[-1], IDLE)
        self.assertFalse(self.link.connected)
        self.sock.sendto.side_effect = None
        self.link.open()
        self.control.check()
        self.assertFalse(self.control.manual({'d'}, focused=True).armed)
        self.assertEqual(len(self.packets()), 3)
        self.arm()
        self.assertEqual(self.packets()[-1], IDLE)

    def test_reopened_socket_cannot_continue_an_old_session(self):
        self.arm()
        self.link.close()
        self.link.open()
        self.control.check()
        self.assertFalse(self.control.armed)
        self.assertEqual(self.control.latest.reason, 'session changed')
        result = self.control.manual({'a'}, focused=True)
        self.assertFalse(result.armed)
        self.assertEqual(set(self.packets()), {IDLE})

    def test_neutral_must_be_centered_even_with_valid_checksum(self):
        self.arm()
        bad_stop = encode(VehicleCommand(STEERING_STEP, 0), steering_only=True)
        with patch('vehicle_control.transport.encode', return_value=bad_stop):
            result = self.control.stop(emergency=True)
        self.assertFalse(result.armed)
        self.assertTrue(result.emergency)
        self.assertFalse(result.transmitted)
        self.assertEqual(result.handoff, 'failed')
        self.assertEqual(self.packets(), [IDLE])

    def test_unexpected_exception_and_failed_neutral(self):
        self.arm()
        self.sock.sendto.side_effect = [RuntimeError(), BlockingIOError()]
        result = self.control.manual({'a'}, focused=True)
        self.assertEqual(result.handoff, 'failed, neutral failed')
        self.assertFalse(result.transmitted)
        self.assertIsNone(result.confirmed)
        self.assertFalse(result.armed)
        self.assertFalse(self.link.connected)
        self.assertEqual(self.link.failures, 2)

    def test_open_failure_closes_resources(self):
        self.link.close()
        self.sock.setblocking.side_effect = OSError()
        with self.assertRaises(ConnectionError):
            self.link.open()
        self.assertFalse(self.link.connected)
        self.assertEqual(self.sock.close.call_count, 2)

    def test_logged_os_acceptance_is_distinct_from_feedback(self):
        with TemporaryDirectory() as folder:
            log = ControlLogger(VehicleConfig(), Path(folder), mode=self.link.mode)
            try:
                self.control.logger = log
                self.arm()
                self.control.manual({'left'}, focused=True)
                self.control.shutdown()
            finally:
                log.close()
            header, *rows = map(json.loads, log.path.read_text(encoding='utf-8').splitlines())
            self.assertEqual(header['mode'], 'UDP / STEERING')
            self.assertTrue(rows[1]['transmitted'])
            self.assertIsNone(rows[1]['confirmed'])
            self.assertEqual(rows[-1]['validated'], dict(steering=0, throttle=0))
