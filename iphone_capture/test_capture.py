"""Synthetic Ethernet and USB events only. No connection to a device."""
import asyncio
from contextlib import redirect_stdout
from importlib.util import find_spec
from io import StringIO
from ipaddress import IPv4Address
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from . import CAR, RUNS, check_private
from .__main__ import car_frame, write_capture
from .analyze import compare, inventory, report


LEFT = bytes.fromhex('ca47d500000000006678808000007899')


def frame(payload, src='172.16.11.2', dst=CAR, protocol=17):
    header = struct.pack('!HHHH', 45678, 54321, 8 + len(payload), 0)
    if protocol == 6:
        header = struct.pack('!HHIIBBHHH', 33001, 45678, 0, 0, 80, 24, 1000, 0, 0)
    ip = struct.pack('!BBHHHBBH4s4s', 69, 0, 20 + len(header) + len(payload),
                     0, 0, 64, protocol, 0, IPv4Address(src).packed, IPv4Address(dst).packed)
    return b'abcdefabcdef\x08\x00' + ip + header + payload


class CaptureTests(unittest.TestCase):
    def test_filter_both_directions_vlan_and_mac_scrub(self):
        for pkt in (frame(LEFT), frame(LEFT, CAR, '172.16.11.2')):
            expected = bytes(12) + pkt[12:]
            self.assertEqual(car_frame(pkt), expected)
            self.assertEqual(car_frame(pkt[:12] + b'\x81\x00\x00\x01' + pkt[12:]), expected)
        self.assertIsNone(car_frame(frame(LEFT, dst='192.0.2.1')))
        self.assertIsNone(car_frame(b''))
        with self.assertRaises(ValueError):
            car_frame(frame(LEFT)[:-1])

    def test_no_write_outside_runs(self):
        with self.assertRaises(ValueError):
            check_private(Path('private.pcapng'))

    def test_single_fixed_difference_is_separate_from_exact_matches(self):
        packets = []
        for i, turn in enumerate((128, 90, 90, 128, 128)):
            payload = bytearray(LEFT)
            payload[6] = 3
            payload[9] = payload[14] = turn
            if i == 4:
                payload[14] ^= 1
            packets.append([str(i+1), str(i/20), '192.0.2.5', CAR, '17', '44',
                            '40100', '40200', '', '', '', payload.hex(), ''])
        stats = next(iter(inventory(packets, StringIO())['flows'].values()))
        self.assertEqual(stats['exact_packets'], 0)
        self.assertEqual(stats['layout_packets'], 0)
        data = stats['variants']['byte[6] observed 0x03, expected 0x00']
        self.assertEqual(data['packets'], 4)
        self.assertEqual(data['timing']['hz'], 20)
        self.assertEqual(data['segments'][1]['to_next_ms'], 100)

    def test_compare_detects_checksum_throttle_and_other_layouts(self):
        self.assertEqual(compare(LEFT)['match'], '-12.50%')
        changed = bytearray(LEFT)
        changed[10] = 130
        self.assertFalse(compare(bytes(changed))['xor_ok'])
        changed[14] ^= 2
        result = compare(bytes(changed))
        self.assertTrue(result['xor_ok'])
        self.assertEqual(result['throttle'], 130)
        self.assertEqual(result['match'], 'unmatched')
        self.assertTrue(compare(bytes(16))['fixed_mismatches'])
        self.assertEqual(compare(b'init'), {})

    def test_observed_turn_does_not_relax_live_limits(self):
        from vehicle_control.protocol import encode
        from vehicle_control.model import VehicleCommand
        packet = bytes.fromhex('ca47d500080000006665808000006599')
        self.assertEqual(compare(packet)['packet_profile'], 'official-app')
        self.assertEqual(compare(LEFT)['packet_profile'], 'naomital')
        self.assertIsNone(compare(packet[:-1] + b'\x00')['packet_profile'])
        with self.assertRaises(ValueError):
            encode(VehicleCommand((101 - 128) / 64, 0), steering_only=True,
                   steering_limit=.25, packet_profile='official-app')

    @unittest.skipUnless(find_spec('pcapng'), 'Use the isolated iPhone environment for PCAPNG')
    def test_tshark_end_to_end(self):
        async def source():
            frames = [frame(b'private-other-host', dst='192.0.2.1'), frame(b'start'),
                      frame(LEFT), frame(LEFT), frame(b'reply', CAR, '172.16.11.2', 6)]
            for i, data in enumerate(frames):
                yield SimpleNamespace(seconds=1234567890, microseconds=i * 50000, data=data)
            await asyncio.sleep(2)

        RUNS.mkdir(exist_ok=True, parents=True)
        with TemporaryDirectory(dir=RUNS) as folder, redirect_stdout(StringIO()):
            path = Path(folder) / 'synthetic.pcapng'
            with path.open('xb') as stream:
                self.assertEqual(asyncio.run(write_capture(stream, source(), 1)), 4)
            self.assertNotIn(b'private-other-host', path.read_bytes())
            self.assertNotIn(b'abcdefabcdef', path.read_bytes())
            result = report(path)
            self.assertEqual(len(result['first_packets']), 4)
            self.assertEqual(result['first_outgoing_encoder_match']['relative_ms'], 50)
            self.assertFalse(result['first_layout_is_center'])
            self.assertEqual(sum(result['before_first_outgoing_layout'].values()), 1)
            out = result['flows']['UDP out phone:45678 car:54321']
            self.assertEqual(out['packets'], 3)
            self.assertEqual(out['exact_timing']['hz'], 20)
            self.assertEqual(out['layout_timing']['hz'], 20)
            self.assertFalse(out['project_destination'])
            self.assertEqual(out['matches']['-12.50%'], 2)
            self.assertIn('TCP in phone:45678 car:33001', result['flows'])
