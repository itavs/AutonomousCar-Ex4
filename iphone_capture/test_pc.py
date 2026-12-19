"""PC comparison with temporary synthetic files and no real capture."""

from contextlib import redirect_stdout
from importlib.util import find_spec
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from . import RUNS
from .analyze import rows
from .pc import Packet, adapter, capture, compare, inspect, issues
from .test_capture import frame


NEUTRAL = bytes.fromhex('ca47d500080000006680808000008099')
LOW = bytes.fromhex('ca47d500080000006670808000007099')
LOCAL = ('172.16.11.2', 23458)


class PcTests(unittest.TestCase):
    def test_distinguish_missing_activation_late_neutral_and_exact_turn(self):
        first = Packet(0, LOCAL, NEUTRAL)
        turn = Packet(50000, LOCAL, LOW)
        valid = [first, turn, Packet(550000, LOCAL, NEUTRAL)]
        result = compare(valid, valid, valid)
        self.assertEqual(result['exact_phone_turns'], 1)
        self.assertEqual(list(issues(result)), [])
        for packets, reason in (([first], 'no steering'), ([first, turn], 'missing neutral'),
                                ([first, turn, Packet(550001, LOCAL, NEUTRAL)], 'missing neutral')):
            self.assertIn(reason, ' '.join(issues(compare(valid, packets, packets))))

    @unittest.skipUnless(find_spec('pcapng'), 'Use the isolated iPhone environment for PCAPNG')
    def test_synthetic_pcap_and_missing_or_corrupt(self):
        from pcapng import blocks, FileWriter

        RUNS.mkdir(exist_ok=True, parents=True)
        with TemporaryDirectory(dir=RUNS) as tmp:
            path = Path(tmp) / 'test.pcapng'
            packets = [NEUTRAL, LOW, LOW, NEUTRAL]
            with path.open('xb') as stream:
                section = blocks.SectionHeader()
                section.new_member(blocks.InterfaceDescription, link_type=1)
                writer = FileWriter(stream, section)
                for i, data in enumerate([b'init'] + packets):
                    pkt = bytearray(frame(data))
                    port = 23458 if i else 23459
                    pkt[34:38] = port.to_bytes(2, 'big') * 2
                    record = section.new_member(blocks.EnhancedPacket)
                    record.packet_data = bytes(pkt)
                    record.timestamp_high = 0
                    record.timestamp_low = 1000000 + i * 50000
                    writer.write_block(record)
            pc, init = inspect(rows(path))
            self.assertEqual(init[0]['before_control_ms'], 50)
            log = [Packet(i*50000, LOCAL, data) for i, data in enumerate(packets)]
            result = compare([log[0]], log, pc)
            self.assertIsNone(result['first_log_mismatch'])
            self.assertEqual(result['max_relative_timing_difference_ms'], 0)
            self.assertEqual(result['pc']['app_format'], 4)
            self.assertEqual(result['pc']['active_hz'], 20)
            self.assertEqual(result['exact_phone_payloads'], 2)
            self.assertEqual(result['pc']['bursts'][0]['through_neutral_ms'], 100)
            self.assertEqual(compare(pc, log, pc[:-1])['first_log_mismatch'], 4)
            for wrong in (Packet(0, LOCAL, LOW[:-1]), Packet(0, (LOCAL[0], 54000), LOW)):
                self.assertEqual(compare(pc, log, pc[:1]+[wrong]+pc[2:])['first_log_mismatch'], 2)
        with self.assertRaises(ValueError):
            inspect([])

    def test_refuses_ambiguous_or_missing_adapter(self):
        with patch('iphone_capture.pc.subprocess.run') as run:
            for output in (b'', b'one\ntwo\n'):
                run.return_value.stdout = output
                with self.assertRaises(ValueError):
                    adapter()

    def test_repeated_neutrals_can_delay_first_visible_mismatch(self):
        log = [Packet(i*50000, LOCAL, p) for i, p in enumerate(
            (NEUTRAL, NEUTRAL, NEUTRAL, LOW, NEUTRAL))]
        result = compare(log, log, log[:1]+log[2:])
        self.assertEqual(result['first_log_mismatch'], 3)
        self.assertEqual(result['pc']['longest_gap_after_packet'], 1)
        self.assertEqual(result['pc']['timing']['max_gap_ms'], 100)
        self.assertIn('earlier omission', ' '.join(issues(result)))

    def test_filtered_capture_command_uses_only_new_trial(self):
        RUNS.mkdir(exist_ok=True, parents=True)
        with TemporaryDirectory(dir=RUNS) as tmp, patch('iphone_capture.pc.CONTROL', Path(tmp)), \
                patch('iphone_capture.pc.adapter', return_value=(LOCAL[0], 'mock-interface')), \
                patch('iphone_capture.pc.tshark', return_value='mock'), \
                patch('iphone_capture.pc.subprocess.Popen') as popen, redirect_stdout(StringIO()):
            (Path(tmp)/'udp-old.jsonl').touch()
            proc = Mock()
            popen.return_value.__enter__.return_value = proc
            proc.poll.return_value = 0

            def complete():
                Path(popen.call_args.args[0][-1]).touch()
                (Path(tmp)/'udp-new.jsonl').touch()
                return 0

            proc.wait.side_effect = complete
            path, log = capture()
            self.assertEqual(log.name, 'udp-new.jsonl')
            self.assertTrue(path.is_file())
            cmd = popen.call_args.args[0]
            self.assertEqual(cmd[cmd.index('-i')+1], 'mock-interface')
            self.assertIn('dst host 172.16.11.1', cmd[cmd.index('-f')+1])
            self.assertIn('duration:60', cmd)
