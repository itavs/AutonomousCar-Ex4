"""Stage B refresh profiles with simulated time, synthetic input and socket doubles."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
import unittest
from unittest.mock import MagicMock, Mock, patch

from .control import ControlLogger, SafetyController
from .diagnose import VECTORS, compare, describe, main as diagnose, read_trial
from .model import VehicleCommand, VehicleConfig
from .protocol import encode, validate
from .steering_test import SteeringDashboard, WindowFocus, main
from .transport import LinkConfig, ReferenceTransport


class CalibrationTests(unittest.TestCase):
    LEVELS = ((.0625, 124, 132), (.125, 120, 136), (.25, 112, 144))

    @patch('vehicle_control.steering_test.sys.platform', 'win32')
    def test_cli_default_and_explicit_levels_in_memory_only(self):
        with patch('socket.socket') as factory, patch('tkinter.Tk'), patch('builtins.print'), \
                patch('vehicle_control.steering_test.FocusCheckDashboard') as ui:
            ui.return_value.error = None
            for option, expected in [(None, .0625), ('6.25', .0625), ('12.5', .125), ('25', .25)]:
                extra = ['--steering-percent', option] if option else []
                main(['--focus-check', '--refresh', *extra])
                trial = ui.call_args.args[1]
                self.assertEqual(trial.steering_limit, expected)
                self.assertEqual(trial.transport.steering_limit, expected)
                self.assertEqual(trial.throttle_limit, 0)
                self.assertFalse(trial.armed)
            factory.assert_not_called()

    def test_invalid_or_ambiguous_selection_fails_before_open(self):
        level = '--steering-percent'
        with patch('socket.socket') as factory, patch('tkinter.Tk') as root, redirect_stderr(StringIO()):
            flags = ['--physical-steering', '--wheels-off-ground']
            for args in ([level, '25'], ['--refresh', level, '50'], ['--refresh', level, 'nan'],
                         ['--refresh', level, '6.25', level, '25'], ['--refresh', '--steer', '25']):
                with self.assertRaises(SystemExit):
                    main(flags + args)
            factory.assert_not_called()
            root.assert_not_called()
        for invalid in (0, .1, .5, 25, True):
            with self.assertRaises(ValueError):
                LinkConfig(steering_limit=invalid)
        link = ReferenceTransport(LinkConfig(steering_limit=.25))
        with self.assertRaises(ValueError):
            SafetyController(link, VehicleConfig(max_steering=.25), trial_seconds=15)
        with self.assertRaises(ValueError):
            SafetyController(link, VehicleConfig(max_steering=.125), trial_seconds=15, refresh=True)

    def test_encoder_and_wire_reject_over_limit_and_propulsion(self):
        for level, left, right in self.LEVELS:
            for steering, drive in ((level + 1/64, 0), (-level - 1/64, 0), (0, .1), (0, -.1)):
                demand = VehicleCommand(steering, drive)
                with self.assertRaises(ValueError):
                    encode(demand, steering_only=True, steering_limit=level)
                forged = encode(demand, steering_only=False)
                with self.assertRaises(ValueError):
                    validate(forged, steering_only=True, steering_limit=level)
            for direction, turn in [('left', left), ('right', right)]:
                packet = encode(VehicleCommand((turn - 128)/64, 0), steering_only=True,
                                steering_limit=level)
                compare(direction, packet, level)
                self.assertEqual((packet[9], packet[10], packet[14]), (turn, 128, turn))
                if level > .0625:
                    with self.assertRaises(ValueError):
                        validate(packet, steering_only=True)

    @patch('vehicle_control.transport.socket.socket')
    def test_all_levels_refresh_release_and_log_actual_bytes(self, factory):
        sock = factory.return_value
        sock.sendto.return_value = 16
        for level, left, right in self.LEVELS:
            with self.subTest(level=level), TemporaryDirectory() as tmp:
                sock.reset_mock()
                now = 0.
                config = VehicleConfig(max_steering=level)
                link = ReferenceTransport(LinkConfig(physical=True, steering_limit=level), clock=lambda: now)
                link.open()
                log = ControlLogger(config, Path(tmp), mode=link.mode)
                trial = SafetyController(link, config, logger=log, clock=lambda: now,
                                         trial_seconds=15, refresh=True)
                try:
                    trial.arm(focused=True, keys=set())
                    for t in range(0, 500, 50):
                        now = t / 1000
                        trial.manual({'a'}, focused=True)
                    now = .5
                    trial.check()
                    trial.manual({'a'}, focused=True)
                    trial.manual(set(), focused=True)
                    trial.manual({'d'}, focused=True)
                    trial.manual(set(), focused=True)
                    trial.manual({'d'}, focused=True)
                    self.assertFalse(trial.manual({'d'}, focused=False).armed)
                finally:
                    trial.shutdown()
                    log.close()
                packets = [c.args[0] for c in sock.sendto.call_args_list]
                self.assertEqual([p[9] for p in packets],
                                 [128] + [left]*10 + [128, 128, 128, right, 128, right, 128])
                self.assertTrue(all(p[10] == 128 for p in packets))
                rows = read_trial(log.path)
                self.assertEqual([bytes.fromhex(r.packet_hex) for r in rows], packets)
                self.assertIn(f'steer={left}', ' '.join(describe(rows)))
                data = log.path.read_text().splitlines()
                header = json.loads(data[1])
                header['max_steering'] = .125 if level == .25 else .25
                data[1] = json.dumps(header)
                log.path.write_text('\n'.join(data))
                with self.assertRaisesRegex(ValueError, 'calibration level'):
                    read_trial(log.path)

    def test_correct_checksum_wrong_steering_is_blocked(self):
        link = ReferenceTransport(LinkConfig(steering_limit=.25), clock=lambda: 0.)
        link.open()
        self.addCleanup(link.close)
        link.arm()
        with patch('vehicle_control.transport.encode', return_value=VECTORS['left']):
            with self.assertRaises(ConnectionError):
                link.submit(VehicleCommand(.25, 0), expires_at=.1)
        self.assertEqual(link.accepted, 0)

class RefreshTests(unittest.TestCase):
    profile = 'naomital'
    vectors = VECTORS

    def setUp(self):
        self.now = 0.
        self.keys = set()
        self.active = True
        self.factory = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.socket = self.factory.return_value
        self.socket.sendto.return_value = 16
        widgets = self.enterContext(patch('vehicle_control.dashboard.tk'))
        widgets.Label.side_effect = lambda *a, **kw: Mock()
        self.enterContext(patch('vehicle_control.steering_test.tk.Button'))
        self.link = ReferenceTransport(LinkConfig(physical=True, packet_profile=self.profile),
                                       clock=lambda: self.now)
        self.link.open()
        self.addCleanup(self.link.close)
        self.config = VehicleConfig(max_steering=.0625)
        self.control = self.controller()
        self.addCleanup(self.control.shutdown)
        self.ui = SteeringDashboard(MagicMock(), self.control, read_keys=lambda: self.keys.copy(),
                                    active=lambda root: WindowFocus(1, 1 if self.active else 2, 1, 3, True))

    def controller(self, log=None):
        return SafetyController(self.link, self.config, clock=lambda: self.now, trial_seconds=15,
                                refresh=True, logger=log)

    def tick(self, ms, *keys):
        self.now = 1 + ms / 1000
        self.keys = set(keys)
        self.ui.update()
        return self.control.latest

    def arm(self):
        self.tick(-600)
        self.tick(-50)
        self.socket.sendto.assert_not_called()
        self.ui.arm_once()
        self.assertTrue(self.control.armed)

    def packets(self):
        packets = [c.args[0] for c in self.socket.sendto.call_args_list]
        self.assertTrue(all(p[10] == 128 and p in self.vectors.values() for p in packets))
        return [p[9] for p in packets]

    def test_cli_requires_physical_flags_even_with_refresh(self):
        with redirect_stderr(StringIO()), patch('tkinter.Tk') as root:
            for extra in ([], ['--physical-steering'], ['--wheels-off-ground'],
                          ['--focus-check', '--physical-steering', '--wheels-off-ground']):
                with self.assertRaises(SystemExit):
                    main(['--refresh', *extra])
            root.assert_not_called()
        self.socket.sendto.assert_not_called()

    def test_refresh_requires_bounded_steering_profile(self):
        with self.assertRaises(ValueError):
            SafetyController(self.link, refresh=True)
        with self.assertRaises(ValueError):
            SafetyController(ReferenceTransport(LinkConfig(steering_only=False)),
                             refresh=True, trial_seconds=15)

    def test_hold_ten_packets_timeout_and_wait_for_release(self):
        self.arm()
        for t in range(0, 481, 5):
            self.tick(t, 'a')
        self.assertEqual(self.packets(), [128] + [124] * 10 + [128])
        self.assertEqual(self.control.latest.reason, 'hold limit')
        for t in range(550, 1100, 50):
            self.tick(t, 'a')
        self.assertEqual(self.packets().count(124), 10)
        self.tick(1100)
        self.tick(1150, 'd')
        self.assertEqual(self.packets()[-1], 132)

    def test_release_between_ticks_centers_immediately(self):
        self.arm()
        self.tick(0, 'd')
        self.tick(50, 'd')
        self.now = 1.061
        self.ui.key_event(Mock(keycode=68, type=tk.EventType.KeyRelease))
        self.assertEqual(self.packets(), [128, 132, 132, 128])
        self.tick(100, 'd')
        self.assertEqual(self.packets()[-1], 128)
        self.tick(150)
        self.tick(200, 'd')
        self.tick(220)
        self.assertEqual(self.packets()[-2:], [132, 128])

    def test_late_poll_skips_slots_and_deadline_does_not_slide(self):
        self.arm()
        for t in (0, 145, 150, 200, 346, 400, 453, 501):
            self.tick(t, 'a')
        self.assertEqual(self.packets(), [128] + [124] * 6 + [128])

    def test_independent_timeout_then_watchdog_if_gui_stalls(self):
        self.arm()
        for t in range(0, 500, 50):
            self.tick(t, 'd')
        deadline = self.control.deadline
        self.now = 1.478
        self.assertAlmostEqual(self.control.check_interval(), .002)
        self.now = 1.48
        self.control.check()
        self.assertTrue(self.control.armed)
        self.assertEqual(self.packets()[-1], 128)
        self.assertEqual(self.control.deadline, deadline)
        self.now = deadline
        self.control.check()
        self.assertFalse(self.control.armed)
        self.assertEqual(self.control.latest.reason, 'watchdog expired')

    def test_focus_loss_and_return_cannot_resume(self):
        self.arm()
        self.tick(0, 'd')
        self.tick(50, 'd')
        self.active = False
        self.assertFalse(self.tick(70, 'd').armed)
        self.active = True
        self.tick(120, 'd')
        self.tick(200)
        self.tick(800)
        self.ui.arm_once()
        self.assertFalse(self.control.armed)
        self.assertEqual(self.packets(), [128, 132, 132, 128])

    def test_emergency_stop_overrides_refresh(self):
        self.arm()
        self.tick(0, 'a')
        self.assertTrue(self.tick(50, 'a', 'space').emergency)
        self.assertFalse(self.control.armed)
        self.assertEqual(self.packets(), [128, 124, 128])

    def test_throttle_ends_refresh_immediately(self):
        self.arm()
        self.tick(0, 'a')
        self.assertFalse(self.tick(50, 'a', 'w').armed)
        self.assertEqual(self.packets(), [128, 124, 128])

    def test_direction_change_without_release_ends_trial(self):
        self.arm()
        self.tick(0, 'd')
        self.assertFalse(self.tick(50, 'a').armed)
        self.assertEqual(self.packets(), [128, 132, 128])

    def test_transport_rejects_expiry_during_serialization(self):
        self.arm()
        for t in range(0, 450, 50):
            self.tick(t, 'a')
        self.link.clock = lambda: 1.5
        self.assertFalse(self.tick(450, 'a').armed)
        self.assertEqual(self.packets(), [128] + [124] * 9 + [128])

    def test_trial_end_wins_over_activation(self):
        self.arm()
        for t in range(0, 14800, 100):
            self.tick(t)
        self.tick(14800, 'd')
        self.tick(14900, 'd')
        self.now = self.control.trial_end
        self.control.check()
        self.assertFalse(self.control.armed)
        self.assertEqual(self.control.latest.reason, 'trial ended')
        self.assertEqual(self.packets()[-1], 128)

    def test_logged_hex_and_timestamps_match_double_and_tampering_fails(self):
        with TemporaryDirectory() as tmp:
            log = ControlLogger(self.config, Path(tmp), mode=self.link.mode)
            try:
                trial = self.controller(log)
                trial.arm(focused=True, keys=set())
                for t in (.05, .10, .15):
                    self.now = t
                    trial.manual({'a'}, focused=True)
                self.now = .16
                trial.manual(set(), focused=True)
                trial.shutdown()
            finally:
                log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
            sent = [r for r in rows if r.get('transmitted')]
            self.assertEqual([bytes.fromhex(r['packet_hex']) for r in sent],
                             [c.args[0] for c in self.socket.sendto.call_args_list])
            self.assertEqual([r['tx_s'] for r in sent], [0, .05, .1, .15, .16, .16])
            self.assertIsNone(sent[0]['interval_ms'])
            self.assertAlmostEqual(sent[4]['interval_ms'], 10)
            self.assertIn('left x3 to neutral: 110.0 ms', describe(read_trial(log.path))[-1])
            with redirect_stdout(StringIO()) as output:
                diagnose(['--log', str(log.path), '--packets'])
            self.assertIn(self.profile, output.getvalue())
            self.assertIn(self.vectors['left'].hex(' '), output.getvalue())
            for field, value in [('packet_hex', self.vectors['right'].hex()), ('interval_ms', 99)]:
                old = sent[1][field]
                sent[1][field] = value
                log.path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
                with self.assertRaises(ValueError):
                    read_trial(log.path)
                sent[1][field] = old


class OfficialRefreshTests(RefreshTests):
    profile = 'official-app'
    vectors = {key: value[:4] + b'\x08' + value[5:] for key, value in VECTORS.items()}

    def test_all_levels_are_isolated_and_neutral(self):
        for level, left, right in CalibrationTests.LEVELS:
            for direction, turn in [('left', left), ('center', 128), ('right', right)]:
                demand = VehicleCommand((turn - 128) / 64, 0)
                app = encode(demand, steering_only=True, steering_limit=level, packet_profile=self.profile)
                old = encode(demand, steering_only=True, steering_limit=level)
                self.assertEqual(app, old[:4] + b'\x08' + old[5:])
                self.assertEqual(app[9:11], bytes([turn, 128]))
                compare(direction, app, level, self.profile)
                for payload, wrong in ((app, 'naomital'), (old, self.profile)):
                    with self.assertRaises(ValueError):
                        validate(payload, steering_only=True, steering_limit=level, packet_profile=wrong)
        for drive in (-.1, .1):
            with self.assertRaises(ValueError):
                encode(VehicleCommand(0, drive), steering_only=False, packet_profile=self.profile)
            forged = bytearray(self.vectors['center'])
            forged[10] = forged[14] = 128 + round(10 * drive)
            with self.assertRaises(ValueError):
                validate(bytes(forged), steering_only=True, packet_profile=self.profile)

    def test_default_source_port_and_neutral_fallback(self):
        self.socket.bind.assert_not_called()
        self.arm()
        self.socket.sendto.side_effect = [OSError(), 16]
        self.assertFalse(self.tick(0, 'd').armed)
        self.assertEqual(self.packets(), [128, 132, 128])
        self.assertTrue(all(c.args[1] == ('172.16.11.1', 23458)
                            for c in self.socket.sendto.call_args_list))
        self.socket.bind.assert_not_called()

    def test_reject_invalid_profile_or_unbounded_use(self):
        with self.assertRaises(ValueError):
            LinkConfig(packet_profile='unknown')
        with self.assertRaises(ValueError):
            LinkConfig(steering_only=False, packet_profile=self.profile)
        with self.assertRaises(ValueError):
            SafetyController(self.link, trial_seconds=15)
        option = ['--packet-profile', self.profile]
        with redirect_stderr(StringIO()), patch('tkinter.Tk') as root:
            for args in (option, ['--refresh'] + option * 2, ['--refresh', '--packet-profile', 'other']):
                with self.assertRaises(SystemExit):
                    main(['--focus-check'] + args)
            root.assert_not_called()

    @patch('vehicle_control.steering_test.sys.platform', 'win32')
    def test_offline_cli_125(self):
        with patch('tkinter.Tk'), patch('builtins.print'), \
                patch('vehicle_control.steering_test.FocusCheckDashboard') as ui:
            ui.return_value.error = None
            main(['--focus-check', '--refresh', '--packet-profile', self.profile,
                  '--steering-percent', '12.5'])
            trial = ui.call_args.args[1]
            self.assertEqual(trial.transport.packet_profile, self.profile)
            self.assertEqual(trial.steering_limit, .125)
            self.assertFalse(trial.transport.physical)
            self.assertFalse(trial.armed)


class SourcePortTests(unittest.TestCase):
    args = ['--refresh', '--packet-profile', 'official-app', '--steering-percent', '12.5',
            '--source-port', '23458']
    remote = ('172.16.11.1', 23458)
    local = ('172.16.11.2', 23458)

    def setUp(self):
        self.factory = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.sock = self.factory.return_value
        self.sock.getsockname.return_value = self.local
        self.sock.getpeername.return_value = self.remote
        self.sock.sendto.return_value = 16
        self.now = 0.
        cfg = LinkConfig(physical=True, packet_profile='official-app',
                         steering_limit=.125, source_port=23458)
        self.link = ReferenceTransport(cfg, clock=lambda: self.now)
        self.addCleanup(self.link.close)

    def test_bind_and_verify_before_arming_then_timeout(self):
        self.link.open()
        self.sock.bind.assert_called_once_with(('0.0.0.0', 23458))
        self.sock.connect.assert_called_once_with(self.remote)
        self.assertEqual(self.link.local_endpoint, self.local)
        self.assertEqual(self.link.remote_endpoint, self.remote)
        with TemporaryDirectory() as directory:
            cfg = VehicleConfig(max_steering=.125)
            log = ControlLogger(cfg, Path(directory), mode=self.link.mode)
            try:
                trial = SafetyController(self.link, cfg, logger=log, clock=lambda: self.now,
                                         trial_seconds=15, refresh=True)
                self.sock.sendto.assert_not_called()
                trial.arm(focused=True, keys=set())
                for ms in range(0, 500, 50):
                    self.now = ms / 1000
                    trial.manual({'a'}, focused=True)
                self.now = .48
                trial.check()
                trial.manual(set(), focused=True)
                trial.manual({'d'}, focused=True)
                trial.stop(emergency=True)
                trial.shutdown()
            finally:
                log.close()
            calls = self.sock.sendto.call_args_list
            self.assertEqual([c.args[0][9] for c in calls], [128] + [120]*10 + [128, 128, 136, 128])
            self.assertTrue(all(c.args[1] == self.remote and c.args[0][4] == 8
                                and c.args[0][10] == 128 for c in calls))
            with redirect_stdout(StringIO()) as output:
                diagnose(['--log', str(log.path)])
            self.assertIn('172.16.11.2:23458 -> remote 172.16.11.1:23458', output.getvalue())
            rows = log.path.read_text().splitlines()
            rows[1] = rows[1].replace('23458', '23459')
            log.path.write_text('\n'.join(rows))
            with self.assertRaisesRegex(ValueError, 'endpoints'):
                read_trial(log.path)

    def test_busy_port_fails_closed_without_fallback(self):
        self.sock.bind.side_effect = OSError('port busy')
        with self.assertRaisesRegex(ConnectionError, '23458'):
            self.link.open()
        self.assertFalse(self.link.connected)
        self.factory.assert_called_once()
        self.sock.close.assert_called_once()
        self.sock.connect.assert_not_called()
        self.sock.sendto.assert_not_called()

    def test_wrong_peer_route_or_source_port_fails_closed(self):
        for local, peer in [(('0.0.0.0', 23458), self.remote), (('192.168.1.2', 23458), self.remote),
                            (('172.16.11.2', 23459), self.remote), (self.local, ('172.16.11.1', 23459))]:
            self.sock.getsockname.return_value = local
            self.sock.getpeername.return_value = peer
            with self.assertRaises(ConnectionError):
                self.link.open()
            self.assertFalse(self.link.connected)
        self.sock.sendto.assert_not_called()

    def test_only_bounded_profile_on_matching_port(self):
        with redirect_stderr(StringIO()), patch('tkinter.Tk') as root:
            for args in (self.args[:-1] + ['23459'], self.args + ['--source-port', '23458'],
                         self.args[:4] + ['25'] + self.args[5:], self.args[3:], self.args[1:]):
                with self.assertRaises(SystemExit):
                    main(['--physical-steering', '--wheels-off-ground'] + args)
            root.assert_not_called()
        self.factory.assert_not_called()

    @patch('vehicle_control.steering_test.sys.platform', 'win32')
    def test_focus_check_never_binds(self):
        with patch('tkinter.Tk'), patch('builtins.print'), \
                patch('vehicle_control.steering_test.FocusCheckDashboard') as ui:
            ui.return_value.error = None
            main(['--focus-check'] + self.args)
            self.assertIsNone(ui.call_args.args[1].transport.local_endpoint)
        self.factory.assert_not_called()

    @patch('vehicle_control.steering_test.sys.platform', 'win32')
    def test_supervised_cli_displays_verified_addresses_without_sending(self):
        with patch('vehicle_control.dashboard.tk') as widgets, patch('builtins.print'), \
                patch('vehicle_control.steering_test.tk'), patch('vehicle_control.steering_test.ControlLogger'):
            widgets.Label.side_effect = lambda *args, **kw: Mock()
            main(['--physical-steering', '--wheels-off-ground'] + self.args)
            labels = [c.kwargs['text'] for c in widgets.Label.call_args_list]
            self.assertTrue(any('Local 172.16.11.2:23458' in text and
                                'Remote 172.16.11.1:23458' in text for text in labels))
        self.sock.sendto.assert_not_called()
