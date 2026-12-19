"""Integrated bench checks with fake time, camera state and UDP endpoints."""

from contextlib import redirect_stderr
from io import StringIO
import tkinter as tk
import unittest
from unittest.mock import Mock, MagicMock, patch

from .control import SafetyController
from .manual_trial import CONFIG, ManualDashboard, VideoGate, main
from .model import VehicleCommand
from .protocol import encode_combined
from .steering_test import WindowFocus
from .transport import CAR_ENDPOINT, IntegratedTransport


IDLE = bytes.fromhex('ca47d500080000006680808000008099')
DRIVE = [131, 131, 131, 138, 143, 146, 146, 146]


class ManualTrialTests(unittest.TestCase):
    def setUp(self):
        self.socket = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.sock = self.socket.return_value
        self.sock.getsockname.return_value = ('172.16.11.2', 23458)
        self.sock.getpeername.return_value = CAR_ENDPOINT
        self.sock.sendto.return_value = 16

    def setup_trial(self, arm=True):
        self.now = 0.
        clock = lambda: self.now
        self.sock.reset_mock()
        self.link = IntegratedTransport(physical=True, wheels_off_ground=True,
                                        independent_cutoff=True, clock=clock)
        self.link.open()
        self.addCleanup(self.link.close)
        self.feed = Mock()
        self.feed.status.return_value = dict(phase='live', attempts=1)
        self.gate = VideoGate(self.feed, clock)
        self.gate.displayed = (1, self.now)
        self.log = Mock(error=None)
        self.controller = SafetyController(self.link, CONFIG, trial_seconds=15, clock=clock,
                                           logger=self.log, video_session=self.gate)
        self.addCleanup(self.controller.shutdown)
        self.sock.sendto.assert_not_called()
        if arm:
            self.assertTrue(self.controller.arm(focused=True, keys=set()).armed)
            self.assertEqual(self.packets(), [IDLE])
        return self.controller

    def packets(self):
        return [call.args[0] for call in self.sock.sendto.call_args_list]

    def sample(self, ms, keys, focused=True):
        self.now = ms / 1000
        self.gate.displayed = (1, self.now)
        return self.controller.manual(set(keys), focused=focused)

    def test_combined_and_single_axis_vectors_log_and_timeout(self):
        for keys, turn in [('wa',112), ('wd',144), ('w',128), ('a',112), ('d',144)]:
            with self.subTest(keys=keys):
                c = self.setup_trial()
                self.sock.bind.assert_called_once_with(('0.0.0.0', 23458))
                self.sock.connect.assert_called_once_with(CAR_ENDPOINT)
                for ms in range(0, 381, 5):
                    self.sample(ms, keys)
                self.assertFalse(c.armed)
                self.assertEqual(c.latest.reason, 'motor timeout')
                active = self.packets()[1:-3]
                self.assertEqual([p[9] for p in active], [turn]*8)
                self.assertEqual([p[10] for p in active], DRIVE if 'w' in keys else [128]*8)
                for p in active:
                    self.assertEqual(p[:9], IDLE[:9])
                    self.assertEqual(p[11:14], IDLE[11:14])
                    self.assertEqual(p[14:], bytes([turn ^ p[10] ^ 128, 153]))
                self.assertEqual(self.link.neutral_at, .38)
                self.assertEqual(self.packets()[-3:], [IDLE]*3)
                rows = [call.args[0] for call in self.log.write.call_args_list]
                self.assertEqual(rows[0]['profile'], 'D')
                sent = [r for r in rows if r.get('transmitted')]
                self.assertEqual([bytes.fromhex(r['packet_hex']) for r in sent], self.packets())
                self.assertTrue(all(r['confirmed'] is None for r in sent))
                self.assertFalse(c.arm(focused=True, keys=set()).armed)
                c.shutdown()

    def test_added_axis_never_extends_window_or_skips_first_drive_sample(self):
        for first in ('w', 'd'):
            c = self.setup_trial()
            for ms in range(0, 381, 10):
                self.sample(ms, first if ms < 70 else 'wd')
            active = self.packets()[1:-3]
            self.assertEqual([p[10] for p in active], DRIVE if first == 'w' else [128]*2 + DRIVE[:6])
            self.assertEqual([p[9] for p in active], [144]*8 if first == 'd' else [128]*2 + [144]*6)
            self.assertEqual(self.link.neutral_at, .38)
            c.shutdown()

    def test_either_release_conflict_shortcut_focus_space_and_no_restart(self):
        for keys in (set(), {'a'}, {'w'}, {'w','d'}, {'a','d'}, {'shortcut'}, {'space'}, {'s'}, {'up'}, None):
            c = self.setup_trial()
            self.sample(0, 'wa')
            self.sample(50, 'wa')
            self.sample(61, keys or set(), focused=keys is not None)
            self.assertFalse(c.armed)
            self.assertEqual(c.emergency, keys == {'space'})
            self.assertEqual(self.link.neutral_at, .061)
            self.sample(100, 'wa')
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
            self.assertEqual(self.packets()[3:], [IDLE]*3)
            c.shutdown()

    def test_no_motion_from_non_manual_input_or_held_key_arm(self):
        c = self.setup_trial(arm=False)
        self.assertFalse(c.arm(focused=True, keys={'w'}).armed)
        self.assertFalse(c.arm(focused=False, keys=set()).armed)
        self.sock.sendto.assert_not_called()
        c.arm(focused=True, keys=set())
        self.assertFalse(c.apply(VehicleCommand(.25, 1), 0.).armed)
        self.assertEqual(set(self.packets()), {IDLE})

    def test_camera_required_at_arm_and_continuously_in_watchdog(self):
        for cause in ('old', 'reconnecting', 'changed', 'exception', 'missing'):
            c = self.setup_trial(arm=False)
            self.gate.displayed = None
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
            self.sock.sendto.assert_not_called()
            self.gate.displayed = (1, self.now)
            c.arm(focused=True, keys=set())
            self.sample(0, 'wd')
            self.now = .018
            if cause == 'old':
                self.gate.displayed = (1, -.19)
            elif cause == 'changed':
                self.gate.displayed = (2, self.now)
                self.feed.status.return_value['attempts'] = 2
            elif cause == 'exception':
                self.feed.status.side_effect = RuntimeError('reader failed')
            elif cause == 'missing':
                self.gate.displayed = None
            else:
                self.feed.status.return_value['phase'] = cause
            c.check()
            self.assertEqual(c.latest.reason, 'camera lost or changed')
            self.assertEqual(self.link.neutral_at, self.now)
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
            self.assertEqual(self.packets()[2:], [IDLE]*3)
            c.shutdown()

    def test_camera_change_between_polls_and_watchdog(self):
        c = self.setup_trial()
        self.sample(0, 'w')
        self.feed.status.return_value['attempts'] = 2
        self.assertFalse(self.sample(50, 'wd').armed)
        self.assertEqual(self.packets()[2:], [IDLE]*3)
        c.shutdown()
        c = self.setup_trial()
        self.sample(0, 'wa')
        self.now = .101
        c.check()
        self.assertEqual(c.latest.reason, 'watchdog expired')
        self.assertEqual(self.packets()[2:], [IDLE]*3)

    def test_late_slot_session_change_log_fault_and_shutdown(self):
        for cause in ('late', 'session', 'log', 'close'):
            c = self.setup_trial()
            self.sample(0, 'wd')
            if cause == 'late':
                self.sample(78, 'wd')
            elif cause == 'close':
                c.shutdown()
            else:
                if cause == 'session':
                    self.link.session += 1
                else:
                    self.log.error = OSError()
                c.check()
            self.assertFalse(c.armed)
            self.assertEqual(self.packets()[2:], [IDLE]*3)
            c.shutdown()

    def test_invalid_requests_and_packet_corruption_fail_closed(self):
        for request in (VehicleCommand(.5, 0), VehicleCommand(0, -1), VehicleCommand(.25, 1)):
            c = self.setup_trial()
            with self.assertRaises(ValueError):
                encode_combined(request, 0)
            with self.assertRaises(ConnectionError):
                self.link.submit(request, expires_at=.08)
            c.shutdown()
            self.assertEqual(set(self.packets()), {IDLE})
        c = self.setup_trial()
        with patch('vehicle_control.transport.encode_combined', side_effect=[IDLE, IDLE]):
            self.assertEqual(self.sample(0, 'wd').handoff, 'failed, neutral accepted')
        self.assertFalse(c.armed)
        self.assertEqual(self.packets(), [IDLE, IDLE])
        c.shutdown()
        c = self.setup_trial()
        self.sample(0, 'wa')
        self.sock.sendto.side_effect = [OSError(), 16]
        self.assertEqual(self.sample(50, 'wa').handoff, 'failed, neutral accepted')
        self.assertEqual(self.packets()[-1], IDLE)
        self.assertFalse(c.armed)

    def test_explicit_confirmation_and_release_event_between_polls(self):
        c = self.setup_trial(arm=False)
        with patch('vehicle_control.dashboard.tk'), patch('vehicle_control.manual_trial.tk.Button'), \
                patch('vehicle_control.manual_trial.tk.Checkbutton'), patch('vehicle_control.manual_trial.tk.BooleanVar'):
            ui = ManualDashboard(MagicMock(), c, read_keys=set, active=lambda root: WindowFocus(1,1,1,2,True))
            ui.previous_clear.get.return_value = False
            ui.focused()
            ui.handle_input(set(), True, True)
            self.now = .6
            self.gate.displayed = (1, self.now)
            ui.arm_once()
            self.assertFalse(c.armed)
            ui.previous_clear.get.return_value = True
            ui.confirmation_changed()
            ui.handle_input(set(), True, True)
            self.now = 1.2
            self.gate.displayed = (1, self.now)
            ui.arm_once()
            ui.handle_input(set(), True, True)
            ui.handle_input({'w', 'a'}, True, True)
            self.assertTrue(c.armed)
            self.now += .002
            ui.key_event(Mock(type=tk.EventType.KeyRelease, keycode=87))
            self.assertEqual(self.link.neutral_at, self.now)
            self.assertFalse(c.armed)
            self.assertEqual(self.packets()[-3:], [IDLE]*3)

    @patch('vehicle_control.manual_trial.sys.platform', 'win32')
    def test_physical_flags_require_real_feed_profile_and_start_disarmed(self):
        with patch('tkinter.Tk'), patch('vehicle_control.manual_trial.CameraFeed') as feed, \
                patch('vehicle_control.manual_trial.ManualDashboard') as ui, \
                patch('vehicle_control.manual_trial.ControlLogger') as log, patch('builtins.print'):
            log.return_value.error = ui.return_value.error = None
            main(['--physical-manual', '--wheels-off-ground', '--independent-cutoff'])
            self.assertNotIn('opener', feed.call_args.kwargs)
            self.assertEqual(feed.call_args.args[0].transport, 'tcp')
            self.assertFalse(ui.call_args.kwargs['synthetic'])
            c = ui.call_args.args[1]
            self.assertIs(c.video_session.feed, feed.return_value)
            self.assertTrue(c.transport.physical)
            self.assertFalse(c.armed)
            self.sock.sendto.assert_not_called()
            self.sock.close.assert_called_once()

    @patch('vehicle_control.manual_trial.sys.platform', 'win32')
    def test_no_partial_opt_in_and_no_network_by_default(self):
        flags = ['--physical-manual', '--wheels-off-ground', '--independent-cutoff']
        with patch('tkinter.Tk') as root, redirect_stderr(StringIO()):
            for mask in range(1, 7):
                with self.assertRaises(SystemExit):
                    main([flag for bit,flag in enumerate(flags) if mask & (1 << bit)])
            with self.assertRaises(SystemExit):
                main(flags + ['--camera'])
            root.assert_not_called()
            with patch('vehicle_control.manual_trial.CameraFeed') as feed, \
                    patch('vehicle_control.manual_trial.DryManualDashboard') as ui, patch('builtins.print'):
                ui.return_value.error = None
                main([])
                self.assertIn('opener', feed.call_args.kwargs)
                main(['--camera'])
                self.assertNotIn('opener', feed.call_args.kwargs)
                self.assertFalse(ui.call_args.args[1].transport.physical)
            self.socket.assert_not_called()
