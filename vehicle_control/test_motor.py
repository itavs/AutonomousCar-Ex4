"""Stage C regression tests. Real sockets are never used."""

from contextlib import redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
import unittest
from unittest.mock import MagicMock, Mock, patch

from .control import ControlLogger, SafetyController
from .model import NEUTRAL, VehicleCommand, VehicleConfig
from .motor_test import MotorDashboard, main
from .protocol import encode_motor
from .steering_test import WindowFocus
from .transport import CAR_ENDPOINT, VERIFIED_STEERING, MotorConfig, MotorTransport, ReferenceTransport


CENTER = bytes.fromhex('ca47d500080000006680808000008099')
FIRST = bytes.fromhex('ca47d500080000006680818000008199')
SECOND = bytes.fromhex('ca47d500080000006680828000008299')


class MotorTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.factory = self.enterContext(patch('vehicle_control.transport.socket.socket'))
        self.sock = self.factory.return_value
        self.sock.getsockname.return_value = ('172.16.11.2', 23458)
        self.sock.getpeername.return_value = CAR_ENDPOINT
        self.sock.sendto.return_value = 16

    def start(self, step=1, *, log=None):
        self.now = 0.
        self.sock.reset_mock()
        self.link = MotorTransport(MotorConfig(step, True), clock=lambda: self.now)
        self.link.open()
        self.addCleanup(self.link.close)
        self.control = SafetyController(self.link, VehicleConfig(max_throttle=step/10), logger=log,
                                        clock=lambda: self.now, trial_seconds=15)
        self.addCleanup(self.control.shutdown)
        self.sock.sendto.assert_not_called()
        return self.control

    def arm(self, step=1):
        control = self.start(step)
        self.assertTrue(control.arm(focused=True, keys=set()).armed)
        self.assertEqual(self.payloads(), [CENTER])
        return control

    def payloads(self):
        calls = self.sock.sendto.call_args_list
        self.assertTrue(all(c.args[1] == CAR_ENDPOINT for c in calls))
        return [c.args[0] for c in calls]

    def test_one_packet_per_process_and_timeout_even_if_held(self):
        for step, expected in ((1, FIRST), (2, SECOND)):
            c = self.arm(step)
            self.sock.bind.assert_called_once_with(('0.0.0.0', 23458))
            self.assertEqual(c.steering_limit, 0)
            for self.now in (.01, .06, .11, .139):
                c.manual({'w'}, focused=True)
            self.assertEqual(self.payloads(), [CENTER, expected])
            self.now = .141
            c.check()
            self.assertFalse(c.armed)
            self.assertEqual(c.latest.reason, 'motor timeout')
            self.assertAlmostEqual(self.link.neutral_at - self.link.pulse_at, .131)
            c.manual(set(), focused=True)
            c.manual({'w'}, focused=True)
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
            c.shutdown()
            self.assertEqual(self.payloads(), [CENTER, expected] + [CENTER]*3)

    def test_release_focus_emergency_expiry_and_shutdown(self):
        for cause in ('release', 'focus', 'space', 'close', 'deadline', 'unexpected'):
            with self.subTest(cause=cause):
                c = self.arm()
                c.manual({'w'}, focused=True)
                self.now = .05
                if cause == 'close':
                    c.shutdown()
                elif cause == 'deadline':
                    self.now = .14
                    c.manual({'w'}, focused=True)
                else:
                    keys = dict(release=set(), focus={'w'}, space={'space'}, unexpected={'a'})[cause]
                    c.manual(keys, focused=cause != 'focus')
                self.assertFalse(c.armed)
                self.assertEqual(c.emergency, cause == 'space')
                self.assertEqual(self.payloads(), [CENTER, FIRST] + [CENTER]*3)
                c.shutdown()

    def test_disarmed_held_key_and_emergency_before_arm(self):
        c = self.start()
        self.assertFalse(c.arm(focused=True, keys={'w'}).armed)
        self.assertFalse(c.arm(focused=False, keys=set()).armed)
        c.manual({'w'}, focused=True)
        c.stop(emergency=True)
        self.assertFalse(c.arm(focused=True, keys=set()).armed)
        self.sock.sendto.assert_not_called()

    def test_no_other_inputs_or_programmatic_drive(self):
        for keys in ({'a'}, {'d'}, {'s'}, {'up'}, {'down'}, {'w','d'}, {'shortcut'}, {'other'}, None):
            c = self.arm()
            if keys:
                c.manual(keys, focused=True)
            else:
                c.apply(VehicleCommand(0, .1), 0.)
            self.assertFalse(c.armed)
            c.shutdown()
            self.assertEqual(self.payloads(), [CENTER, CENTER])

    def test_watchdog_and_trial_end(self):
        for t in (.26, 15.):
            c = self.arm()
            self.now = t
            c.check()
            self.assertFalse(c.armed)
            self.assertEqual(self.payloads(), [CENTER, CENTER])
            c.shutdown()
        c = self.arm()
        for index in range(1, 150):
            self.now = index/10
            c.manual(set(), focused=True)
        self.assertEqual(c.manual({'w'}, focused=True).reason, 'insufficient pulse time')
        self.assertEqual(set(self.payloads()), {CENTER})

    def test_reopen_cannot_restore_armed_or_used_pulse(self):
        c = self.arm()
        c.manual({'w'}, focused=True)
        self.link.close()
        self.link.open()
        c.check()
        self.assertFalse(c.armed)
        self.link.arm()
        with self.assertRaises(ConnectionError):
            self.link.submit(VehicleCommand(0, .1), expires_at=.1)
        self.assertEqual(self.payloads().count(FIRST), 1)

    def test_reject_wrong_values_in_codec_and_transport(self):
        with self.assertRaises(ValueError):
            ReferenceTransport(MotorConfig())
        with self.assertRaises(ValueError):
            MotorTransport(VERIFIED_STEERING)
        with self.assertRaises(ValueError):
            SafetyController(MotorTransport(), VehicleConfig(max_throttle=.1))
        for step in (-1, 0, 3, True, 1.0):
            with self.assertRaises(ValueError):
                MotorConfig(step, True)
        for demand in (VehicleCommand(.01, .1), VehicleCommand(0, -.1), VehicleCommand(0, .2),
                       VehicleCommand(0, .01), VehicleCommand(.25, 0)):
            with self.assertRaises(ValueError):
                encode_motor(demand, 1)
            self.arm()
            with self.assertRaises(ConnectionError):
                self.link.submit(demand, expires_at=.1)
            self.control.shutdown()
            self.assertEqual(set(self.payloads()), {CENTER})

    def test_transport_rejects_expired_or_unbounded_deadline(self):
        for expiry in (None, 0., .131, float('nan')):
            self.arm()
            with self.assertRaises(ConnectionError):
                self.link.submit(VehicleCommand(0, .1), expires_at=expiry)
            self.control.shutdown()
            self.assertEqual(set(self.payloads()), {CENTER})

    def test_neutral_send_failure_disarms_and_never_retries_motion(self):
        c = self.arm()
        c.manual({'w'}, focused=True)
        self.sock.sendto.side_effect = OSError()
        result = c.manual(set(), focused=True)
        self.assertEqual(result.handoff, 'failed')
        self.assertFalse(c.armed or self.link.connected)
        self.assertIsNone(self.link.neutral_at)
        self.assertEqual(self.payloads(), [CENTER, FIRST, CENTER])

    def test_log_fault_while_active_ends_pulse(self):
        c = self.arm()
        c.manual({'w'}, focused=True)
        c.logger = Mock(error=OSError())
        c.check()
        self.assertEqual(c.latest.reason, 'log failed')
        self.assertFalse(c.armed)
        self.assertEqual(self.payloads(), [CENTER, FIRST]+[CENTER]*3)

    def test_corruption_and_send_failure_allow_only_neutral_fallback(self):
        for bad in (FIRST[:9]+b'\x81'+FIRST[10:], SECOND, FIRST[:-1], FIRST[:14]+b'\x80\x99'):
            c = self.arm()
            with patch('vehicle_control.transport.encode_motor', side_effect=[bad, CENTER]):
                c.manual({'w'}, focused=True)
            self.assertFalse(c.armed)
            self.assertEqual(self.payloads(), [CENTER, CENTER])
            c.shutdown()
        c = self.arm()
        self.sock.sendto.side_effect = [OSError(), 16]
        result = c.manual({'w'}, focused=True)
        self.assertFalse(result.armed)
        self.assertEqual(result.handoff, 'failed, neutral accepted')
        self.assertFalse(self.link.connected)
        self.assertEqual(self.payloads(), [CENTER, FIRST, CENTER])

    def test_log_only_records_local_handoffs(self):
        with TemporaryDirectory() as tmp:
            log = ControlLogger(VehicleConfig(max_throttle=.1), Path(tmp), mode='MOTOR / UDP')
            try:
                c = self.start(log=log)
                c.arm(focused=True, keys=set())
                c.manual({'w'}, focused=True)
                self.now = .06
                c.manual(set(), focused=True)
                c.shutdown()
            finally:
                log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
            self.assertTrue(log.path.name.startswith('motor-'))
            self.assertEqual(rows[1]['profile'], 'C')
            self.assertEqual(rows[1]['max_steering'], 0)
            sent = [r for r in rows[2:] if r['transmitted']]
            self.assertTrue(all(r['confirmed'] is None for r in sent))
            self.assertEqual([bytes.fromhex(r['packet_hex']) for r in sent], self.payloads())
            self.assertEqual(sent[2]['interval_ms'], 60)

    def test_cli_requires_explicit_physical_flags(self):
        with patch('tkinter.Tk') as root, redirect_stderr(StringIO()):
            for args in (['--physical-motor'], ['--wheels-off-ground'], ['--step','3'],
                         ['--step','1','--step','2'], ['--physical'], ['--step','0']):
                with self.assertRaises(SystemExit):
                    main(args)
            root.assert_not_called()
        self.factory.assert_not_called()

    @patch('vehicle_control.motor_test.sys.platform', 'win32')
    def test_cli_dry_by_default_and_physical_opens_disarmed(self):
        with patch('tkinter.Tk'), patch('builtins.print'), patch('vehicle_control.motor_test.ControlLogger') as log, \
                patch('vehicle_control.motor_test.DryMotorDashboard') as dry, \
                patch('vehicle_control.motor_test.MotorDashboard') as physical:
            dry.return_value.error = physical.return_value.error = None
            main([])
            self.assertEqual(dry.call_args.args[1].transport.step, 1)
            self.factory.assert_not_called()
            log.assert_not_called()
            main(['--physical-motor','--wheels-off-ground','--step','1'])
            self.assertFalse(physical.call_args.args[1].armed)
            self.sock.sendto.assert_not_called()

    def test_dashboard_requires_quiet_click_and_neutral_sample(self):
        for cause in ('release', 'focus', 'shortcut', 'premature'):
            c = self.start()
            keys = set()
            with patch('vehicle_control.dashboard.tk') as widgets, patch('vehicle_control.motor_test.tk.Button'):
                widgets.Label.side_effect = lambda *a, **kw: Mock()
                ui = MotorDashboard(MagicMock(), c, read_keys=keys.copy,
                                    active=lambda r: WindowFocus(1,1,1,2,True))
                ui.update()
                ui.arm_once()
                self.assertFalse(c.armed)
                self.now = .6
                ui.update()
                ui.arm_once()
                if cause != 'premature':
                    ui.update()
                keys.add('w')
                ui.update()
                if cause == 'focus':
                    ui.blur()
                elif cause != 'premature':
                    ui.key_event(Mock(keycode=87 if cause == 'release' else 16, type=tk.EventType.KeyRelease))
                self.assertFalse(c.armed)
                self.assertEqual(self.payloads().count(FIRST), int(cause != 'premature'))
                self.assertEqual(self.payloads()[-1], CENTER)
                c.shutdown()
