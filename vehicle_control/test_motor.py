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
from .transport import (CAR_ENDPOINT, MOTOR_PULSE_S, VERIFIED_STEERING, MotorConfig, MotorTransport,
                        ReferenceTransport)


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

    def start(self, step=1, *, log=None, periodic=False):
        self.now = 0.
        self.sock.reset_mock()
        profile = (MotorConfig.iphone(physical=True, independent_cutoff=True) if step is None
                   else MotorConfig(step, True, periodic=periodic))
        self.link = MotorTransport(profile, clock=lambda: self.now)
        self.link.open()
        self.addCleanup(self.link.close)
        self.control = SafetyController(self.link, VehicleConfig(max_throttle=self.link.max_demand), logger=log,
                                        clock=lambda: self.now, trial_seconds=15)
        self.addCleanup(self.control.shutdown)
        self.sock.sendto.assert_not_called()
        return self.control

    def arm(self, step=1, *, periodic=False):
        control = self.start(step, periodic=periodic)
        self.assertTrue(control.arm(focused=True, keys=set()).armed)
        self.assertEqual(self.payloads(), [CENTER])
        return control

    def payloads(self):
        calls = self.sock.sendto.call_args_list
        self.assertTrue(all(c.args[1] == CAR_ENDPOINT for c in calls))
        return [c.args[0] for c in calls]

    def test_sequence_full_log_and_memory_match_third_tap(self):
        from iphone_capture import RUNS
        from iphone_capture.compare_motor import dry_run, read_log
        golden = [bytes.fromhex('ca47d500080000006680' + h + '800000' + h + '99')
                  for h in ('83','83','83','8a','8f','92','92','92','80')]
        stamps = [0, 50000, 100000, 150000, 200000, 250000, 300000, 350000, 380000]
        self.assertEqual(dry_run(None), list(zip(stamps, golden)))
        RUNS.mkdir(exist_ok=True)
        with TemporaryDirectory(dir=RUNS) as tmp:
            log = ControlLogger(VehicleConfig(max_throttle=1), Path(tmp), mode='MOTOR / UDP')
            try:
                c = self.start(None, log=log)
                c.arm(focused=True, keys=set())
                for ms in range(0, 381, 5):
                    self.now = ms / 1000
                    c.manual({'w'}, focused=True)
                self.assertFalse(c.armed)
                self.assertEqual(c.latest.reason, 'motor timeout')
                self.assertFalse(c.arm(focused=True, keys=set()).armed)
                c.shutdown()
            finally:
                log.close()
            self.assertEqual(self.payloads(), [CENTER] + golden + [CENTER]*2)
            self.assertEqual(read_log(log.path), list(zip(stamps, golden)))

    def test_sequence_early_release_after_every_slot(self):
        for count in range(1, 9):
            c = self.arm(None)
            for index in range(count):
                self.now = index / 20
                c.manual({'w'}, focused=True)
            self.now += .009
            c.manual(set(), focused=True)
            self.assertEqual(self.link.neutral_at, self.now)
            self.assertFalse(c.armed)
            self.now += .05
            c.manual({'w'}, focused=True)
            expected = [131,131,131,138,143,146,146,146][:count]
            self.assertEqual([p[10] for p in self.payloads()], [128] + expected + [128]*3)
            c.shutdown()

    def test_sequence_abort_on_late_input_watchdog_focus_emergency_or_bad_keys(self):
        for cause in ('late', 'watchdog', 'focus', 'space', 's', 'a', 'd'):
            c = self.arm(None)
            for i in range(6):
                self.now = i / 20
                c.manual({'w'}, focused=True)
            if cause == 'watchdog':
                self.now = .351
                c.check()
                self.assertEqual(c.latest.reason, 'watchdog expired')
            else:
                self.now = .328 if cause == 'late' else .261
                c.manual({'w'} if cause in ('late', 'focus') else {cause}, focused=cause != 'focus')
                if cause == 'late':
                    self.assertEqual(c.latest.reason, 'sequence slot missed')
            self.assertEqual(c.emergency, cause == 'space')
            self.assertFalse(c.armed)
            self.assertEqual(self.link.neutral_at, self.now)
            self.assertEqual(self.payloads()[-3:], [CENTER]*3)
            self.assertEqual(self.link.active_packets, 6)
            c.shutdown()

    def test_sequence_rejects_out_of_order_reverse_turn_and_corrupted_bytes(self):
        for demand in (VehicleCommand(0, 1), VehicleCommand(0, -1), VehicleCommand(.1, 3/18)):
            c = self.arm(None)
            with self.assertRaises(ConnectionError):
                self.link.submit(demand, expires_at=.08)
            c.shutdown()
            self.assertEqual(set(self.payloads()), {CENTER})
        c = self.arm(None)
        corrupt = bytes.fromhex('ca47d500080000006680938000009399')
        with patch('vehicle_control.transport.encode_sequence', side_effect=[corrupt, CENTER]):
            result = c.manual({'w'}, focused=True)
        self.assertEqual(result.handoff, 'failed, neutral accepted')
        self.assertFalse(c.armed)
        self.assertEqual(self.payloads(), [CENTER, CENTER])

    def test_one_packet_per_process_and_timeout_even_if_held(self):
        for step in range(1, 11):
            expected = bytearray(CENTER)
            expected[10] = expected[14] = 128 + step
            c = self.arm(step)
            self.sock.bind.assert_called_once_with(('0.0.0.0', 23458))
            self.assertEqual(c.steering_limit, 0)
            for self.now in (.01, .06, .11, .134):
                c.manual({'w'}, focused=True)
            self.assertEqual(self.payloads(), [CENTER, expected])
            self.assertAlmostEqual(c.check_interval(), .001)
            self.now = .135
            c.check()
            self.assertFalse(c.armed)
            self.assertEqual(c.latest.reason, 'motor timeout')
            self.assertAlmostEqual(self.link.neutral_at - self.link.pulse_at, .125)
            c.manual(set(), focused=True)
            c.manual({'w'}, focused=True)
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
            c.shutdown()
            self.assertEqual(self.payloads(), [CENTER, expected] + [CENTER]*3)

    def test_periodic_hold_and_restart_gate_at_every_level(self):
        for step in range(1, 11):
            c = self.arm(step, periodic=True)
            for ms in range(0, 381, 5):
                self.now = ms / 1000
                c.manual({'w'}, focused=True)
            self.assertFalse(c.armed)
            self.assertEqual(c.latest.reason, 'motor timeout')
            self.assertEqual(self.link.active_packets, 8)
            self.assertEqual(self.link.neutral_at - self.link.pulse_at, .380)
            self.assertFalse(c.arm(focused=True, keys=set()).armed)
            c.manual(set(), focused=True)
            c.manual({'w'}, focused=True)
            c.shutdown()
            expected = encode_motor(VehicleCommand(0, step/10), step)
            self.assertEqual(self.payloads(), [CENTER] + [expected]*8 + [CENTER]*3)
            self.assertTrue(all(p[9] == 128 and 128 <= p[10] <= 138 for p in self.payloads()))

    def test_periodic_watchdog_does_not_repeat_last_input(self):
        c = self.arm(3, periodic=True)
        c.manual({'w'}, focused=True)
        self.now = .101
        c.check()
        self.assertFalse(c.armed)
        self.assertEqual(c.latest.reason, 'watchdog expired')
        self.assertEqual([p[10] for p in self.payloads()], [128,131,128,128,128])
        c.shutdown()
        c = self.arm(3, periodic=True)
        for ms in (0, 50, 100, 150, 200, 250, 300, 350):
            self.now = ms / 1000
            c.manual({'w'}, focused=True)
        self.now = .38
        c.check()
        self.assertEqual(c.latest.reason, 'motor timeout')
        self.assertEqual(self.link.neutral_at, .38)

    def test_periodic_no_catch_up_after_late_poll(self):
        c = self.arm(periodic=True)
        for ms in (0, 84, 85, 100, 130, 150):
            self.now = ms / 1000
            c.manual({'w'}, focused=True)
        self.assertEqual(self.payloads(), [CENTER]+[FIRST]*3)
        self.now = .151
        c.manual(set(), focused=True)
        self.assertEqual(self.link.neutral_at, .151)
        self.assertFalse(c.armed)

    def test_periodic_release_focus_emergency_and_rejected_controls(self):
        for keys, focus in ((set(),True), ({'w'},False), ({'space'},True), ({'s'},True),
                            ({'w','d'},True), ({'up'},True), ({'shortcut'},True)):
            c = self.arm(periodic=True)
            c.manual({'w'}, focused=True)
            self.now = .05
            c.manual({'w'}, focused=True)
            self.now = .061
            c.manual(keys, focused=focus)
            self.assertFalse(c.armed)
            self.assertEqual(c.emergency, keys == {'space'})
            self.assertEqual(self.link.neutral_at, .061)
            self.assertEqual(self.payloads(), [CENTER, FIRST, FIRST] + [CENTER]*3)
            c.shutdown()

    def test_periodic_transport_rejects_replay_bad_deadline_and_session_change(self):
        for cause in ('neutral', 'session', 'short gap', 'stale', 'expiry', 'over limit'):
            c = self.arm(periodic=True)
            c.manual({'w'}, focused=True)
            if cause == 'neutral':
                self.link.submit(NEUTRAL)
            if cause == 'session':
                self.link.close()
                self.link.open()
                self.link.arm()
            if cause == 'over limit':
                for ms in (50,100,150,200,250,300):
                    self.now = ms / 1000
                    c.manual({'w'}, focused=True)
                self.now = .35
            else:
                self.now = {'short gap': .01, 'stale': .101}.get(cause, .05)
            expiry = self.now + (.12 if cause == 'expiry' else .08)
            before = self.payloads()
            with self.assertRaises(ConnectionError):
                self.link.submit(VehicleCommand(0, .1), expires_at=expiry)
            self.assertEqual(before, self.payloads())
            c.shutdown()

    def test_periodic_failure_allows_only_neutral_fallback(self):
        c = self.arm(periodic=True)
        c.manual({'w'}, focused=True)
        self.sock.sendto.side_effect = [OSError(), 16]
        self.now = .05
        decision = c.manual({'w'}, focused=True)
        self.assertFalse(c.armed)
        self.assertEqual(decision.handoff, 'failed, neutral accepted')
        self.assertEqual(self.link.neutral_at, .05)
        self.assertFalse(self.link.connected)
        self.assertEqual(self.payloads(), [CENTER, FIRST, FIRST, CENTER])

    def test_periodic_log_and_offline_comparison(self):
        from iphone_capture import RUNS
        from iphone_capture.compare_motor import dry_run, read_log
        RUNS.mkdir(exist_ok=True)
        with TemporaryDirectory(dir=RUNS) as tmp:
            log = ControlLogger(VehicleConfig(max_throttle=.3), Path(tmp), mode='MOTOR / UDP')
            try:
                c = self.start(3, log=log, periodic=True)
                c.arm(focused=True, keys=set())
                for ms in range(0, 381, 10):
                    self.now = ms / 1000
                    c.manual({'w'}, focused=True)
                c.shutdown()
            finally:
                log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
            self.assertEqual(rows[1]['profile'], 'C.2')
            sent = [r for r in rows[2:] if r['transmitted']]
            self.assertEqual([bytes.fromhex(r['packet_hex']) for r in sent], self.payloads())
            self.assertEqual([r['active_packets'] for r in sent[1:9]], list(range(1, 9)))
            self.assertEqual(sent[-3]['since_pulse_ms'], 380.)
            self.assertEqual(read_log(log.path), dry_run(3))
            self.assertEqual(len(dry_run(3)), 9)
            log.path.write_text('\n'.join(json.dumps(r) for r in rows[:-3]))
            with self.assertRaises(ValueError):
                read_log(log.path)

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
        for step in (-1, 0, 11, True, 1.0):
            with self.assertRaises(ValueError):
                MotorConfig(step, True)
            with self.assertRaises(ValueError):
                encode_motor(NEUTRAL, step)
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
        for expiry in (None, 0., .126, .131, float('nan')):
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
            self.assertEqual(rows[1]['pulse_s'], MOTOR_PULSE_S)
            self.assertAlmostEqual(rows[1]['limit_s'] - rows[1]['guard_s'], MOTOR_PULSE_S)
            sent = [r for r in rows[2:] if r['transmitted']]
            self.assertTrue(all(r['confirmed'] is None for r in sent))
            self.assertEqual([bytes.fromhex(r['packet_hex']) for r in sent], self.payloads())
            self.assertEqual(sent[2]['interval_ms'], 60)
            self.assertEqual(sent[2]['since_pulse_ms'], 60)

    def test_cli_requires_explicit_physical_flags(self):
        with patch('tkinter.Tk') as root, redirect_stderr(StringIO()):
            for args in (['--iphone-sequence','--physical-motor','--wheels-off-ground'],
                         ['--iphone-sequence','--physical-motor','--independent-cutoff'],
                         ['--iphone-sequence','--step','1'], ['--iphone-sequence','--refresh'],
                         ['--independent-cutoff'], ['--physical-motor'], ['--wheels-off-ground'], ['--step','11'],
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
            self.assertFalse(dry.call_args.args[1].transport.periodic)
            main(['--refresh', '--step', '3'])
            self.assertTrue(dry.call_args.args[1].transport.periodic)
            main(['--iphone-sequence'])
            self.assertTrue(dry.call_args.args[1].transport.iphone_sequence)
            for step in range(3, 11):
                main(['--step', str(step)])
                self.assertEqual(dry.call_args.args[1].transport.step, step)
            self.factory.assert_not_called()
            log.assert_not_called()
            main(['--physical-motor','--wheels-off-ground','--step','1'])
            self.assertFalse(physical.call_args.args[1].armed)
            main(['--iphone-sequence','--physical-motor','--wheels-off-ground','--independent-cutoff'])
            self.assertTrue(physical.call_args.args[1].transport.iphone_sequence)
            self.assertFalse(physical.call_args.args[1].armed)
            self.sock.sendto.assert_not_called()

    def test_confirmation_needed_for_each_higher_step_and_cannot_be_revoked_while_armed(self):
        for step in [None, *range(3, 11)]:
            c = self.start(step)
            with patch('vehicle_control.dashboard.tk') as widgets, patch('vehicle_control.motor_test.tk'):
                widgets.Label.side_effect = lambda *a, **kw: Mock()
                ui = MotorDashboard(MagicMock(), c, read_keys=set,
                                    active=lambda r: WindowFocus(1,1,1,2,True))
                ui.previous_clear.get.return_value = False
                ui.update()
                self.now = .6
                ui.arm_once()
                self.assertFalse(c.armed)
                self.sock.sendto.assert_not_called()
                ui.previous_clear.get.return_value = True
                ui.confirmation_changed()
                ui.update()
                ui.arm_once()
                self.assertFalse(c.armed)
                self.now = 1.2
                ui.arm_once()
                self.assertTrue(c.armed)
                ui.update()
                ui.handle_input({'w'}, True, True)
                ui.previous_clear.get.return_value = False
                ui.confirmation_changed()
                self.assertFalse(c.armed)
                self.assertEqual(self.payloads()[-1], CENTER)
                self.assertEqual([p[10] for p in self.payloads() if p != CENTER], [131 if step is None else 128+step])
                self.assertFalse(c.arm(focused=True, keys=set()).armed)
                c.shutdown()

    def test_highest_step_still_rejects_wrong_direction_mismatched_step_and_emergency(self):
        for demand in (VehicleCommand(.01, 1), VehicleCommand(0, -1), VehicleCommand(0, .9)):
            c = self.arm(10)
            with self.assertRaises(ConnectionError):
                self.link.submit(demand, expires_at=.1)
            c.shutdown()
            self.assertEqual(set(self.payloads()), {CENTER})
        c = self.arm(10)
        c.manual({'w'}, focused=True)
        self.now = .025
        c.manual({'space'}, focused=True)
        self.assertTrue(c.emergency)
        self.assertFalse(c.armed)
        self.assertEqual(self.payloads()[1].hex(), 'ca47d5000800000066808a8000008a99')
        self.assertEqual(self.payloads()[2:], [CENTER]*3)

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
