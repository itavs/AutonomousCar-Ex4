"""Offline manual bench regressions. No desktop, RTSP or car required."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import Mock, patch

from .control import ControlLogger, ManualController, MockTransport, SafetyController, Watchdog
from .dashboard import Dashboard
from .model import CalibrationProfile, NEUTRAL, VehicleCommand, VehicleConfig


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.link = MockTransport()
        self.control = SafetyController(self.link, clock=lambda: self.now)

    def arm(self):
        self.assertTrue(self.control.arm(focused=True, keys=set()).armed)

    def keys(self, *keys, dt=.1):
        self.now += dt
        return self.control.manual(set(keys), focused=True)

    def stopped(self, result):
        self.assertFalse(result.armed)
        self.assertEqual(result.validated, NEUTRAL)
        self.assertFalse(result.transmitted)
        self.assertIsNone(result.confirmed)

    def test_startup_and_arming_interlocks(self):
        self.stopped(self.control.latest)
        self.stopped(self.keys('w'))
        self.stopped(self.control.arm(focused=False, keys=set()))
        self.stopped(self.control.arm(focused=True, keys={'w'}))
        self.arm()
        self.assertEqual(self.link.last, NEUTRAL)

    def test_directions_ramp_limits_and_release(self):
        self.arm()
        for i in range(1, 8):
            command = self.keys('up', 'd').validated
            self.assertAlmostEqual(command.throttle, min(.06*i, .30))
            self.assertEqual(command.steering, .60)
        self.assertEqual(self.keys('w').validated.steering, 0)
        self.assertEqual(self.keys('left').validated, VehicleCommand(-.6, 0))
        self.assertLess(self.keys('down', 'a').validated.throttle, 0)
        self.assertEqual(self.keys().validated, NEUTRAL)
        self.assertEqual(self.link.last, NEUTRAL)

    def test_reversal_passes_through_zero(self):
        self.arm()
        self.assertGreater(self.keys('w').validated.throttle, 0)
        self.assertEqual(self.keys('s').validated.throttle, 0)
        self.assertLess(self.keys('s', 'right').validated.throttle, 0)

    def test_conflict_on_either_axis_latches(self):
        for keys in [('up', 's'), ('left', 'd', 'w')]:
            self.arm()
            self.keys('w')
            result = self.keys(*keys)
            self.stopped(result)
            self.assertEqual(result.reason, 'conflicting keys')
            self.stopped(self.keys('w'))

    def test_emergency_overrides_conflict_and_expiry(self):
        self.arm()
        self.keys('w', 'a')
        result = self.keys('space', 'w', 's', dt=1)
        self.stopped(result)
        self.assertTrue(result.emergency)
        self.assertEqual(self.link.last, NEUTRAL)
        self.assertTrue(self.control.arm(focused=True, keys={'space'}).emergency)
        self.assertTrue(self.keys('w').emergency)
        self.arm()
        self.assertFalse(self.control.latest.emergency)

    def test_focus_loss_and_return(self):
        self.arm()
        self.keys('w')
        self.stopped(self.control.manual({'w'}, focused=False))
        self.stopped(self.keys('w'))
        self.assertEqual(self.link.last, NEUTRAL)

    def test_link_loss_and_reconnect_do_not_resume(self):
        self.arm()
        moving = self.keys('up').validated
        self.link.connected = False
        self.control.check()
        self.stopped(self.control.latest)
        self.assertEqual(self.control.latest.handoff, 'failed')
        self.assertEqual(self.link.last, moving)  # a stop request can fail
        self.stopped(self.control.arm(focused=True, keys=set()))
        self.link.connected = True
        self.control.check()
        self.assertEqual(self.control.latest.reason, 'link restored')
        self.assertEqual(self.link.last, NEUTRAL)
        self.stopped(self.keys('up'))
        self.arm()
        self.assertGreater(self.keys('up').validated.throttle, 0)

    def test_write_failure_even_with_connected_status(self):
        self.arm()
        self.link.submit = Mock(side_effect=[OSError(), None])
        result = self.keys('up')
        self.stopped(result)
        self.assertEqual(self.link.submit.call_count, 2)
        self.assertGreater(result.failed_demand.throttle, 0)
        self.link.submit.assert_called_with(NEUTRAL)
        self.assertEqual(result.handoff, 'failed, neutral accepted')

    def test_stale_and_future_input_while_heartbeat_is_fresh(self):
        for timestamp in (self.now - .25, self.now + .1, float('nan'), None):
            self.arm()
            self.stopped(self.control.apply(VehicleCommand(1, 1), timestamp))

    def test_late_tick_cannot_revive_a_missed_deadline(self):
        self.arm()
        self.keys('w')
        self.stopped(self.keys('w', dt=.25))
        self.assertEqual(self.control.latest.reason, 'expired')

    def test_watchdog_during_blocked_ui_and_context_exit(self):
        control = SafetyController(self.link, VehicleConfig(expiry_s=.1))
        with Watchdog(control):
            control.arm(focused=True, keys=set())
            self.assertTrue(control.manual({'right'}, focused=True).armed)
            deadline = time.monotonic() + 2
            while control.snapshot()[0].armed and time.monotonic() < deadline:
                time.sleep(.01)
            result, _ = control.snapshot()
            self.stopped(result)
            self.assertEqual(result.reason, 'watchdog expired')
            self.assertEqual(self.link.last, NEUTRAL)
        self.assertEqual(control.latest.reason, 'shutdown')

    def test_shutdown_is_final(self):
        self.arm()
        self.keys('w')
        self.control.shutdown()
        count = self.link.accepted
        self.assertEqual(self.link.last, NEUTRAL)
        self.stopped(self.control.arm(focused=True, keys=set()))
        self.stopped(self.keys('w'))
        self.control.shutdown()
        self.assertEqual(self.link.accepted, count)

    def test_older_sample_after_newer_request_is_rejected(self):
        self.arm()
        self.keys('w')
        self.stopped(self.control.apply(VehicleCommand(0, 1), self.now - .01))
        self.assertEqual(self.control.latest.reason, 'out of order')

    def test_logging_failure_disarms_and_inhibits_arm(self):
        self.control.logger = Mock(error=None)
        self.arm()
        self.keys('up')
        self.control.logger.error = OSError()
        self.control.check()
        self.stopped(self.control.latest)
        self.assertEqual(self.control.latest.reason, 'log failed')
        self.stopped(self.control.arm(focused=True, keys=set()))

    @patch('vehicle_control.dashboard.tk')
    def test_camera_failure_and_enter_held_across_recovery(self, tk):
        keys = set()
        ui = Dashboard(tk.Tk(), self.control, feed=Mock(), read_keys=keys.copy)
        ui.preview = Mock(return_value=True)
        ui.update()
        keys.add('enter')
        ui.update()
        self.assertTrue(self.control.armed)
        ui.preview.return_value = False
        ui.update()
        self.stopped(self.control.latest)
        ui.preview.return_value = True
        ui.update()
        self.stopped(self.control.latest)
        keys.clear()
        ui.update()
        keys.add('enter')
        ui.update()
        self.assertTrue(self.control.armed)
        ui.close()
        self.stopped(self.control.latest)

    def test_custom_limits_in_both_directions(self):
        cfg = VehicleConfig(max_throttle=.1, max_steering=.2, acceleration=2)
        self.control = SafetyController(self.link, cfg, clock=lambda: self.now)
        self.arm()
        self.assertEqual(self.keys('w', 'a').validated, VehicleCommand(-.2, .1))
        self.keys()
        self.assertEqual(self.keys('s', 'd').validated, VehicleCommand(.2, -.1))

    def test_invalid_values_never_pass(self):
        for value in (float('inf'), float('nan'), True, 1.1, -2, None, '1'):
            with self.assertRaises(ValueError):
                VehicleCommand(value, 0)
            with self.assertRaises(ValueError):
                VehicleCommand(0, value)
            with self.assertRaises(ValueError):
                VehicleConfig(max_throttle=value)
        self.arm()
        self.keys('w')
        self.stopped(self.control.apply(None, self.now))
        self.assertEqual(self.link.last, NEUTRAL)

    def test_proposal_units_are_forward_only(self):
        self.assertEqual(VehicleCommand.from_proposal(50, 0), NEUTRAL)
        self.assertEqual(VehicleCommand.from_proposal(0, 100), VehicleCommand(-1, 1))
        self.assertEqual(VehicleCommand.from_proposal(100, 25), VehicleCommand(1, .25))
        for pair in ((None, 0), (50, -1), (101, 1), (0, float('nan'))):
            with self.assertRaises(ValueError):
                VehicleCommand.from_proposal(*pair)

    def test_measurement_notes_do_not_supply_defaults(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'measurements.json'
            path.write_text('{"app_steering_pct": 30}', encoding='utf-8')
            self.assertIsNone(CalibrationProfile.load(path).neutral_deg)
            with self.assertRaises(ValueError):
                CalibrationProfile(stopping_cm=-1)

    def test_log_has_ordered_requests_limits_failures_and_no_ack(self):
        with TemporaryDirectory() as tmp:
            config = VehicleConfig()
            log = ControlLogger(config, Path(tmp))
            try:
                self.control = SafetyController(self.link, config, logger=log, clock=lambda: self.now)
                self.arm()
                self.keys('w', 'left')
                self.link.connected = False
                self.control.check()
                self.control.shutdown()
            finally:
                log.close()
            header, *rows = map(json.loads, log.path.read_text(encoding='utf-8').splitlines())
        self.assertEqual(header['mode'], 'MOCK')
        self.assertEqual([row['reason'] for row in rows],
                         ['startup', 'armed', 'manual', 'link lost', 'shutdown'])
        self.assertEqual(rows[2]['requested'], dict(steering=-1, throttle=1))
        self.assertAlmostEqual(rows[2]['validated']['throttle'], .06)
        self.assertAlmostEqual(rows[2]['time_s'], .1)
        self.assertEqual(rows[3]['handoff'], 'failed')
        self.assertTrue(all(not row['transmitted'] and row['confirmed'] is None for row in rows))
